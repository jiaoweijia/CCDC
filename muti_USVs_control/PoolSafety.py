"""[轨迹边界修复 2026-10-27] Shared physical pool and assumed hull geometry."""
import numpy as np
from collections import deque

POOL_BOUNDS = (-2.186, 2.014, -0.856, 0.908)
HULL_RADIUS = .12
NUMERICAL_CLEARANCE = .005
OPEN_END_MARGIN = .19

# Existing hardware convention. The operator confirmed USV5 forward/reverse
# and differential turning at the manual test presets on 2026-11-14.
PWM_NEUTRAL = 1500
PWM_MIN = 1000
PWM_MAX = 2000
LIVE_REFERENCE_SPEED_CAP = .30
LIVE_POSE_MAX_AGE_S = .30
LIVE_COMMAND_TIMEOUT_S = .50
LIVE_TRACKING_PWM_MIN = 1100
LIVE_TRACKING_PWM_MAX = 1900
LIVE_REVERSE_CONFIRMED_USVS = frozenset({'USV5'})


def live_obstacle_margin(algorithm, curve, tracking_mode='TTracking'):
    """Extra gap only; hull/bottle envelopes remain. Operator 2026-11-20."""
    if algorithm in ('dwa','corridor') and curve in ('椭圆','8字形') and tracking_mode=='TTracking':return 0.
    return .001 if algorithm=='apf' and curve=='8字形' and tracking_mode=='TTracking' else .05


class LivePwmDirectionAdapter:
    """Operator-started live session: neutral before reversal, no queued replay.

    The .5 s dwell is a provisional control setting, not an identified ESC
    requirement. Only successful sends advance actuator history via commit().
    """
    parameters=dict(neutral_dwell_s=.5)

    def __init__(self):
        self.last_directions=np.zeros(2);self.neutral_since=None
        self.waiting=True;self.last={}
        self.alignment_motion_hold=False
        self.alignment_difference_limit=None;self.alignment_limit_timestamp=None
        self.alignment_turn_sign=0
        self._turn_request_mode=None

    @staticmethod
    def _validate(pwms,timestamp):
        values=np.asarray(pwms,dtype=float)
        if values.shape!=(2,) or not np.isfinite(np.r_[values,timestamp]).all() or np.any(values<LIVE_TRACKING_PWM_MIN) or np.any(values>LIVE_TRACKING_PWM_MAX):
            raise ValueError('实船换向输入超出已确认范围')
        return values

    def prepare(self,requested,timestamp,*,alignment=False,positive=1630,negative=1400,alignment_motion=None,moving_turn=False):
        requested=self._validate(requested,timestamp)
        mode='alignment' if alignment else 'moving_turn' if moving_turn else None
        if mode!=self._turn_request_mode:
            self.alignment_difference_limit=None;self.alignment_limit_timestamp=None;self.alignment_turn_sign=0
            self._turn_request_mode=mode
        target=requested.copy();deadzone_hold=False
        motion_hold=False;yaw_hold=False;difference_limited=False
        if not (alignment or moving_turn) or alignment_motion is None:
            self.alignment_motion_hold=False
            self.alignment_difference_limit=None;self.alignment_limit_timestamp=None;self.alignment_turn_sign=0
        if alignment or moving_turn:
            live_tracking_input_bounds(positive,negative)
            # The operator-tested turns use complementary command PWM about
            # 1500. Pair the NMPC differential about neutral before applying
            # the optional measured-motion limit. Equal command PWM
            # deflection is NOT an identified equality of physical thrust.
            half=int((requested[1]-requested[0])/2.)
            if alignment_motion is not None:
                cfg=alignment_motion
                values=[cfg[k] for k in ('speed_mps','yaw_rate_rps','translation_enter_mps',
                    'translation_exit_mps','maximum_pwm_difference','yaw_rate_cap_rps')]
                if (not np.isfinite(values).all() or cfg['speed_mps']<0
                        or not 0<=cfg['translation_exit_mps']<cfg['translation_enter_mps']
                        or not 0<cfg['maximum_pwm_difference']<=LIVE_TRACKING_PWM_MAX-LIVE_TRACKING_PWM_MIN
                        or cfg['yaw_rate_cap_rps']<=0):
                    raise ValueError('实船对准运动限制参数无效')
                threshold=cfg['translation_exit_mps'] if self.alignment_motion_hold else cfg['translation_enter_mps']
                self.alignment_motion_hold=bool(cfg['speed_mps']>threshold)
                motion_hold=self.alignment_motion_hold
                base=cfg['maximum_pwm_difference']
                maximum=cfg.get('low_speed_maximum_pwm_difference',base)
                response=cfg.get('yaw_response_min_rps',cfg['yaw_rate_cap_rps'])
                slew=cfg.get('difference_slew_pwm_per_s',100.)
                if not np.isfinite([maximum,response,slew]).all() or not base<=maximum<=LIVE_TRACKING_PWM_MAX-LIVE_TRACKING_PWM_MIN or response<=0 or slew<=0:
                    raise ValueError('实船低速转向响应限制参数无效')
                sign=int(np.sign(half));previous_time=self.alignment_limit_timestamp
                if previous_time is not None and timestamp<previous_time:raise ValueError('实船对准限幅时钟回退')
                if self.alignment_difference_limit is None or sign!=self.alignment_turn_sign:
                    self.alignment_difference_limit=float(base)
                dt=0. if previous_time is None else min(timestamp-previous_time,LIVE_POSE_MAX_AGE_S)
                # Grow only after a successful nonneutral send, while measured
                # translation remains low and yaw response in the requested
                # direction is insufficient. Do not queue a future turn.
                boost=bool(not motion_hold and cfg['speed_mps']<=cfg['translation_enter_mps']
                    and cfg['yaw_rate_rps']*sign<response and sign
                    and not self.waiting and self.neutral_since is None)
                desired=maximum if boost else base
                self.alignment_difference_limit+=float(np.clip(desired-self.alignment_difference_limit,-slew*dt,slew*dt))
                self.alignment_limit_timestamp=float(timestamp);self.alignment_turn_sign=sign
                limit=int(self.alignment_difference_limit/2.)
                difference_limited=abs(half)>limit
                half=int(np.clip(half,-limit,limit))
                # Only suppress further yaw acceleration in the measured
                # direction. A bounded opposite differential can still brake yaw.
                yaw_hold=bool(abs(cfg['yaw_rate_rps'])>cfg['yaw_rate_cap_rps'] and cfg['yaw_rate_rps']*half>0)
                if motion_hold or yaw_hold:half=0
            if moving_turn and not alignment:
                # Preserve the NMPC forward/common request for a checked arc;
                # do not turn it into a neutral-centered spin command.
                center=float(np.clip(np.mean(requested),LIVE_TRACKING_PWM_MIN+abs(half),
                                     LIVE_TRACKING_PWM_MAX-abs(half)))
                target=np.rint([center-half,center+half]).astype(int)
                if motion_hold or yaw_hold:target=np.array([PWM_NEUTRAL,PWM_NEUTRAL])
            else:
                target=np.array([PWM_NEUTRAL-half,PWM_NEUTRAL+half])
                offsets=np.array([input_from_pwm(v,positive,negative) for v in target])
                # A pure spin must not become a single powered paddle.
                deadzone_hold=bool(offsets[0]*offsets[1]>=0.)
                if deadzone_hold:target=np.array([PWM_NEUTRAL,PWM_NEUTRAL])
        directions=np.sign(target-PWM_NEUTRAL)
        if np.any(self.last_directions*directions<0):self.waiting=True
        elapsed=None if self.neutral_since is None else timestamp-self.neutral_since
        if elapsed is not None and elapsed<0:raise ValueError('实船换向时钟回退')
        hold=bool(self.waiting and (elapsed is None or elapsed<self.parameters['neutral_dwell_s']))
        applied=[PWM_NEUTRAL,PWM_NEUTRAL] if hold else target.astype(int).tolist()
        self.last=dict(requested_pwm=requested.tolist(),applied_pwm=applied,
            target_pwm=target.tolist(),alignment_balanced=bool(alignment),
            alignment_deadzone_hold=deadzone_hold,
            alignment_motion_hold=motion_hold,alignment_yaw_rate_hold=yaw_hold,
            alignment_difference_limited=difference_limited,
            moving_turn=bool(moving_turn and not alignment),
            alignment_motion=dict(alignment_motion) if (alignment or moving_turn) and alignment_motion is not None else None,
            alignment_effective_difference_limit=self.alignment_difference_limit,
            neutral_hold=hold,neutral_elapsed_s=elapsed,neutral_dwell_s=self.parameters['neutral_dwell_s'])
        return applied

    def commit(self,applied,timestamp):
        applied=self._validate(applied,timestamp)
        directions=np.sign(applied-PWM_NEUTRAL)
        if not np.any(directions):
            if self.neutral_since is None:self.neutral_since=float(timestamp)
        else:
            self.last_directions=np.where(directions!=0,directions,self.last_directions)
            self.neutral_since=None;self.waiting=False


class LiveTurnResponseMonitor:
    """Latch low measured motion under sustained strong alignment requests.

    This is a response guard, not a motor-fault or battery diagnosis. It never
    resets a thruster, retries propulsion, or decides that cached PWM was applied.
    """
    parameters=dict(window_s=3.,minimum_pwm_difference=500.,minimum_pwm_deflection=300.,
                    maximum_travel_m=.02,maximum_heading_motion_rad=float(np.deg2rad(8.)))

    def __init__(self):
        self.samples=deque();self.fault=None;self.last={}

    def check(self,timestamp,state,pwms,alignment):
        if self.fault:raise ValueError(self.fault)
        state=np.asarray(state,dtype=float);pwms=np.asarray(pwms,dtype=float);cfg=self.parameters
        if state.shape!=(6,) or pwms.shape!=(2,) or not np.isfinite(np.r_[timestamp,state,pwms]).all():
            raise ValueError('实船转向响应采样无效')
        strong=bool(alignment and abs(pwms[0]-pwms[1])>=cfg['minimum_pwm_difference']
                    and np.max(np.abs(pwms-PWM_NEUTRAL))>=cfg['minimum_pwm_deflection'])
        self.last=dict(strong_alignment_request=strong,requested_pwm=pwms.tolist(),
                       window_elapsed_s=0.,sampled_travel_m=None,heading_motion_rad=None)
        if not strong:self.samples.clear();return dict(self.last)
        if self.samples:
            dt=timestamp-self.samples[-1][0]
            if dt<=0:return dict(self.last)  # Duplicate samples cannot advance the timer.
            if dt>LIVE_POSE_MAX_AGE_S:self.samples.clear()
        self.samples.append((float(timestamp),state[3:6].copy()))
        while len(self.samples)>1 and self.samples[1][0]<=timestamp-cfg['window_s']:
            self.samples.popleft()
        elapsed=timestamp-self.samples[0][0];self.last['window_elapsed_s']=elapsed
        if elapsed<cfg['window_s']:return dict(self.last)
        poses=np.array([s[1] for s in self.samples]);delta=np.diff(poses[:,2])
        travel=float(np.linalg.norm(np.diff(poses[:,:2],axis=0),axis=1).sum())
        turn=float(np.abs(np.arctan2(np.sin(delta),np.cos(delta))).sum())
        self.last.update(sampled_travel_m=travel,heading_motion_rad=turn)
        if travel<=cfg['maximum_travel_m'] and turn<=cfg['maximum_heading_motion_rad']:
            self.fault='实船持续大幅转向请求但运动响应不足，已停止实验；请检查推进执行状态（未判定具体原因）'
            self.last['fault']=self.fault
            raise ValueError(self.fault)
        return dict(self.last)


def live_tracking_input_bounds(positive=1630, negative=1400):
    if not np.isfinite([positive,negative]).all() or not (
            LIVE_TRACKING_PWM_MIN < negative < PWM_NEUTRAL < positive < LIVE_TRACKING_PWM_MAX):
        raise ValueError('实船死区基准须位于已确认的1100～1900 PWM范围内')
    return LIVE_TRACKING_PWM_MIN-negative, LIVE_TRACKING_PWM_MAX-positive


def live_tracking_pwm(value, positive=1630, negative=1400):
    lower,upper=live_tracking_input_bounds(positive,negative)
    if not np.isfinite(value) or value<lower-1e-8 or value>upper+1e-8:
        raise ValueError('实船循迹输入超出已确认的1100～1900 PWM范围')
    return pwm_from_input(value,positive,negative,allow_reverse=True)

def pwm_from_input(value, positive=1630, negative=1400, allow_reverse=False):
    if not np.isfinite([value,positive,negative]).all():raise ValueError('推进器输入非有限')
    if not PWM_MIN < negative < PWM_NEUTRAL < positive < PWM_MAX:raise ValueError('推进器死区设置无效')
    if abs(value)<.5:return PWM_NEUTRAL
    if value<0 and not allow_reverse:raise ValueError('实船当前禁止反推')
    return int(np.clip(round((positive if value>0 else negative)+value),PWM_MIN,PWM_MAX))

def input_from_pwm(pwm, positive=1630, negative=1400):
    return float(pwm-positive if pwm>=positive else pwm-negative if pwm<=negative else 0.)


def hull_wall_clearance(position, bounds=POOL_BOUNDS):
    p = np.asarray(position, dtype=float)
    xmin, xmax, ymin, ymax = bounds
    return np.stack((p[...,0]-xmin, xmax-p[...,0], p[...,1]-ymin, ymax-p[...,1]), axis=-1).min(axis=-1)-HULL_RADIUS


def require_inside(position, label='船体', bounds=POOL_BOUNDS):
    p = np.asarray(position, dtype=float)
    if not np.isfinite(p).all() or np.any(hull_wall_clearance(p,bounds)<NUMERICAL_CLEARANCE-1e-8):
        raise ValueError(f'{label}将越过水池船体安全边界，已拒绝该步；未裁剪或传送船的位置')
