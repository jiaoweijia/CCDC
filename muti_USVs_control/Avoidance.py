"""Single-file obstacle avoidance library: APF, DWA, LCCO and moving contacts.

Algorithms, geometry and static/dynamic policies remain independent. The caller
owns ship dynamics, NMPC/PID, elapsed time and the Qt event loop (LCCO worker).
Import classes directly or use AvoidancePlanner as the common class interface.
Requires numpy, scipy, PySide6 and this project's PoolSafety.py.
"""


# ======================================================================
# ObstacleAvoidance
# ======================================================================
import math
import numpy as np


class Obstacle:
    """障碍物基类"""

    def __init__(self, obs_id, position=(0.0, 0.0)):
        self.obs_id = obs_id
        self.position = position  # 世界坐标系下的位置 (x, y)

    def set_position(self, position):
        self.position = position

    def distance_to_point(self, point):
        """计算点到障碍物表面的最短距离，>0 表示在障碍物外"""
        raise NotImplementedError

    def repulsive_vector(self, point):
        """计算对某点的排斥力方向（单位向量，指向远离障碍物）"""
        raise NotImplementedError


class CircleObstacle(Obstacle):
    """圆形障碍物"""

    def __init__(self, obs_id, radius=0.1, position=(0.0, 0.0)):
        super().__init__(obs_id, position)
        self.radius = radius

    def distance_to_point(self, point):
        x, y = point
        cx, cy = self.position
        return math.hypot(x - cx, y - cy) - self.radius

    def repulsive_vector(self, point):
        x, y = point
        cx, cy = self.position
        direction = np.array([x - cx, y - cy])
        norm = np.linalg.norm(direction)
        if norm < 1e-6:
            return np.array([1.0, 0.0])
        return direction / norm


class RectangleObstacle(Obstacle):
    """矩形障碍物（支持旋转）"""

    def __init__(self, obs_id, width=0.2, height=0.2, angle=0.0, position=(0.0, 0.0)):
        super().__init__(obs_id, position)
        self.width = width
        self.height = height
        self.angle = angle  # 旋转角 (rad)

    def _to_local(self, point):
        x, y = point
        cx, cy = self.position
        dx = x - cx
        dy = y - cy
        cos_a = math.cos(-self.angle)
        sin_a = math.sin(-self.angle)
        lx = dx * cos_a - dy * sin_a
        ly = dx * sin_a + dy * cos_a
        return lx, ly

    def _closest_point_on_rect(self, point):
        lx, ly = self._to_local(point)
        hw = self.width / 2.0
        hh = self.height / 2.0
        return np.clip(lx, -hw, hw), np.clip(ly, -hh, hh)

    def distance_to_point(self, point):
        lx, ly = self._to_local(point)
        hw = self.width / 2.0
        hh = self.height / 2.0
        dx = max(0.0, abs(lx) - hw)
        dy = max(0.0, abs(ly) - hh)
        return math.hypot(dx, dy)

    def repulsive_vector(self, point):
        cx_local, cy_local = self._closest_point_on_rect(point)
        cos_a = math.cos(self.angle)
        sin_a = math.sin(self.angle)
        wx = self.position[0] + cx_local * cos_a - cy_local * sin_a
        wy = self.position[1] + cx_local * sin_a + cy_local * cos_a
        direction = np.array([point[0] - wx, point[1] - wy])
        norm = np.linalg.norm(direction)
        if norm < 1e-6:
            direction = np.array([point[0] - self.position[0],
                                  point[1] - self.position[1]])
            norm = np.linalg.norm(direction)
            if norm < 1e-6:
                return np.array([1.0, 0.0])
        return direction / norm


class ObstacleAvoidance:
    """基于人工势场法(APF)的避障模块"""

    def __init__(self,
                 influence_distance=1.0,
                 safety_margin=0.2,
                 repulsive_gain=3.0,
                 max_avoidance_angle=math.pi / 2,
                 min_speed_ratio=0.2):
        self.influence_distance = influence_distance
        self.safety_margin = safety_margin
        self.repulsive_gain = repulsive_gain
        self.max_avoidance_angle = max_avoidance_angle
        self.min_speed_ratio = min_speed_ratio
        self.last_min_distance = float('inf')
        # 平滑滤波状态（低通滤波，避免轨迹锯齿）
        self.smoothed_heading_diff = 0.0
        self.smoothed_offset_mag = 0.0
        self.smoothing_factor = 0.1  # 0~1，越小越平滑
        self.max_heading_rate = 0.08  # 单帧最大航向变化(rad)，限制转向速率
        self.path_detour_sides = {}

    def compute_avoidance(self, current_position, current_heading,
                          desired_heading, desired_speed, obstacles,
                          reference_point=None):
        """
        计算避障后期望航向、速度和偏移目标点

        参数:
            current_position: USV当前位置 (x, y)
            current_heading: USV当前航向 (rad)
            desired_heading: 制导给出的期望航向 (rad)
            desired_speed: 制导给出的期望速度 (m/s)
            obstacles: 障碍物列表 [Obstacle, ...]
            reference_point: 制导给出的参考目标点 (x, y)，用于偏移

        返回:
            (modified_heading, modified_speed, modified_target)
        """
        if not obstacles:
            self.last_min_distance = float('inf')
            self.smoothed_heading_diff *= (1.0 - self.smoothing_factor)
            self.smoothed_offset_mag *= (1.0 - self.smoothing_factor)
            return desired_heading, desired_speed, reference_point

        repulsive = np.array([0.0, 0.0])
        min_surface_dist = float('inf')

        for obs in obstacles:
            surface_dist = obs.distance_to_point(current_position) - self.safety_margin
            if surface_dist >= self.influence_distance:
                continue

            # 经典APF排斥力：F = k * (1/d - 1/d0) / d^2
            # 距离越近，力呈非线性急剧增大
            d = max(surface_dist, 0.01)
            d0 = self.influence_distance
            force_mag = self.repulsive_gain * (1.0 / d - 1.0 / d0) / (d * d)

            rep_dir = obs.repulsive_vector(current_position)
            repulsive += rep_dir * force_mag

            if surface_dist < min_surface_dist:
                min_surface_dist = surface_dist

        self.last_min_distance = min_surface_dist

        rep_mag = np.linalg.norm(repulsive)
        if rep_mag < 1e-6:
            # 无障碍物在影响范围内：平滑衰减到0
            self.smoothed_heading_diff *= (1.0 - self.smoothing_factor)
            self.smoothed_offset_mag *= (1.0 - self.smoothing_factor)
            return desired_heading, desired_speed, reference_point

        rep_dir = repulsive / rep_mag

        goal_vec = np.array([math.cos(desired_heading), math.sin(desired_heading)])

        # 切向绕行方向
        tangent = np.array([-rep_dir[1], rep_dir[0]])
        if np.dot(tangent, goal_vec) < 0:
            tangent = -tangent

        # 避障方向 = 径向排斥 + 切向绕行
        avoidance_dir = rep_dir * 0.3 + tangent * 0.95
        avoidance_norm = np.linalg.norm(avoidance_dir)
        if avoidance_norm > 1e-6:
            avoidance_dir = avoidance_dir / avoidance_norm

        avoidance_strength = min(rep_mag, 3.0)  # 限制上限避免力突变
        combined = goal_vec + avoidance_dir * avoidance_strength
        combined_norm = np.linalg.norm(combined)
        if combined_norm < 1e-6:
            combined = avoidance_dir

        modified_heading = math.atan2(combined[1], combined[0])

        # 限制单次转向幅度
        heading_diff = modified_heading - desired_heading
        heading_diff = math.atan2(math.sin(heading_diff), math.cos(heading_diff))
        heading_diff = float(np.clip(heading_diff,
                                     -self.max_avoidance_angle,
                                     self.max_avoidance_angle))
        # 低通滤波平滑航向修正
        self.smoothed_heading_diff = (self.smoothing_factor * heading_diff +
                                      (1.0 - self.smoothing_factor) * self.smoothed_heading_diff)
        # 限制单帧航向变化率，避免急转弯
        prev = getattr(self, '_prev_smoothed_heading_diff', 0.0)
        delta = self.smoothed_heading_diff - prev
        delta = float(np.clip(delta, -self.max_heading_rate, self.max_heading_rate))
        self.smoothed_heading_diff = prev + delta
        self._prev_smoothed_heading_diff = self.smoothed_heading_diff
        modified_heading = desired_heading + self.smoothed_heading_diff
        modified_heading = math.atan2(math.sin(modified_heading),
                                      math.cos(modified_heading))

        # [避障调试 2026-10-27] 避障不能把停车或低速请求抬高到0.1m/s。
        modified_speed = max(0.0, desired_speed)

        # 偏移目标点：让NMPC绕行（小幅度，仅靠近时）
        modified_target = reference_point
        if reference_point is not None and min_surface_dist < self.influence_distance:
            max_offset = 0.4
            t = 1.0 - min_surface_dist / self.influence_distance
            offset_mag = max_offset * (t ** 2)
            # 低通滤波平滑偏移量
            self.smoothed_offset_mag = (self.smoothing_factor * offset_mag +
                                        (1.0 - self.smoothing_factor) * self.smoothed_offset_mag)
            offset = avoidance_dir * self.smoothed_offset_mag
            modified_target = (reference_point[0] + offset[0],
                               reference_point[1] + offset[1])

        return modified_heading, modified_speed, modified_target

    def modify_reference_path(self, reference_point, next_reference_point,
                              obstacles, safety_margin=0.18,
                              vessel_radius=0.12, extra_clearance=0.06):
        """Smoothly bend a short section of the reference route around obstacles.

        Unlike a reactive force, each obstacle keeps one selected passing side
        and the offset fades in and out along the route. This avoids the
        left-right switching that can make a USV oscillate near an obstacle.
        """
        if not obstacles or reference_point is None or next_reference_point is None:
            return reference_point, next_reference_point

        dx = next_reference_point[0] - reference_point[0]
        dy = next_reference_point[1] - reference_point[1]
        segment_length = math.hypot(dx, dy)
        if segment_length < 1e-8:
            return reference_point, next_reference_point

        tangent = (dx / segment_length, dy / segment_length)
        normal = (-tangent[1], tangent[0])
        shifts = [0.0, 0.0]

        for obstacle in obstacles:
            if hasattr(obstacle, 'radius'):
                obstacle_radius = float(obstacle.radius)
            elif hasattr(obstacle, 'width') and hasattr(obstacle, 'height'):
                obstacle_radius = 0.5 * math.hypot(obstacle.width, obstacle.height)
            else:
                continue

            safe_radius = obstacle_radius + safety_margin + vessel_radius
            influence_length = max(0.8, 2.5 * safe_radius)
            ox = obstacle.position[0] - reference_point[0]
            oy = obstacle.position[1] - reference_point[1]
            along = ox * tangent[0] + oy * tangent[1]
            lateral = ox * normal[0] + oy * normal[1]

            # The route already passes outside the required clearance.
            if abs(along) >= influence_length or abs(lateral) >= safe_radius + 0.35:
                continue

            obstacle_id = str(getattr(obstacle, 'obs_id', id(obstacle)))
            if obstacle_id not in self.path_detour_sides:
                if lateral > 0.03:
                    side = -1.0
                elif lateral < -0.03:
                    side = 1.0
                else:
                    # Deterministic choice when the obstacle lies on the path.
                    side = 1.0 if sum(map(ord, obstacle_id)) % 2 == 0 else -1.0
                self.path_detour_sides[obstacle_id] = side
            side = self.path_detour_sides[obstacle_id]

            # [启动/平滑 2026-10-27] C2紧支撑连接，消除abs/max折点和入/出段曲率跳变。
            def smooth_offset(lateral_value):
                # [USV2启动几何修复 2026-10-27] 候选侧朝向障碍时要跨过其中心线。
                # 所需幅度=safe_radius+side*lateral；不能对两侧都减abs(lateral)。
                deficit=safe_radius+extra_clearance+side*lateral_value
                if deficit<=0.:return 0.
                if deficit>=.03:return deficit
                q=deficit/.03
                return .03*(6*q**3-8*q**4+3*q**5)
            def smooth_blend(along_value):
                q=min(1.,abs(along_value)/influence_length)
                return 1.-10*q**3+15*q**4-6*q**5
            required_offset = smooth_offset(lateral)
            blend = smooth_blend(along)
            shifts[0] += side * required_offset * blend

            next_ox = obstacle.position[0] - next_reference_point[0]
            next_oy = obstacle.position[1] - next_reference_point[1]
            next_along = next_ox * tangent[0] + next_oy * tangent[1]
            next_lateral = next_ox * normal[0] + next_oy * normal[1]
            if abs(next_along) < influence_length and abs(next_lateral) < safe_radius + 0.35:
                next_required_offset = smooth_offset(next_lateral)
                next_blend = smooth_blend(next_along)
                shifts[1] += side * next_required_offset * next_blend

        # Bound overlapping detours from several nearby obstacles.
        shifts = [max(-1.2, min(1.2, shift)) for shift in shifts]
        return (
            (reference_point[0] + normal[0] * shifts[0],
             reference_point[1] + normal[1] * shifts[0]),
            (next_reference_point[0] + normal[0] * shifts[1],
             next_reference_point[1] + normal[1] * shifts[1])
        )


# ======================================================================
# AvoidanceCommon
# ======================================================================
"""Shared source geometry, progress clock, physical geometry and experiment journal.

No APF forces, DWA velocity scoring or LCCO optimizer is implemented here.
"""
import math
import time
import json
from collections import deque
from pathlib import Path
import numpy as np
from scipy.interpolate import CubicSpline
from PoolSafety import HULL_RADIUS,NUMERICAL_CLEARANCE,POOL_BOUNDS,hull_wall_clearance

PROJECT_ROOT=Path(__file__).resolve().parent
REFERENCE_PARAMETERS=dict(obstacle_margin_m=.05,influence_m=.25,
    projection_ahead_m=.45,projection_behind_m=.15,speed_cap_mps=.20,
    yaw_rate_cap_rps=.35,acceleration_cap_mps2=.30,
    progress_avoidance_ratio=.45,progress_max_lead_m=.60,
    progress_catchup_gain_rps=.60,progress_catchup_deadband_m=.08,progress_lead_time_s=1.0)

ALGORITHMS = {
    'apf': 'APF（人工势场法）',
    'dwa': 'DWA（动态窗口法）',
    'corridor': 'LCCO（局部走廊约束优化）',
}
ADAPTER_VERSION = 'static-reference-v4-single-vessel-experimental'

def surface_distance(points,obstacle):
    q=np.asarray(points)-obstacle.position
    if hasattr(obstacle,'radius'):return np.linalg.norm(q,axis=-1)-obstacle.radius
    a=getattr(obstacle,'angle',0.);c,s=np.cos(a),np.sin(a)
    local=np.stack((q[...,0]*c+q[...,1]*s,-q[...,0]*s+q[...,1]*c),axis=-1)
    return np.linalg.norm(np.maximum(abs(local)-[obstacle.width/2,obstacle.height/2],0),axis=-1)

def segment_surface_distance(a, b, obstacle):
    """Exact minimum physical surface distance of each straight segment.

    Rectangles use their actual rotated shape, not a circumscribed circle.
    """
    delta = b-a;norm = np.sum(delta**2, axis=-1)
    if hasattr(obstacle, 'radius'):
        t = np.clip(np.sum((obstacle.position-a)*delta, axis=-1)/np.maximum(norm, 1e-20), 0., 1.)
        return np.linalg.norm(a+t[..., None]*delta-obstacle.position, axis=-1)-obstacle.radius
    angle = getattr(obstacle, 'angle', 0.);c, s = np.cos(angle), np.sin(angle)
    rotation = np.array([[c,-s],[s,c]])
    start = (a-obstacle.position)@rotation;end = (b-obstacle.position)@rotation
    half = np.array([obstacle.width, obstacle.height])/2
    d = end-start;length = np.sum(d**2,axis=-1)
    result = np.minimum(np.linalg.norm(np.maximum(abs(start)-half,0.),axis=-1),
                        np.linalg.norm(np.maximum(abs(end)-half,0.),axis=-1))
    for corner in ((-1,-1),(-1,1),(1,-1),(1,1)):
        vertex = half*corner
        t = np.clip(np.sum((vertex-start)*d,axis=-1)/np.maximum(length,1e-20),0.,1.)
        result = np.minimum(result,np.linalg.norm(start+t[...,None]*d-vertex,axis=-1))
    stationary = abs(d)<1e-14
    safe_d = np.where(stationary,1.,d)
    t1 = (-half-start)/safe_d;t2 = (half-start)/safe_d
    enter = np.where(stationary,-np.inf,np.minimum(t1,t2)).max(axis=-1)
    leave = np.where(stationary,np.inf,np.maximum(t1,t2)).min(axis=-1)
    hit = (np.maximum(enter,0.)<=np.minimum(leave,1.))&~np.any(stationary&(abs(start)>half),axis=-1)
    return np.where(hit,0.,result)

def boundary_vectors(points, obstacle):
    """Exact obstacle surface distance and outward normals; common shapes."""
    q = np.asarray(points)-obstacle.position
    if hasattr(obstacle, 'radius'):
        distance = np.linalg.norm(q, axis=-1)
        n = q/np.maximum(distance[..., None], 1e-10)
        n = np.where((distance < 1e-10)[..., None], [1., 0.], n)
        return distance-obstacle.radius, n
    a = getattr(obstacle, 'angle', 0.);c, s = np.cos(a), np.sin(a)
    rot = np.array([[c, -s], [s, c]])
    local = q@rot;half = np.array([obstacle.width, obstacle.height])/2
    delta = local-np.clip(local, -half, half)
    distance = np.linalg.norm(delta, axis=-1)
    inside = distance < 1e-10
    if inside.any():
        axis = np.argmin(half-abs(local[inside]), axis=-1)
        delta[inside] = 0.
        rows = np.flatnonzero(inside)
        delta[rows, axis] = np.where(local[rows, axis] >= 0., 1., -1.)
    normals = delta/np.maximum(np.linalg.norm(delta, axis=-1, keepdims=True), 1e-10)
    return distance, normals@rot.T

class CurveReference:
    def __init__(self, phases, source, closed=True, wall_clearance=NUMERICAL_CLEARANCE, parameters=None):
        self.phases=np.asarray(phases,dtype=float)
        self.source=np.asarray(source,dtype=float)
        if (self.source.shape!=(len(self.phases),2) or len(self.phases)<3
                or not np.isfinite(self.source).all() or not np.all(np.diff(self.phases)>0)):
            raise ValueError('在线APF需要有限、非零长度的原轨迹')
        self.arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(self.source,axis=0),axis=1))]
        if np.any(np.diff(self.arc)<=1e-10):
            raise ValueError('在线APF原轨迹存在零长度段')
        self.length=float(self.arc[-1]);self.end=float(self.phases[-1]);self.closed=bool(closed)
        self.spline=CubicSpline(self.arc,self.source,bc_type='periodic' if closed else 'natural')
        self.parameters=dict(REFERENCE_PARAMETERS if parameters is None else parameters,wall_clearance_m=float(wall_clearance),
                             approach_turn_time_s=0.,force_response_scale=1.,
                             advance_goal_with_reference=False,field_micro_steps=1,clear_goal_progress_ratio=0.)
        self.station=0.;self.force_evaluations=0;self.last={}
        self.command_heading=None;self.command_position=None;self.command_speed=None
        self.goal_station=0.
        self.reference_station=0.;self.reference_speed=0.

    def configure_curve(self,kind):
        # Common ellipse projection and catch-up rules, shared by all methods.
        if kind=='椭圆':
            self.parameters.update(progress_catchup_gain_rps=1.2,
                progress_catchup_deadband_m=.04,progress_catchup_speed_cap_mps=.28,
                projection_search_ahead_m=self.length/2)

    def point(self, station):
        s=station % self.length if self.closed else float(np.clip(station,0,self.length))
        return self.spline(s)

    def phase(self, station):
        if self.closed:
            cycle=math.floor(station/self.length)
            return float(cycle*self.end+np.interp(station-cycle*self.length,self.arc,self.phases))
        return float(np.interp(np.clip(station,0,self.length),self.arc,self.phases))

    def project(self, position, previous):
        """Local ordered segment projection; never select the other figure-eight lobe."""
        p=np.asarray(position,dtype=float)
        lo=max(0.,previous-self.parameters['projection_behind_m'])
        search_ahead=self.parameters.get('projection_search_ahead_m',self.parameters['projection_ahead_m'])
        hi=previous+search_ahead
        if not self.closed:hi=min(hi,self.length)
        candidates=[]
        for cycle in range(max(0,int(lo/self.length)),int(hi/self.length)+1):
            a=self.arc[:-1]+cycle*self.length;b=self.arc[1:]+cycle*self.length
            mask=(b>=lo)&(a<=hi)
            if not np.any(mask):continue
            start=self.source[:-1][mask];delta=np.diff(self.source,axis=0)[mask]
            fraction=np.sum((p-start)*delta,axis=1)/np.sum(delta*delta,axis=1)
            fraction=np.clip(fraction,np.maximum(0,(lo-a[mask])/(b[mask]-a[mask])),
                             np.minimum(1,(hi-a[mask])/(b[mask]-a[mask])))
            distances=np.linalg.norm(p-(start+fraction[:,None]*delta),axis=1)
            i=int(np.argmin(distances))
            candidates.append((float(distances[i]),float(a[mask][i]+fraction[i]*(b[mask][i]-a[mask][i]))))
        if not candidates:return previous
        projected=max(previous,min(candidates)[1])
        # A convex ellipse detour may pass beyond the short local search.
        # Search its forward half-perimeter, but retain the old commit bound.
        if search_ahead>self.parameters['projection_ahead_m']:
            return min(previous+self.parameters['projection_ahead_m'],projected)
        return projected

    def advance_reference(self, state, obstacles, dt, desired_speed):
        """Govern original-curve timing; measured projection remains independent."""
        state=np.asarray(state,dtype=float)
        if state.shape!=(6,) or not np.isfinite(state).all() or not np.isfinite(dt) or dt<=0 or not np.isfinite(desired_speed):
            raise ValueError('循迹进度反馈或时间步长无效')
        cfg=self.parameters;position=state[3:5]
        error=float(np.linalg.norm(position-self.point(self.station)))
        near=any(o.distance_to_point(position)-HULL_RADIUS-cfg['obstacle_margin_m']<cfg['influence_m'] for o in obstacles)
        avoiding=near or error>.08
        cap=min(max(0.,desired_speed),cfg['speed_cap_mps'])
        target=cap*(cfg['progress_avoidance_ratio'] if avoiding else 1.)
        lag=max(0.,self.station-self.reference_station)
        # Ellipse may briefly advance the original-curve reference faster to
        # catch measured progress. The vessel/APF command speed cap is unchanged.
        catchup_cap=min(max(0.,desired_speed),cfg.get('progress_catchup_speed_cap_mps',cfg['speed_cap_mps']))
        catchup=min(catchup_cap-target,cfg['progress_catchup_gain_rps']*max(0.,lag-cfg['progress_catchup_deadband_m']))
        target+=catchup
        # Brake before the reference outruns the measured local projection.
        available=max(0.,self.station+cfg['progress_max_lead_m']-self.reference_station)
        target=min(target,math.sqrt(2*cfg['acceleration_cap_mps2']*available))
        # Start braking early enough that the hard lead clamp cannot violate dv.
        if 'progress_lead_time_s' in cfg:
            target=min(target,available/cfg['progress_lead_time_s'])
        previous=self.reference_station
        self.reference_speed=float(np.clip(target,max(0.,self.reference_speed-cfg['acceleration_cap_mps2']*dt),
                                            self.reference_speed+cfg['acceleration_cap_mps2']*dt))
        step=min(self.reference_speed*dt,available)
        if not self.closed:step=min(step,max(0.,self.length-self.reference_station))
        self.reference_station+=step
        self.reference_speed=step/dt
        return dict(reference_station_m=self.reference_station,reference_phase=self.phase(self.reference_station),
            path_reference_speed_mps=self.reference_speed,path_reference_target_speed_mps=target,
            path_reference_step_m=self.reference_station-previous,path_reference_avoiding=bool(avoiding),
            path_reference_lead_m=self.reference_station-self.station,
            path_reference_catchup_mps=catchup,path_reference_catchup_active=bool(catchup>1e-10),
            path_reference_lag_before_m=lag,path_reference_speed_limit_mps=catchup_cap)

class OnlineReferenceAdapter(CurveReference):
    def close(self):
        """Default no-op for planners without a background resource."""
        pass

    def field(self,*args,**kwargs):
        raise AssertionError('DWA/候选不得调用APF势场')

    def select_goal(self,*args,**kwargs):
        raise AssertionError('DWA/候选不得调用APF目标选择')

    def point(self,station):
        if self.closed:return super().point(station)
        return self.spline(np.clip(station,0.,self.length))

    def preview(self,state,obstacles,count,dt,desired_speed):
        begin=time.perf_counter();state=np.asarray(state,dtype=float)
        if state.shape!=(6,) or not np.isfinite(state).all() or count<1 or count>30 or not np.isfinite(dt) or dt<=0:
            raise ValueError('在线局部参考状态或时域无效')
        pose=state[3:5].copy() if self.command_position is None else self.command_position.copy()
        heading=float(state[5]) if self.command_heading is None else self.command_heading
        speed=max(0.,float(state[0])) if self.command_speed is None else self.command_speed
        previous_velocity=self.dwa_previous.copy() if self.algorithm=='dwa' else None
        memory_before=({name:dict(getattr(self.dwa,name,{})) for name in
            ('goal_sides','preparation_history','preparation_consumed')} if self.algorithm=='dwa' else None)
        plan=self._dwa_preview if self.algorithm=='dwa' else self._corridor_preview
        rows,meta=plan(pose,heading,speed,obstacles,count,dt,desired_speed)
        contacts=getattr(self,'dynamic_contacts',())
        if contacts:
            times=np.arange(len(rows))*dt
            velocity=state[0]*np.array([np.cos(state[5]),np.sin(state[5])])
            if not check_paths(rows[:,3:5],times,state[3:5],velocity,
                               state[5],contacts,getattr(self,'dynamic_now',0.),
                               self.parameters['obstacle_margin_m'],rows[:,5],
                               # COLREGs give-way side is applied where the
                               # nominal geometry is known (the LCCO corridor);
                               # an absolute heading test would veto every
                               # reference that follows a curved nominal track.
                               enforce_rules=False)[0]:
                detail=path_diagnostics(rows[:,3:5],times,state[3:5],velocity,state[5],
                    contacts,getattr(self,'dynamic_now',0.),self.parameters['obstacle_margin_m'])
                closest=min(detail,key=lambda item:item['minimum_gap_m'])
                raise ValueError('动态障碍净空或适用规则约束不满足；未输出参考'
                    f"（{closest['obs_id']} 净空{closest['minimum_gap_m']:.3f}m "
                    f"会遇{closest['kind']}/{closest['duty']}）")
        if not np.isfinite(rows).all():raise ValueError('在线局部参考包含非有限值')
        if hull_wall_clearance(rows[:,3:5]).min()<self.parameters['wall_clearance_m']-1e-8:
            raise ValueError('运行中局部参考触及池壁裕度；未切换算法')
        for obstacle in obstacles:
            if segment_surface_distance(rows[:-1,3:5],rows[1:,3:5],obstacle).min()<HULL_RADIUS+self.parameters['obstacle_margin_m']-1e-8:
                raise ValueError('运行中局部参考障碍净空不足；未切换算法')
        self.command_position=rows[1,3:5].copy();self.command_heading=float(rows[1,5]);self.command_speed=float(rows[1,0])
        self.planning_updates+=1
        self.last=dict(meta,algorithm=self.algorithm,source_station_m=self.station,source_phase=self.phase(self.station),
            compute_seconds=time.perf_counter()-begin,planning_updates=self.planning_updates,
            reference_generation='online_local',offline_avoidance_route=False)
        if self.algorithm=='dwa':self._record_dwa_stagnation(state,obstacles,dt,pose,heading,speed,previous_velocity,memory_before)
        return rows


def OnlineLocalReference(phases,source,kind,algorithm,wall_clearance,closed=True):
    """Compatibility factory: dispatch to one independent local planner."""
    if algorithm=='dwa':
        return OnlineDWA(phases,source,kind,algorithm,wall_clearance,closed)
    if algorithm=='corridor':
        return OnlineLCCO(phases,source,kind,algorithm,wall_clearance,closed)
    raise ValueError('未知在线局部算法')

class StaticRunLog:
    """One committed frame per entry; failures and truncation stay explicit."""
    def __init__(self):
        self.history = deque(maxlen=30000);self.status = 'not_started';self.scene = None
        self.failure = None;self.frames = 0;self.initial_boats = {};self.wall_start = None
        self.observations = {};self.avoidance_success = None

    def begin(self, scene):
        self.history.clear();self.scene = scene;self.status = 'planning';self.failure = None
        self.frames = 0;self.initial_boats = {};self.wall_start = time.monotonic()
        self.observations = {};self.avoidance_success = None

    def fail(self, error):
        self.failure = str(error);self.status = 'failed';self.avoidance_success = False

    def finish(self):
        if self.status not in ('failed', 'not_started'):self.status = 'stopped'

    def observe_apf(self, starts, ends, obstacles, offsets, phase_end, required_wall, label='纯APF'):
        """Observe committed dynamics, never reject/repair them for static contact.

        Sweeps use 51 temporal samples of each straight frame segment. The
        distance Lipschitz bound is logged separately, not called a collision.
        Physical impact response is absent from the ARX model.
        """
        frame=self.history[-1];messages=[];keys=list(offsets)
        swept=starts[None]+np.linspace(0.,1.,51)[:,None,None]*(ends-starts)[None]
        sampling_error=float(np.linalg.norm(ends-starts,axis=1).max()/100.)
        gaps=np.full(len(keys),np.inf)
        for obstacle in obstacles:gaps=np.minimum(gaps,(surface_distance(swept,obstacle)-HULL_RADIUS).min(axis=0))
        minimum=float(gaps.min()) if obstacles else None
        frame['apf_observation']={'swept_obstacle_gap_sampled_m':minimum,
            'swept_obstacle_gap_lower_bound_m':minimum-sampling_error if obstacles else None,
            'sweep_sampling_error_bound_m':sampling_error,'events':[]}
        def record(kind,condition,label,value):
            if not condition:return
            frame['apf_observation']['events'].append(kind)
            event=self.observations.get(kind)
            if event is None:
                event=self.observations[kind]={'first_frame':frame['frame'],
                    'first_time_s':frame['simulation_time_s'],'first_value':value,'frames':0}
                messages.append(algorithm_label+'仿真：'+label+'，已记录并继续（不代表避障成功）')
            event['frames']+=1;event['last_time_s']=frame['simulation_time_s']
            self.avoidance_success=False
        algorithm_label=label
        record('obstacle_collision',minimum is not None and minimum<=0.,'船体与障碍物重叠',minimum)
        record('obstacle_margin_violation',bool(np.any(gaps<np.r_[.05,np.full(len(keys)-1,.04)]-1e-8)),
               '障碍安全裕度不足',minimum)
        record('wall_margin_violation',frame['wall_gap_m']<required_wall-1e-8,'池壁安全裕度不足',frame['wall_gap_m'])
        error=max((abs(frame['pair_distances_m'][a+'-'+b]-np.linalg.norm(np.asarray(offsets[a][:2])-offsets[b][:2]))
                   for i,a in enumerate(keys) for b in keys[i+1:]),default=0.)
        record('spacing_error',error>.03,'船间距偏差超过3厘米',float(error))
        tracking=max(float(np.linalg.norm(np.asarray(b['state'][3:5])-b['reference'])) for b in frame['boats'].values())
        record('tracking_error',tracking>.03,'参考跟踪误差超过3厘米',tracking)
        # A five-model-second window; count frames, not wall-clock compute time.
        if len(self.history)>=51:
            old=self.history[-51]
            actual_phase=lambda h:h.get('online_apf',h.get('online_local',{})).get('committed_source_phase',h['phase_after'])
            progress=(actual_phase(frame)-actual_phase(old))/max(phase_end,1e-8)
            displacement=max(float(np.linalg.norm(ends[i]-np.asarray(old['boats'][k]['state'][3:5]))) for i,k in enumerate(keys))
            record('stagnation',progress<.001 and displacement<.02,'连续5模型秒几乎没有前进',
                   {'lap_progress':float(progress),'max_displacement_m':displacement})
            mean_pace=float(np.mean([h['reference_pace_mps'] for h in list(self.history)[-50:]]))
            record('slow_progress',mean_pace<.025 and displacement<.125,'连续5模型秒低速蠕动',
                   {'mean_reference_pace_mps':mean_pace,'max_displacement_m':displacement})
        return messages

    def export(self, path, plan):
        if self.status == 'running':raise ValueError('请先停止实验再导出日志')
        payload = dict(kind='return_tracking' if self.scene and self.scene.get('tracking_mode')=='RTracking'
                       else 'static_single_vessel_comparison' if self.scene and self.scene.get('experiment_scope')=='single_vessel'
                       else 'static_formation_comparison', schema_version=2, adapter_version=ADAPTER_VERSION,
                       scene=self.scene, status=self.status, failure=self.failure, frames=self.frames,
                       history_truncated=self.frames > len(self.history), initial_boats=self.initial_boats,
                       observations=self.observations,avoidance_success=self.avoidance_success,
                       outcome='failure_observed' if self.observations else 'execution_error' if self.failure else 'not_evaluated',
                       plan=plan, state_columns=['u','v','r','x','y','heading'], simulation_dt_s=.1 if self.scene and self.scene.get('simulation') else None,
                       units=dict(position='m', angle='rad', speed='m/s', yaw_rate='rad/s',
                                  commanded_thrust='model input, not measured thrust; calibration pending'), history=list(self.history))
        Path(path).write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding='utf-8')

SOURCE_FILES=('Avoidance.py','TrajectoryPlotWidget.py','USVController.py','PoolSafety.py',
    'NavigationGeometry.py','MainWindow.py','MotionCapture.py','CommandManager.py','USVManager.py','UDPComm.py',
    'NavigationSafety.py','SoftTerminalMPC.py','SoftTerminalPanel.py','ADRCPanel.py','PlainTracking.py','OriginalBehavior.py')

def source_hashes(names=SOURCE_FILES):
    from hashlib import sha256
    return {name:sha256((PROJECT_ROOT/name).read_bytes()).hexdigest() for name in names}


# ======================================================================
# DynamicAvoidance
# ======================================================================
"""Opt-in constant-speed contacts with pool-wall reflections and shared safety gate.

Simulation only. Coordinates are metres in the pool world frame; headings are radians.
"""
from dataclasses import dataclass
import math
import numpy as np
from PoolSafety import HULL_RADIUS, POOL_BOUNDS

DYNAMIC_LOOKAHEAD_S = 5.


@dataclass(frozen=True)
class MovingContact:
    obs_id: str
    initial_position: tuple
    radius: float
    speed: float
    heading: float

    def __post_init__(self):
        xmin,xmax,ymin,ymax=POOL_BOUNDS
        x,y=self.initial_position
        if (self.radius<=0 or self.speed<0 or not np.isfinite((x,y,self.radius,self.speed,self.heading)).all()
                or not xmin+self.radius<=x<=xmax-self.radius
                or not ymin+self.radius<=y<=ymax-self.radius):
            raise ValueError('动态圆的初始位置、半径或速度超出水池范围')

    @property
    def velocity(self):
        return np.array((self.speed * math.cos(self.heading), self.speed * math.sin(self.heading)))

    def position_at(self, seconds):
        t=np.asarray(seconds,dtype=float)
        bounds=((POOL_BOUNDS[0]+self.radius,POOL_BOUNDS[1]-self.radius),
                (POOL_BOUNDS[2]+self.radius,POOL_BOUNDS[3]-self.radius))
        coordinates=[]
        for axis,(low,high) in enumerate(bounds):
            length=high-low
            phase=np.mod(self.initial_position[axis]-low+self.velocity[axis]*t,2*length)
            coordinates.append(low+np.minimum(phase,2*length-phase))
        return np.stack(coordinates,axis=-1)

    def velocity_at(self, seconds):
        t=np.asarray(seconds,dtype=float)
        bounds=((POOL_BOUNDS[0]+self.radius,POOL_BOUNDS[1]-self.radius),
                (POOL_BOUNDS[2]+self.radius,POOL_BOUNDS[3]-self.radius))
        components=[]
        for axis,(low,high) in enumerate(bounds):
            length=high-low
            phase=np.mod(self.initial_position[axis]-low+self.velocity[axis]*t,2*length)
            signed=self.velocity[axis]*np.where(phase<length,1.,-1.)
            signed=np.where(np.isclose(phase,0.,atol=1e-12),abs(self.velocity[axis]),signed)
            signed=np.where(np.isclose(phase,length,atol=1e-12),-abs(self.velocity[axis]),signed)
            components.append(signed)
        return np.stack(components,axis=-1)

    def heading_at(self, seconds):
        velocity=self.velocity_at(seconds)
        return np.arctan2(velocity[...,1],velocity[...,0])


def random_contacts(count, seed, radius=.06, speed_range=(.04, .12)):
    rng = np.random.default_rng(seed)
    xmin, xmax, ymin, ymax = POOL_BOUNDS
    pad = HULL_RADIUS + radius + .10
    return [MovingContact(f'moving{i+1}', tuple(rng.uniform((xmin+pad, ymin+pad),
        (xmax-pad, ymax-pad))), radius, float(rng.uniform(*speed_range)),
        float(rng.uniform(-math.pi, math.pi))) for i in range(count)]


def encounter(ego_position, ego_velocity, ego_heading, contact, now, horizon=5.):
    relative = contact.position_at(now) - np.asarray(ego_position)
    # Piecewise reflections invalidate one global straight-line CPA formula.
    future=np.linspace(0.,horizon,max(2,int(math.ceil(horizon/.05))+1))
    separation=contact.position_at(now+future)-(np.asarray(ego_position)+future[:,None]*ego_velocity)
    nearest=int(np.argmin(np.linalg.norm(separation,axis=1)))
    tcpa=float(future[nearest]);dcpa=float(np.linalg.norm(separation[nearest]))
    bearing = math.atan2(relative[1], relative[0]) - ego_heading
    bearing = math.atan2(math.sin(bearing), math.cos(bearing))
    course = math.atan2(math.sin(float(contact.heading_at(now))-ego_heading),
                        math.cos(float(contact.heading_at(now))-ego_heading))
    risk = tcpa <= horizon and dcpa < HULL_RADIUS + contact.radius + .05
    astern = abs(bearing) > 5*math.pi/6
    if astern and abs(course) < math.pi/3:
        kind, duty = 'overtaken', 'stand_on'
    elif abs(course) < math.pi/3 and abs(bearing) < math.pi/6:
        kind, duty = 'overtaking', 'give_way'
    elif abs(abs(course)-math.pi) < math.pi/4 and abs(bearing) < math.pi/4:
        kind, duty = 'head_on', 'give_way_starboard'
    # World frame is y-up with counter-clockwise headings, so a negative
    # relative bearing is on the ego vessel's starboard (right) side.
    elif -5*math.pi/6 < bearing < 0:
        kind, duty = 'crossing_starboard', 'give_way'
    else:
        kind, duty = 'crossing_port', 'stand_on'
    # Rule 17: stand-on vessel may act once risk becomes immediate.
    if duty == 'stand_on' and risk and tcpa < 1.5:
        duty = 'emergency_action'
    return dict(kind=kind, duty=duty, risk=risk, dcpa=dcpa, tcpa=tcpa,
                bearing=bearing)


# The corridor normal is the left normal (-t_y, t_x) of the direction of
# travel, so a positive lateral offset is port and a negative offset is
# starboard. Call sites use this constant instead of hard-coded signs.
STARBOARD_SIDE = -1


def starboard_required(rule):
    """True when the give-way rule requires the ego vessel to keep starboard.

    ``kind`` describes the geometric encounter and ``duty`` the responsibility;
    they are different fields. Rule 14 (head-on) is the only duty named
    ``give_way_starboard``; a crossing in which the other vessel is on the
    ego's starboard side (Rule 15) is a ``crossing_starboard`` kind with a
    plain ``give_way`` duty, and this project also restricts that corridor to
    starboard. Overtaking (``give_way`` but not crossing) and stand-on /
    emergency cases are deliberately not restricted.
    """
    return (rule.get('duty') == 'give_way_starboard'
            or rule.get('kind') == 'crossing_starboard')


def check_paths(points, times, ego_position, ego_velocity, ego_heading, contacts,
                now, margin=.05, headings=None, enforce_rules=True):
    """Return one admissibility flag per path, including every timed segment."""
    paths = np.asarray(points, dtype=float)
    if paths.ndim == 2: paths = paths[None]
    times = np.asarray(times, dtype=float)
    if len(times)!=paths.shape[1] or len(times)<2 or np.diff(times).min()<0:
        raise ValueError('动态碰撞检查需要递增且与路径对应的时间轴')
    # Subdivide each ego segment so a wall reflection cannot hide between samples.
    dense_times=[times[0]];dense_points=[paths[:,0]]
    for index,span in enumerate(np.diff(times)):
        steps=max(1,int(math.ceil(span/.025)))
        fractions=np.arange(1,steps+1)/steps
        dense_times.extend(times[index]+span*fractions)
        dense_points.extend(paths[:,index]+fraction*(paths[:,index+1]-paths[:,index])
                            for fraction in fractions)
    dense_times=np.asarray(dense_times);dense_paths=np.stack(dense_points,axis=1)
    valid = np.ones(len(paths), dtype=bool)
    for contact in contacts:
        centers = contact.position_at(now + dense_times)
        relative = dense_paths - centers[None]
        limit = HULL_RADIUS + contact.radius + margin
        valid &= np.all(np.linalg.norm(relative, axis=-1) >= limit-1e-9, axis=1)
        delta = relative[:, 1:] - relative[:, :-1]
        fraction = np.clip(-np.sum(relative[:, :-1]*delta, axis=-1) /
                           np.maximum(np.sum(delta*delta, axis=-1), 1e-12), 0., 1.)
        closest = relative[:, :-1] + fraction[..., None]*delta
        valid &= np.all(np.linalg.norm(closest, axis=-1) >= limit-1e-9, axis=1)
        if not enforce_rules or headings is None: continue
        rule = encounter(ego_position, ego_velocity, ego_heading, contact, now)
        if not rule['risk']: continue
        headings_array=np.asarray(headings)
        if headings_array.ndim==1:headings_array=headings_array[None]
        turns = np.arctan2(np.sin(headings_array[:, 1]-ego_heading),
                           np.cos(headings_array[:, 1]-ego_heading))
        if rule['duty'] == 'give_way_starboard':
            valid &= turns <= 1e-3
        elif rule['duty'] == 'give_way' and rule['kind'] == 'crossing_starboard':
            # Rule 15/16: do not cross ahead of a give-way contact. Judge the
            # constraint at the closest-approach sample, not at the path end:
            # a long path always continues ahead and would veto every route.
            distance = np.linalg.norm(relative, axis=-1)
            nearest = np.argmin(distance, axis=1)
            rows = np.arange(len(paths))
            center_near = centers[nearest]
            path_near = dense_paths[rows, nearest]
            heading_near = contact.heading_at(now + dense_times[nearest])
            ahead = np.sum((path_near - center_near) *
                           np.stack((np.cos(heading_near), np.sin(heading_near)), axis=-1), axis=-1)
            valid &= ahead <= 0.
        elif rule['duty'] == 'stand_on':
            valid &= abs(turns) < math.pi/6
    return valid


def path_diagnostics(points, times, ego_position, ego_velocity, ego_heading, contacts, now,
                     margin=.05):
    """Closest gap and encounter classification per contact, for error messages."""
    paths = np.asarray(points, dtype=float)
    if paths.ndim == 2: paths = paths[None]
    times = np.asarray(times, dtype=float)
    report = []
    for contact in contacts:
        centers = contact.position_at(now + times)
        gap = float(np.min(np.linalg.norm(paths - centers[None], axis=-1))
                    - HULL_RADIUS - contact.radius)
        rule = encounter(ego_position, ego_velocity, ego_heading, contact, now)
        report.append(dict(obs_id=contact.obs_id, minimum_gap_m=gap, kind=rule['kind'],
                           duty=rule['duty'], risk=bool(rule['risk']),
                           tcpa_s=float(rule['tcpa']), dcpa_m=float(rule['dcpa'])))
    return report


# ======================================================================
# DynamicTracking
# ======================================================================
"""Dynamic-only APF guidance and DWA recovery preferences.

No static defaults, ship model, controller or LCCO policy is changed here.
"""
import math
import numpy as np
from PoolSafety import HULL_RADIUS,hull_wall_clearance


def apf_parameters(parameters):
    return dict(parameters,attraction=2.4,goal_uses_measured_projection=True,
                goal_lookahead_m=.18,local_goal_return=True,local_return_min_ahead_m=.08,
                local_return_ontrack_m=.02,local_return_error_band_m=.10,
                force_response_scale=.25,field_micro_steps=5)


def apf_contact_force(controller,position,heading,speed,now,contacts):
    p=np.asarray(position,dtype=float)
    station=controller.project(p,controller.station)
    tangent=controller.spline(station%controller.length if controller.closed else station,1)
    forward=tangent/max(float(np.linalg.norm(tangent)),1e-12)
    left=np.array([-forward[1],forward[0]])
    source_heading=math.atan2(forward[1],forward[0])
    velocity=max(.12,float(speed))*forward
    sides=getattr(controller,'_dynamic_side_memory',None)
    if sides is None:controller._dynamic_side_memory=sides={}
    force=np.zeros(2);cap=math.inf;active=[]
    for contact in contacts:
        relative=contact.position_at(now)-p
        distance=float(np.linalg.norm(relative));gap=distance-HULL_RADIUS-contact.radius
        info=encounter(p,velocity,source_heading,contact,now,horizon=5.)
        closing=float(np.dot(relative,contact.velocity_at(now)-velocity))<0
        if (not info['risk'] and gap>=.55) or (not closing and gap>.22):
            sides.pop(contact.obs_id,None)
            continue
        active.append(contact.obs_id)
        if contact.obs_id not in sides:
            # Choose the passing side in the source frame at predicted CPA,
            # not the changing bow frame. A turning bow must not rotate the
            # lateral force into a self-sustaining orbit.
            future=contact.position_at(now+info['tcpa'])-(p+velocity*info['tcpa'])
            cross=float(future@left)
            transverse=float(contact.velocity_at(now)@left)
            same_course=float(contact.velocity_at(now)@forward)>contact.speed*.5
            second=controller.spline(station%controller.length if controller.closed else station,2)
            bend=float(tangent[0]*second[1]-tangent[1]*second[0])
            if same_course and float(relative@forward)>0 and abs(bend)>1e-8:
                # Pass a slower co-directional target on the shorter, inside
                # side of a source bend. The outside lane otherwise increases
                # bend radius while the source-curvature cap keeps ego abreast
                # of the target and delays recovery indefinitely.
                sides[contact.obs_id]=float(np.sign(bend))
            else:
                sides[contact.obs_id]=(-1. if transverse>0 else 1.) if abs(transverse)>.025 else (-1. if cross>=0 else 1.)
        if float(contact.velocity_at(now)@forward)<-contact.speed*.5 and gap>.22:
            # A reflected head-on contact may make the CPA-selected side point
            # into the pool wall. Resolve this while there is still room, not
            # after radial contact and wall forces have cancelled at the edge.
            side=sides[contact.obs_id]
            trials=np.array([p+.40*forward+side*.35*left,
                             p+.40*forward-side*.35*left])
            space=hull_wall_clearance(trials)
            if space[0]<.08 and space[1]>space[0]+.12:
                sides[contact.obs_id]=-side
        floor=max(.025,gap-controller.parameters['obstacle_margin_m'])
        radial=controller.parameters['repulsion']*max(0.,1/floor-1/.45)/floor**2
        force+=min(.8,radial)*(-relative/max(distance,1e-10))
        exposure=float(np.clip((.55-gap)/.45,0.,1.))
        weight=max(.25 if info['risk'] else 0.,exposure)
        gain=float(getattr(controller,'_dynamic_response_gain',1.))
        force+=gain*weight*(.10*forward+.90*sides[contact.obs_id]*left)
        if gap<.20:
            cap=min(cap,math.sqrt(2*controller.parameters['acceleration_cap_mps2']*max(0.,gap-.02)))
    return force,cap,active


# ======================================================================
# APF
# ======================================================================
"""APF: online pure attraction/radial repulsion and retained field references."""
import math
import time
import copy
import numpy as np
from scipy.interpolate import BPoly,CubicSpline
from scipy.ndimage import gaussian_filter1d
from PoolSafety import HULL_RADIUS,NUMERICAL_CLEARANCE,POOL_BOUNDS,hull_wall_clearance,live_obstacle_margin,LIVE_REFERENCE_SPEED_CAP

# 在线APF参数
PARAMETERS = dict(attraction=1.2, repulsion=.00015, influence_m=.25,
    wall_repulsion=.00015, wall_influence_m=.15, distance_floor_m=.005,
    obstacle_margin_m=.05, goal_lookahead_m=.25, projection_ahead_m=.45,
    projection_behind_m=.15, speed_cap_mps=.20, yaw_rate_cap_rps=.35,
    acceleration_cap_mps2=.30, reference_tracking_band_m=.12,
    reference_integration='continuous_command_one_step', first_force_pose='measured',
    goal_search_ahead_m=1.2, goal_sample_step_m=.02,
    goal_selection='ordered_free_source_goal', heading_slew_cap_rps=.85,
    progress_avoidance_ratio=.45, progress_max_lead_m=.60,
    progress_catchup_gain_rps=.60, progress_catchup_deadband_m=.08,
    # Shared original-curve clock for APF, DWA and the corridor candidate.
    progress_lead_time_s=1.0)

# 当前在线APF入口
class OnlineAPF(CurveReference):
    def __init__(self,phases,source,closed=True,wall_clearance=NUMERICAL_CLEARANCE):
        super().__init__(phases,source,closed,wall_clearance,parameters=PARAMETERS)
        self.live_heading_parameters=dict(brake_time_s=2.,field_rate_filter_s=.5,max_correction_rad=.35)
        self._live_field_heading_history=None
        self.live_yaw_feedback_parameters=dict(filter_time_s=1.,limit_rps2=1.,slew_rps3=.30)
        self.live_yaw_disturbance=0.
        self._live_yaw_feedback_details={}
        self.live_alignment_parameters=dict(enter_rad=math.pi/3,exit_rad=math.pi/9)
        self._live_alignment_active=False
        self.live_entry_parameters=dict(release_distance_m=.03)
        self._live_entry_enabled=False
        self._live_entry_active=False
        self._live_entry_station=0.
        self._live_entry_initial_station=0.
        self._live_initialized=False
        self._live_avoidance_phase='source_tracking'
        self._live_avoidance_min_gap_m=math.inf
        self._live_obstacle_turn_sign=0
        self._live_goal_floor_station=None
        self._live_obstacle_contour_id=None
        self._live_contour_heading_capture=False
        self.curve_kind=None
        self.live_eight_parameters=dict(goal_selection='nearest_visible_ordered_source',
            goal_min_ahead_m=.10,goal_endpoint_reserve_m=.01,
            approach_turn_time_s=3.,measured_coast_preview_s=3.,
            measured_maneuver_speed_mps=.06,measured_low_speed_stop_preview_s=1.,
            repulsion=.0015,influence_m=.45,
            return_goal_search_ahead_m=1.8,
            alignment_motion=dict(translation_enter_mps=.06,translation_exit_mps=.04,
                maximum_pwm_difference=300.,yaw_rate_cap_rps=.35,
                low_speed_maximum_pwm_difference=500.,yaw_response_min_rps=.15,
                difference_slew_pwm_per_s=100.))
        self._live_obstacle_approach_details={}
        self._live_forward_turn_active=False
        self._live_forward_terminal_heading=None
        self.live_forward_turn_parameters=dict(enter_angle_rad=math.pi/6,exit_angle_rad=math.pi/12,
            speed_cap_mps=.06,geometry_horizon_s=3.,geometry_reserve_m=.001,
            measured_response_min_rps=.05,responding_obstacle_horizon_s=1.,
            responding_coast_stop_preview_s=.6,responding_obstacle_reserve_m=.0001,
            return_error_start_m=.08,return_turn_radius_m=.20,
            return_clearance_start_m=.05,return_clearance_band_m=.10,
            return_large_angle_speed_ratio=.25,rejoin_separation_m=.02,contour_trigger_gap_m=.03,
            contour_capture_enter_rad=math.pi/12,contour_capture_exit_rad=math.pi/36)

    def project(self, position, previous):
        # Keep the chosen local arc while approaching the curve, including a
        # figure-eight crossing. Release uses real pose only.
        if self._live_entry_active:return self._live_entry_station
        return super().project(position,previous)

    def initialize_live(self, state):
        """Choose initial source progress from measured pose; do not move the curve."""
        state=np.asarray(state,dtype=float)
        if state.shape!=(6,) or not np.isfinite(state).all():raise ValueError('实船APF初始状态无效')
        # Instance-local live policy; a freshly constructed simulation keeps
        # PARAMETERS' original margin. Hull and obstacle geometry are unchanged.
        self.parameters['obstacle_margin_m']=live_obstacle_margin('apf',self.curve_kind)
        self.parameters['speed_cap_mps']=LIVE_REFERENCE_SPEED_CAP
        self._live_initialized=True
        self._live_avoidance_phase='source_tracking';self._live_avoidance_min_gap_m=math.inf
        self._live_obstacle_turn_sign=0
        self._live_goal_floor_station=None
        self._live_obstacle_contour_id=None
        self._live_contour_heading_capture=False
        points=self.source[:-1] if self.closed else self.source
        distance=np.linalg.norm(points-state[3:5],axis=1)
        candidates=np.flatnonzero(distance<=distance.min()+.01)
        tangent=self.spline(self.arc[candidates],1)
        heading=np.arctan2(tangent[:,1],tangent[:,0])
        error=np.abs(np.arctan2(np.sin(heading-state[5]),np.cos(heading-state[5])))
        index=int(candidates[np.argmin(error)])
        self.station=self.reference_station=self.goal_station=float(self.arc[index])
        self.reference_speed=0.
        self.command_position=state[3:5].copy();self.command_heading=float(state[5])
        self.command_speed=max(0.,float(state[0]))
        self._live_field_heading_history=None
        self.live_yaw_disturbance=0.
        self._live_yaw_feedback_details={}
        self._live_alignment_active=False
        self._live_obstacle_approach_details={}
        self._live_forward_turn_active=False;self._live_forward_terminal_heading=None
        self._live_entry_station=self.station
        self._live_entry_initial_station=self.station
        self._live_entry_active=bool(self._live_entry_enabled and
            np.linalg.norm(state[3:5]-self.point(self.station))>self.live_entry_parameters['release_distance_m'])

    def update_live_yaw_feedback(self, state, measurement_time_s, previous_prediction):
        """Bounded measured/nominal one-step yaw residual, never a PWM override."""
        state=np.asarray(state,dtype=float);cfg=self.live_yaw_feedback_parameters
        if state.shape!=(6,) or not np.isfinite(state).all() or not np.isfinite(measurement_time_s):
            raise ValueError('实船偏航反馈无效')
        details=dict(live_yaw_feedback_updated=False,live_yaw_residual_rps2=None)
        if previous_prediction is not None:
            elapsed=measurement_time_s-previous_prediction['measurement_time_s']
            period=previous_prediction['prediction_period_s']
            nominal=previous_prediction.get('nominal_yaw_rate_rps')
            # Cached/deferred measurements cannot identify a one-step residual.
            if nominal is not None and .001<=elapsed<=.30 and abs(elapsed-period)<=.03:
                if not np.isfinite([nominal,period]).all() or period<=0:
                    raise ValueError('实船偏航预测反馈无效')
                residual=float((state[2]-nominal)/period)
                bounded=float(np.clip(residual,-cfg['limit_rps2'],cfg['limit_rps2']))
                change=elapsed/(cfg['filter_time_s']+elapsed)*(bounded-self.live_yaw_disturbance)
                self.live_yaw_disturbance+=float(np.clip(change,-cfg['slew_rps3']*elapsed,cfg['slew_rps3']*elapsed))
                details.update(live_yaw_feedback_updated=True,live_yaw_residual_rps2=residual)
        details['live_yaw_disturbance_rps2']=self.live_yaw_disturbance
        self._live_yaw_feedback_details=details
        return self.live_yaw_disturbance

    def live_terminal_heading(self, state, measurement_time_s):
        """Damp real yaw relative to field-direction motion; never alter the field."""
        state=np.asarray(state,dtype=float)
        if state.shape!=(6,) or not np.isfinite(state).all() or not np.isfinite(measurement_time_s):
            raise ValueError('实船APF航向反馈无效')
        force=np.asarray(self.last['force'],dtype=float)
        if not np.isfinite(force).all():raise ValueError('实船APF势场非有限')
        if np.linalg.norm(force)<=1e-10:
            self._live_field_heading_history=None
            self._live_alignment_active=False
            return None
        heading=math.atan2(force[1],force[0]);rate=0.
        error=abs(math.atan2(math.sin(heading-state[5]),math.cos(heading-state[5])))
        if self.last.get('live_contour_heading_capture_active') or self.last.get('live_rejoin_heading_capture_active'):
            self._live_alignment_active=True
        elif self._live_forward_turn_active:
            self._live_alignment_active=False
        elif self._live_entry_enabled:
            threshold=self.live_alignment_parameters['exit_rad' if self._live_alignment_active else 'enter_rad']
            self._live_alignment_active=error>threshold
        previous=self._live_field_heading_history;cfg=self.live_heading_parameters
        if previous is not None:
            dt=measurement_time_s-previous[0]
            if 0.<dt<=.30:
                delta=math.atan2(math.sin(heading-previous[1]),math.cos(heading-previous[1]))
                raw=float(np.clip(delta/dt,-self.parameters['yaw_rate_cap_rps'],self.parameters['yaw_rate_cap_rps']))
                rate=previous[2]+dt/(cfg['field_rate_filter_s']+dt)*(raw-previous[2])
        self._live_field_heading_history=(float(measurement_time_s),heading,rate)
        correction=float(np.clip(cfg['brake_time_s']*(rate-state[2]),-cfg['max_correction_rad'],cfg['max_correction_rad']))
        target=math.atan2(math.sin(heading+correction),math.cos(heading+correction))
        if self.last.get('live_contour_heading_capture_active'):
            target=float(self.last['live_contour_capture_heading_rad']);correction=0.
        elif self._live_forward_turn_active:
            # Track the APF-derived, bounded forward arc rather than asking for
            # the full field heading at a frozen position in a single horizon.
            target=float(self._live_forward_terminal_heading);correction=0.
        self.last.update(live_field_heading_rad=heading,live_field_heading_rate_rps=rate,
            live_heading_alignment_active=self._live_alignment_active,
            live_turn_heading_correction_rad=correction,live_terminal_heading_target_rad=target,
            live_turn_brake_time_s=cfg['brake_time_s'])
        self.last['live_heading_target_source']=('contour_heading_capture' if self.last.get('live_contour_heading_capture_active')
            else 'forward_arc' if self._live_forward_turn_active else 'field_direction')
        return target

    def live_position_target(self, state, obstacles, desired_speed):
        """A safe pure-field lookahead for the real vessel's position objective."""
        self.last.update(live_position_target_m=None,live_position_lead_m=0.)
        if not np.isfinite(desired_speed):raise ValueError('实船APF前视速度无效')
        if not self._live_entry_enabled or desired_speed<=0:return None
        if self._live_forward_turn_active:return None  # Preserve the arc's distributed position targets.
        if self._live_alignment_active:return None
        state=np.asarray(state,dtype=float);force=np.asarray(self.last['force'],dtype=float)
        if state.shape!=(6,) or not np.isfinite(state).all() or not np.isfinite(force).all():
            raise ValueError('实船APF前视反馈无效')
        magnitude=float(np.linalg.norm(force))
        if magnitude<=1e-10:return None
        direction=force/magnitude
        error=math.atan2(math.sin(math.atan2(force[1],force[0])-state[5]),
                         math.cos(math.atan2(force[1],force[0])-state[5]))
        if error*state[2]>0 and abs(error)<self.live_heading_parameters['brake_time_s']*abs(state[2]):
            return None  # Do not add forward pressure during an approaching turn's braking phase.
        alignment=max(0.,float(np.dot(direction,[math.cos(state[5]),math.sin(state[5])])))
        turn_scale=max(0.,1-abs(state[2])/self.parameters['yaw_rate_cap_rps'])
        speed_scale=max(0.,1-float(np.linalg.norm(state[:2]))/desired_speed)
        remaining=float(np.linalg.norm(np.asarray(self.last['goal'])-state[3:5]))
        # Once startup alignment has released, pull toward the nearest safe
        # source point rather than weakening that capture by another heading
        # cosine. Ordinary tracking retains its existing position objective.
        alignment_scale=1. if self.curve_kind=='8字形' and self._live_entry_active else alignment**2
        lead=min(self.parameters['goal_lookahead_m'],remaining)*alignment_scale*turn_scale*speed_scale
        if lead<.005:return None
        target=state[3:5]+lead*direction;segment=np.vstack((state[3:5],target))
        if hull_wall_clearance(segment).min()<self.parameters['wall_clearance_m']-1e-8:return None
        for obstacle in obstacles:
            if segment_surface_distance(segment[:1],segment[1:],obstacle).min()<HULL_RADIUS+self.parameters['obstacle_margin_m']-1e-8:
                return None
        self.last.update(live_position_target_m=target.tolist(),live_position_lead_m=lead,
            live_position_alignment=alignment,live_position_turn_scale=turn_scale,live_position_speed_scale=speed_scale)
        return target

    def preview_live(self, state, obstacles, count, dt, desired_speed):
        """Re-anchor pose to measurement while retaining the one-step speed ramp."""
        state=np.asarray(state,dtype=float)
        if state.shape!=(6,) or not np.isfinite(state).all():raise ValueError('实船APF状态无效')
        entry_distance=None;entry_goal_anchor=None
        if self._live_entry_active:
            # Check only the chosen forward local arc, not another side of the
            # closed curve. Preview points cannot release the association.
            end=self._live_entry_station+self.parameters['projection_ahead_m']
            if not self.closed:end=min(end,self.length)
            stations=np.linspace(self._live_entry_station,end,91)
            wrapped=stations%self.length if self.closed else stations
            distances=np.linalg.norm(self.spline(wrapped)-state[3:5],axis=1)
            nearest=int(np.argmin(distances));entry_distance=float(distances[nearest])
            # Roll the same ordered local arc with measured projection. A fixed
            # startup window can be missed by a few mm, leaving its downstream
            # goal beyond the capture window and causing endless goal circling.
            # Only this measured pose advances the anchor, never preview poses.
            entry_goal_anchor=float(stations[nearest])
            self._live_entry_station=entry_goal_anchor
            if entry_distance<=self.live_entry_parameters['release_distance_m']:
                self._live_entry_active=False;self.station=float(stations[nearest])
        self.station=self.project(state[3:5],self.station)
        self.command_position=state[3:5].copy();self.command_heading=float(state[5])
        # initialize_live seeds speed from measurement once. Re-seeding every tick
        # pins a slow boat's reference to measured u + acceleration_cap * dt.
        if self.command_speed is None:self.command_speed=max(0.,float(state[0]))
        speed_seed=float(self.command_speed)
        previous_forward=self._live_forward_turn_active
        self._live_forward_turn_active=False;self._live_forward_terminal_heading=None
        original=self.parameters
        self.parameters=dict(original,heading_slew_cap_rps=min(original['heading_slew_cap_rps'],original['yaw_rate_cap_rps']))
        if self._live_entry_enabled:
            # Preserve ordinary downstream tracking's original lookahead.
            # The live eight's startup target is selected separately at its
            # nearest safe source point, rather than chasing that lookahead.
            self.parameters.update(local_return_min_ahead_m=original['goal_lookahead_m'],
                live_goal_anchor_m=entry_goal_anchor if self._live_entry_active else self.station)
        if self.curve_kind=='8字形':
            local_rejoin=bool(not self._live_entry_active and self._live_avoidance_phase=='source_rejoin')
            self.parameters.update(live_visible_source_goals=True,
                live_capture_goal_station_m=entry_goal_anchor if self._live_entry_active else None,
                live_goal_floor_station_m=self._live_goal_floor_station if not self._live_entry_active and not local_rejoin else None,
                live_local_rejoin_goals=local_rejoin,
                approach_turn_time_s=self.live_eight_parameters['approach_turn_time_s'],
                repulsion=self.live_eight_parameters['repulsion'],
                influence_m=self.live_eight_parameters['influence_m'])
        try:
            rows=self.preview(state,obstacles,count,dt,desired_speed)
            if self.curve_kind=='8字形':
                self._update_live_avoidance_phase(state,obstacles)
                if self._live_avoidance_phase=='source_rejoin' and not local_rejoin:
                    # Rebuild this transition's reference with the local goal
                    # immediately. Restore the pre-preview command seed so this
                    # is still one interval, with no extra source-clock step.
                    self.parameters.update(live_local_rejoin_goals=True,live_goal_floor_station_m=None)
                    self.command_position=state[3:5].copy();self.command_heading=float(state[5])
                    self.command_speed=speed_seed
                    rows=self.preview(state,obstacles,count,dt,desired_speed)
                    self._update_live_avoidance_phase(state,obstacles)
                forward=self._make_live_forward_turn(state,obstacles,count,dt,desired_speed,speed_seed,previous_forward)
                if forward is not None:
                    rows=forward;self._live_forward_turn_active=not bool(self.last.get('live_contour_heading_capture_active'))
                    self._live_forward_terminal_heading=math.atan2(math.sin(rows[-1,5]),math.cos(rows[-1,5]))
                    self.command_position=rows[1,3:5].copy();self.command_heading=float(rows[1,5])
                    self.command_speed=float(rows[0,0])
                elif self.last.get('live_rejoin_heading_capture_active'):
                    # The existing MPC alignment objective requests zero surge.
                    # Decay its remembered command seed at the original rate,
                    # so releasing alignment cannot restore a stale cruise seed.
                    self.command_speed=max(0.,speed_seed-self.parameters['acceleration_cap_mps2']*dt)
                if self._live_entry_active or self._live_avoidance_phase in ('source_tracking','source_rejoin'):
                    self._live_goal_floor_station=None
                elif self.last.get('goal_status')=='live_visible_source':
                    goal=float(self.last['goal_station_m'])
                    self._live_goal_floor_station=max(goal,self._live_goal_floor_station if self._live_goal_floor_station is not None else goal)
                self.last['live_goal_floor_station_m']=self._live_goal_floor_station
        finally:self.parameters=original
        self.last['live_forward_turn_active']=self._live_forward_turn_active
        self.last.update(reference_anchor='measured_live_pose',measured_pose=state[3:6].tolist(),
            live_entry_active=bool(self._live_entry_active),live_entry_anchor_station_m=self._live_entry_station,
            live_entry_initial_station_m=self._live_entry_initial_station,
            live_entry_goal_anchor_station_m=entry_goal_anchor,
            live_goal_lookahead_m=original['goal_lookahead_m'] if self._live_entry_enabled else None,
            live_entry_distance_m=entry_distance,
            live_speed_seed_mps=speed_seed,live_measured_speed_mps=float(state[0]),
            live_speed_ramp='continuous_one_step',
            live_heading_slew_cap_rps=min(original['heading_slew_cap_rps'],original['yaw_rate_cap_rps']))
        if self.curve_kind=='8字形':self.last['live_eight_parameters']=dict(self.live_eight_parameters)
        self.last.update(getattr(self,'_live_yaw_feedback_details',{}))
        self.last.update(self._live_obstacle_approach_details)
        return rows

    def _update_live_avoidance_phase(self, state, obstacles):
        """Release the special forward arc back to original field tracking.

        Measured separation plus a visible original-curve goal and clear local
        onward curve identify rejoin. No station, goal, force or curve changes.
        """
        active=bool(self.last.get('active_obstacles'))
        gap=min((float(o.distance_to_point(state[3:5])-HULL_RADIUS) for o in obstacles),default=math.inf)
        visible=self.last.get('goal_status')=='live_visible_source'
        contour_passed=None
        force=np.asarray(self.last['force'])
        field_error=(abs(math.atan2(math.sin(math.atan2(force[1],force[0])-state[5]),
                                   math.cos(math.atan2(force[1],force[0])-state[5])))
                     if np.linalg.norm(force)>1e-10 else math.inf)
        captured=bool(self.last.get('source_error_m',0.)<=self.live_entry_parameters['release_distance_m']
            and field_error<=self.live_forward_turn_parameters['exit_angle_rad'])
        recovering=bool(self._live_avoidance_phase in ('obstacle_avoidance','source_rejoin') and not captured)
        entry_capture=bool(self._live_entry_active and visible and
            gap>=self.parameters['obstacle_margin_m']+self.live_forward_turn_parameters['return_clearance_start_m'])
        if entry_capture:
            self._live_avoidance_phase='source_tracking';self._live_avoidance_min_gap_m=math.inf
        elif not active:
            # Leaving the radial field does not mean the measured hull has
            # regained the source curve. Retain only an encounter's recovery;
            # ordinary clear-water tracking never enters this branch itself.
            self._live_avoidance_phase='source_rejoin' if recovering else 'source_tracking'
            if not recovering:self._live_avoidance_min_gap_m=math.inf
        else:
            imminent=gap<self.parameters['obstacle_margin_m']+self.live_forward_turn_parameters['return_clearance_start_m']
            if self._live_avoidance_phase!='source_rejoin' or imminent or not visible:
                if self._live_avoidance_phase!='obstacle_avoidance':self._live_avoidance_min_gap_m=gap
                self._live_avoidance_phase='obstacle_avoidance'
                self._live_avoidance_min_gap_m=min(self._live_avoidance_min_gap_m,gap)
                separating=gap>=self._live_avoidance_min_gap_m+self.live_forward_turn_parameters['rejoin_separation_m']
                if separating and not imminent:
                    # A remote avoidance target can remain hidden even after
                    # a nearby forward source segment is already reachable.
                    # Test that local return directly, without moving progress.
                    original=self.parameters
                    self.parameters=dict(original,live_local_rejoin_goals=True,
                        live_goal_floor_station_m=None,live_capture_goal_station_m=None)
                    try:local_goal,local_station,local_meta=self._select_live_visible_goal(state[3:5],self.station,obstacles)
                    finally:self.parameters=original
                    local_visible=local_meta['goal_status']=='live_visible_source'
                    self.last['live_local_rejoin_available']=local_visible
                    contour_obstacle=next((o for o in obstacles if o.obs_id==self._live_obstacle_contour_id),None)
                    if contour_obstacle is not None and local_visible:
                        center=np.asarray(contour_obstacle.position)
                        contour_passed=bool(np.dot(state[3:5]-center,local_goal-center)>=0.)
                    start=local_station
                    stations=np.linspace(start,start+self.parameters['goal_lookahead_m'],13)
                    points=self.spline(stations%self.length if self.closed else np.minimum(stations,self.length))
                    clear=local_visible and bool(hull_wall_clearance(points).min()>=self.parameters['wall_clearance_m'])
                    for obstacle in obstacles:
                        clear&=bool(segment_surface_distance(points[:-1],points[1:],obstacle).min()>=HULL_RADIUS+self.parameters['obstacle_margin_m'])
                    if clear and contour_passed is not False:self._live_avoidance_phase='source_rejoin'
        if self._live_avoidance_phase!='obstacle_avoidance':
            self._live_obstacle_turn_sign=0;self._live_obstacle_contour_id=None
            self._live_contour_heading_capture=False
        self.last.update(live_avoidance_phase=self._live_avoidance_phase,
            live_obstacle_response_active=self._live_avoidance_phase=='obstacle_avoidance',
            live_rejoin_capture_ready=captured,live_rejoin_field_error_rad=field_error if np.isfinite(field_error) else None,
            live_contour_passed_obstacle=contour_passed,
            live_avoidance_min_obstacle_gap_m=self._live_avoidance_min_gap_m if np.isfinite(self._live_avoidance_min_gap_m) else None)

    def _make_live_forward_turn(self, state, obstacles, count, dt, desired_speed, speed_seed, previous_active, allow_ordered=True, contour=False):
        """Geometry-checked forward reference from the same APF force.

        Normally the turn rate comes from the field. During an encounter the
        ordered source bend can prevent radial-force reversal. Tight gaps use
        the selected circle side's tangent as an execution bearing, checked
        with the same swept geometry. The radial force formula is unchanged;
        this reference adapter requires separate disclosure and water testing.
        """
        cfg=self.live_forward_turn_parameters;force=np.asarray(self.last['force'])
        rejoining=self._live_avoidance_phase=='source_rejoin'
        if self._live_avoidance_phase not in ('obstacle_avoidance','source_rejoin'):return None
        if desired_speed<=0 or np.linalg.norm(force)<=1e-10:return None
        if rejoining:
            gap=min((float(o.distance_to_point(state[3:5])-HULL_RADIUS) for o in obstacles),default=math.inf)
            angle=abs(math.atan2(math.sin(math.atan2(force[1],force[0])-state[5]),
                                 math.cos(math.atan2(force[1],force[0])-state[5])))
            threshold=self.live_alignment_parameters['exit_rad'] if self._live_alignment_active else cfg['enter_angle_rad']
            capture_gap=self.parameters['obstacle_margin_m']+cfg['return_clearance_start_m']+cfg['return_clearance_band_m']
            if gap>=capture_gap and angle>threshold:
                # In clear post-obstacle water, restore the existing balanced
                # heading-capture controller instead of carrying forward drift
                # around a large arc while still facing away from the curve.
                self.last['live_rejoin_heading_capture_active']=True
                return None
        maneuver_limit=self.live_eight_parameters['measured_maneuver_speed_mps']
        if rejoining:
            # Recovery may already carry cruise inertia. Permit a checked
            # decelerating reference up to the existing requested speed; the
            # independent high-speed coast and actuator motion guards remain.
            maneuver_limit=max(maneuver_limit,min(desired_speed,self.parameters['speed_cap_mps']))
        if state[0]<-.01 or np.linalg.norm(state[:2])>maneuver_limit:
            return None
        error=math.atan2(math.sin(math.atan2(force[1],force[0])-state[5]),
                         math.cos(math.atan2(force[1],force[0])-state[5]))
        field_error=error;ordered_turn=False;turn_sign=self._live_obstacle_turn_sign;bend_sign=0
        if allow_ordered and not rejoining and self.last.get('active_obstacles'):
            # Radial repulsion can point backwards around a blocked source
            # goal. Preserve the ordered source curve's turn side instead of
            # commanding the opposite bend and driving farther out of the pool.
            tangent=self.spline(self.station%self.length if self.closed else self.station,1)
            second=self.spline(self.station%self.length if self.closed else self.station,2)
            bend=tangent[0]*second[1]-tangent[1]*second[0]
            bend_sign=int(np.sign(bend)) if abs(bend)>1e-8 else 0
            route_error=math.atan2(math.sin(math.atan2(tangent[1],tangent[0])-state[5]),
                                   math.cos(math.atan2(tangent[1],tangent[0])-state[5]))
            if (not turn_sign and bend_sign*field_error<0
                    and abs(field_error)>=cfg['exit_angle_rad']
                    and abs(route_error)<=self.live_alignment_parameters['enter_rad']):
                turn_sign=bend_sign
            if turn_sign and field_error*turn_sign<0:
                ordered_turn=True
                error=turn_sign*max(cfg['exit_angle_rad'],abs(route_error))
        contour_trial=contour
        contour=bool(not rejoining and turn_sign and (contour or self._live_obstacle_contour_id is not None))
        contour_obstacle=None
        if contour:
            circles=[o for o in obstacles if hasattr(o,'radius') and o.obs_id in self.last.get('active_obstacles',[])]
            if circles:
                contour_obstacle=min(circles,key=lambda o:o.distance_to_point(state[3:5]))
                radial=state[3:5]-np.asarray(contour_obstacle.position)
                bearing=math.atan2(radial[1],radial[0])+turn_sign*math.pi/2.
                # Circulation side is fixed; steering correction is not. A hull
                # still pointing inward may need opposite yaw to face the same
                # chosen side's tangent before continuing around the bottle.
                error=math.atan2(math.sin(bearing-state[5]),math.cos(bearing-state[5]))
                speed=float(np.linalg.norm(state[:2]));cs,sn=math.cos(state[5]),math.sin(state[5])
                velocity=np.array([cs*state[0]-sn*state[1],sn*state[0]+cs*state[1]])
                approaching=bool(np.dot(radial,velocity)<0.)
                responding=bool(state[2]*error>0 and abs(state[2])>=cfg['measured_response_min_rps'])
                gap=float(contour_obstacle.distance_to_point(state[3:5])-HULL_RADIUS)
                prepare=gap<=self.parameters['obstacle_margin_m']+speed*self.live_eight_parameters['approach_turn_time_s']
                capture=(abs(error)>cfg['contour_capture_exit_rad'] if self._live_contour_heading_capture
                    else approaching and prepare and not responding and abs(error)>cfg['contour_capture_enter_rad'])
                if capture:
                    # A requested turn is not measured turning response. Use the
                    # existing balanced alignment controller before more surge.
                    # Actual coast and applied-input guards remain external and
                    # run before preview and again before sending propulsion.
                    self._live_contour_heading_capture=True
                    self._live_obstacle_contour_id=contour_obstacle.obs_id
                    self._live_obstacle_turn_sign=int(turn_sign)
                    yaw=float(np.clip(error/(count*dt),-self.parameters['yaw_rate_cap_rps'],self.parameters['yaw_rate_cap_rps']))
                    rows=np.tile(state,(count+1,1));rows[:,0:2]=0.;rows[:,2]=yaw
                    rows[:,5]=state[5]+np.arange(count+1)*dt*yaw
                    self.last.update(live_contour_reference_active=True,live_contour_heading_capture_active=True,
                        live_contour_capture_heading_rad=math.atan2(math.sin(bearing),math.cos(bearing)),
                        live_contour_capture_error_rad=error,live_contour_capture_gap_m=gap,
                        live_contour_capture_speed_mps=speed,live_contour_capture_response_missing=not responding,
                        live_contour_obstacle_id=contour_obstacle.obs_id,live_obstacle_turn_sign=int(turn_sign))
                    return rows
                self._live_contour_heading_capture=False
            else:contour=False
        threshold=cfg['exit_angle_rad'] if previous_active or rejoining or ordered_turn else cfg['enter_angle_rad']
        if abs(error)<threshold and not contour:return None
        yaw=float(np.clip(error/(count*dt),-self.parameters['yaw_rate_cap_rps'],self.parameters['yaw_rate_cap_rps']))
        # Retain the APF force-magnitude speed taper; add no escape-speed floor.
        taper=min(float(np.linalg.norm(force))/(self.parameters['force_response_scale']*
                  self.parameters['attraction']*self.parameters['goal_lookahead_m']),1.)
        maximum=min(desired_speed,cfg['speed_cap_mps'],self.parameters['speed_cap_mps'])*taper
        if maximum<=1e-8:return None
        # A kinematic .35 rad/s arc can be much tighter than the measured ship
        # turn. Once away from the bottle, reduce outward travel while facing
        # across/back from the field direction. Keep the same APF force,
        # goal and yaw sign; this only caps translation, with no escape floor.
        source_error=float(self.last.get('source_error_m',0.))
        error_weight=float(np.clip((source_error-cfg['return_error_start_m'])/
            max(.01,self.parameters['goal_lookahead_m']-cfg['return_error_start_m']),0.,1.))
        measured_gap=min((float(o.distance_to_point(state[3:5])-HULL_RADIUS) for o in obstacles),default=math.inf)
        clear_weight=float(np.clip((measured_gap-self.parameters['obstacle_margin_m']-
            cfg['return_clearance_start_m'])/cfg['return_clearance_band_m'],0.,1.))
        # A post-encounter hull still facing across the return direction must
        # not resume cruising just because obstacle repulsion has disappeared.
        # Use the existing measured-yaw translation cap throughout this turn.
        return_weight=1. if rejoining else error_weight*clear_weight
        angular_scale=cfg['return_large_angle_speed_ratio']+(1-cfg['return_large_angle_speed_ratio'])*max(0.,math.cos(error))**2
        observed_rate=min(self.parameters['yaw_rate_cap_rps'],max(cfg['measured_response_min_rps'],float(np.sign(yaw)*state[2])))
        radius_cap=cfg['return_turn_radius_m']*observed_rate
        original_maximum=maximum
        maximum=(1-return_weight)*maximum+return_weight*min(maximum*angular_scale,radius_cap)
        self.last.update(live_local_return_active=False,
            live_rejoin_turn_candidate_active=bool(rejoining),live_rejoin_turn_active=False,
            live_local_return_candidate_active=bool(return_weight>1e-10),
            live_local_return_weight=return_weight,live_local_return_source_error_m=source_error,
            live_local_return_obstacle_gap_m=measured_gap if obstacles else None,
            live_local_return_unlimited_speed_mps=original_maximum,
            live_local_return_radius_speed_cap_mps=radius_cap,
            live_local_return_speed_cap_mps=maximum)
        probe_count=max(count,int(math.ceil(cfg['geometry_horizon_s']/dt)))
        responding=bool(cfg['measured_response_min_rps']<=abs(state[2])<=self.parameters['yaw_rate_cap_rps']
            and state[2]*yaw>0)
        # Only an observed turn in the requested direction gets the rolling
        # obstacle horizon. Always validate the whole returned NMPC preview;
        # pool-wall arc geometry continues to use the original 3-second probe.
        obstacle_count=(max(count,int(math.ceil(cfg['responding_obstacle_horizon_s']/dt)))
            if responding else probe_count)
        actual_speed=float(np.linalg.norm(state[:2]));course=float(state[5]+math.atan2(state[1],max(state[0],1e-8)))
        def step(point,heading,speed):
            angle=heading+yaw*dt
            delta=(speed/yaw*np.array([math.sin(angle)-math.sin(heading),math.cos(heading)-math.cos(angle)])
                   if abs(yaw)>1e-10 else dt*speed*np.array([math.cos(heading),math.sin(heading)]))
            return point+delta,angle
        for scale in (1.,.5,.25,.125):
            target=maximum*scale;speed=float(speed_seed);point=state[3:5].copy();heading=float(state[5])
            coast_point=point.copy();coast_heading=course;rows=[];coast=[]
            for i in range(probe_count+1):
                speed=float(np.clip(target,max(0.,speed-self.parameters['acceleration_cap_mps2']*dt),
                                    speed+self.parameters['acceleration_cap_mps2']*dt))
                rows.append([speed,0.,yaw,*point,heading]);coast.append(coast_point.copy())
                point,heading=step(point,heading,speed)
                coast_point,coast_heading=step(coast_point,coast_heading,max(speed,actual_speed))
            rows=np.asarray(rows);paths=(rows[:,3:5],np.asarray(coast))
            # Exact constant-rate subarcs between samples deviate from their
            # chords by at most this sagitta bound, plus a numerical reserve.
            reserve=cfg['geometry_reserve_m']+max(actual_speed,float(rows[:,0].max()))*abs(yaw)*dt**2/8.
            obstacle_reserve=(cfg['responding_obstacle_reserve_m']+reserve-cfg['geometry_reserve_m']
                if responding else reserve)
            wall=min(float(hull_wall_clearance(p).min()) for p in paths)
            gap=min((float(segment_surface_distance(p[:obstacle_count],p[1:obstacle_count+1],o).min()-HULL_RADIUS)
                     for p in paths for o in obstacles),default=math.inf)
            if wall<self.parameters['wall_clearance_m']+reserve or gap<self.parameters['obstacle_margin_m']+obstacle_reserve:
                continue
            if (not contour and not rejoining and turn_sign
                    and gap<self.parameters['obstacle_margin_m']+cfg['contour_trigger_gap_m']):
                saved=dict(self.last)
                alternative=self._make_live_forward_turn(state,obstacles,count,dt,desired_speed,
                    speed_seed,previous_active,allow_ordered=allow_ordered,contour=True)
                if alternative is not None:return alternative
                self.last=saved
            if (not rejoining and not turn_sign and bend_sign*yaw>0
                    and measured_gap<=self.parameters['goal_lookahead_m']
                    and abs(route_error)<=self.live_alignment_parameters['enter_rad']):
                # Commit a feasible bend already turning with source curvature
                # before a later radial-force reversal can undo that turn.
                turn_sign=bend_sign
            self.last.update(live_forward_turn_yaw_rps=yaw,live_forward_turn_target_speed_mps=target,
                live_forward_turn_probe_wall_gap_m=wall,live_forward_turn_probe_obstacle_gap_m=gap if obstacles else None,
                live_forward_turn_probe_reserve_m=reserve,live_forward_turn_parameters=dict(cfg))
            self.last.update(live_forward_turn_measured_response=responding,
                live_rejoin_turn_active=bool(rejoining),
                live_ordered_turn_override=bool(ordered_turn and not contour),live_field_turn_error_rad=field_error,
                live_contour_reference_active=bool(contour),
                live_contour_obstacle_id=contour_obstacle.obs_id if contour else None,
                live_obstacle_turn_sign=int(turn_sign),
                live_local_return_active=bool(return_weight>1e-10),
                live_forward_turn_obstacle_reserve_m=obstacle_reserve,
                live_forward_turn_obstacle_horizon_s=float(obstacle_count*dt),
                live_forward_turn_wall_horizon_s=float(probe_count*dt))
            if not rejoining:self._live_obstacle_turn_sign=int(turn_sign)
            if contour:self._live_obstacle_contour_id=contour_obstacle.obs_id
            return rows[:count+1]
        if contour_trial:return None
        if contour:raise ValueError('实船APF同侧绕行参考净空不足，已停桨')
        if ordered_turn:
            if not self._live_obstacle_turn_sign:
                # Do not commit a source-side bend through the bottle. Before
                # the first feasible commitment, retain the original checked
                # APF approach so it can reach the outside of the obstacle.
                self.last['live_ordered_turn_unavailable']=True
                return self._make_live_forward_turn(state,obstacles,count,dt,desired_speed,
                    speed_seed,previous_active,allow_ordered=False)
            alternative=self._make_live_forward_turn(state,obstacles,count,dt,desired_speed,
                speed_seed,previous_active,contour=True)
            if alternative is not None:return alternative
            raise ValueError('实船APF同侧绕行参考净空不足，已停桨')
        return None

    def _checked_live_turn_continuation(self, state, obstacles, desired_speed):
        """Test this measured pose with the same APF, without committing progress.

        This does not synthesize hardware inputs or substitute a planner. A
        command alone is insufficient: measured yaw must already respond.
        """
        cfg=self.live_forward_turn_parameters
        if (not self._live_initialized
                or not cfg['measured_response_min_rps']<=abs(state[2])<=self.parameters['yaw_rate_cap_rps']
                or np.linalg.norm(state[:2])>self.live_eight_parameters['measured_maneuver_speed_mps']
                or desired_speed<=0):return None
        begin=time.perf_counter()
        trial=copy.deepcopy(self);trial._live_obstacle_approach_details={}
        try:rows=trial.preview_live(state,obstacles,10,.1,desired_speed)
        except ValueError as error:return dict(accepted=False,reason=str(error))
        if not trial._live_forward_turn_active or not trial.last.get('live_forward_turn_measured_response'):
            return None
        return dict(accepted=True,measured_state=state.tolist(),
            measured_yaw_rate_rps=float(state[2]),requested_yaw_rate_rps=float(rows[1,2]),
            obstacle_horizon_s=trial.last['live_forward_turn_obstacle_horizon_s'],
            wall_horizon_s=trial.last['live_forward_turn_wall_horizon_s'],
            probe_obstacle_gap_m=trial.last['live_forward_turn_probe_obstacle_gap_m'],
            probe_wall_gap_m=trial.last['live_forward_turn_probe_wall_gap_m'],
            probe_reserve_m=trial.last['live_forward_turn_obstacle_reserve_m'],
            wall_reserve_m=trial.last['live_forward_turn_probe_reserve_m'],
            reference_speed_mps=float(rows[1,0]),reference_endpoint_m=rows[-1,3:5].tolist(),
            preview_steps=10,preview_dt_s=.1,source_progress_committed=False,
            preview_force_evaluations=trial.force_evaluations-self.force_evaluations,
            preview_compute_seconds=time.perf_counter()-begin)

    def check_live_obstacle_approach(self, state, obstacles, desired_speed=.1):
        """Extra stop guard for the real eight, not a braking-distance proof.

        A measured-velocity ray is not the planned turn. At low speed its long
        horizon warns, while imminent motion still stops. A newly checked APF
        arc with an already responding measured turn can use the shorter
        rolling interval; faster/unresponsive motion retains its old guard.
        Pool-wall protection always uses the long ray.
        The measured state is never replaced by this extrapolation.
        """
        self._live_obstacle_approach_details={}
        if self.curve_kind!='8字形':return
        state=np.asarray(state,dtype=float)
        if state.shape!=(6,) or not np.isfinite(state).all():raise ValueError('实船惯性前视状态无效')
        if not np.isfinite(desired_speed) or desired_speed<0:raise ValueError('实船惯性前视目标速度无效')
        cs,sn=math.cos(state[5]),math.sin(state[5])
        velocity=np.array([cs*state[0]-sn*state[1],sn*state[0]+cs*state[1]])
        horizon=self.live_eight_parameters['measured_coast_preview_s']
        position=state[3:5];end=position+horizon*velocity
        speed=float(np.linalg.norm(velocity))
        low_speed=speed<=self.live_eight_parameters['measured_maneuver_speed_mps']
        stop_horizon=min(horizon,self.live_eight_parameters['measured_low_speed_stop_preview_s']) if low_speed else horizon
        stop_end=position+stop_horizon*velocity
        original_stop_end=stop_end.copy()
        details=dict(live_measured_coast_preview_s=horizon,
            live_coast_measured_state=state.tolist(),
            live_coast_stop_preview_s=stop_horizon,live_coast_low_speed_maneuver=bool(low_speed),
            live_coast_warning=False,live_obstacle_margin_m=float(self.parameters['obstacle_margin_m']),
            live_measured_world_velocity_mps=velocity.tolist(),live_coast_obstacles=[],
            live_measured_coast_wall_gap_m=float(hull_wall_clearance(np.vstack((position,end))).min()))
        self._live_obstacle_approach_details=details
        if details['live_measured_coast_wall_gap_m']<self.parameters['wall_clearance_m']-1e-8:
            self.last.update(details)
            raise ValueError('实船八字形惯性前视将进入池壁安全区，已提前停桨')
        margin=self.parameters['obstacle_margin_m']
        needs_turn_check=bool(low_speed and any(
            segment_surface_distance(position[None],stop_end[None],o).min()-HULL_RADIUS<margin-1e-8
            for o in obstacles))
        continuation=self._checked_live_turn_continuation(state,obstacles,desired_speed) if needs_turn_check else None
        details['live_checked_turn_continuation']=continuation
        measured_turn=None
        if continuation is not None and continuation['accepted']:
            stop_horizon=min(stop_horizon,self.live_forward_turn_parameters['responding_coast_stop_preview_s'])
            stop_end=position+stop_horizon*velocity
            details['live_coast_stop_preview_s']=stop_horizon
            # Also retain the measured body-frame sideslip and yaw over the
            # rolling interval. The straight chord alone must not approve a
            # turn that sweeps the hull inward between control samples.
            times=np.linspace(0.,stop_horizon,max(2,int(math.ceil(stop_horizon/.02)))+1)
            angles=state[5]+state[2]*times
            measured_turn=position+np.c_[
                state[0]/state[2]*(np.sin(angles)-sn)+state[1]/state[2]*(np.cos(angles)-cs),
                state[0]/state[2]*(cs-np.cos(angles))+state[1]/state[2]*(np.sin(angles)-sn)]
            measured_reserve=speed*abs(state[2])*(times[1]-times[0])**2/8.
            details['live_measured_turn_wall_gap_m']=float(hull_wall_clearance(measured_turn).min())
            if details['live_measured_turn_wall_gap_m']<self.parameters['wall_clearance_m']+measured_reserve:
                self.last.update(details)
                raise ValueError('实船八字形惯性前视将进入池壁安全区，已提前停桨')
        for obstacle in obstacles:
            current=float(surface_distance(position[None],obstacle)[0]-HULL_RADIUS)
            predicted=float(segment_surface_distance(position[None],end[None],obstacle)[0]-HULL_RADIUS)
            immediate=float(segment_surface_distance(position[None],stop_end[None],obstacle)[0]-HULL_RADIUS)
            original_immediate=float(segment_surface_distance(position[None],original_stop_end[None],obstacle)[0]-HULL_RADIUS)
            warning=bool(predicted<self.parameters['obstacle_margin_m']-1e-8)
            details['live_coast_warning']|=warning
            item=dict(id=obstacle.obs_id,current_gap_m=current,coast_gap_m=predicted,
                stop_coast_gap_m=immediate,coast_warning=warning,original_stop_coast_gap_m=original_immediate)
            if measured_turn is not None:
                turn_gap=float(segment_surface_distance(measured_turn[:-1],measured_turn[1:],obstacle).min()-HULL_RADIUS)
                item.update(measured_turn_gap_m=turn_gap,measured_turn_arc_reserve_m=measured_reserve)
                immediate=min(immediate,turn_gap-measured_reserve)
            details['live_coast_obstacles'].append(item)
            if immediate<self.parameters['obstacle_margin_m']-1e-8:
                self.last.update(details)
                raise ValueError('实船八字形惯性前视将进入障碍安全区，已提前停桨')

    def _select_live_visible_goal(self, position, station, obstacles):
        """Use a clear local source goal, rather than a distant released one.

        This only selects original-curve attraction targets. No tangent force,
        bypass curve, other planner or synthetic vessel position is introduced.
        """
        cfg=self.parameters;live=self.live_eight_parameters
        local_rejoin=bool(cfg.get('live_local_rejoin_goals'))
        end=station+(cfg['projection_ahead_m'] if local_rejoin else cfg['goal_search_ahead_m'])
        if local_rejoin:end=min(end,(math.floor(station/(self.length/2.))+1)*self.length/2.)
        if not self.closed:end=min(end,self.length)
        capture=cfg.get('live_capture_goal_station_m')
        floor=cfg.get('live_goal_floor_station_m')
        start=min(station if capture is not None else station+live['goal_min_ahead_m'],end)
        values=np.linspace(start,end,max(1,int(math.ceil((end-start)/cfg['goal_sample_step_m']))+1))
        primary_count=len(values)
        # Only if the normal window has no visible point, inspect a bounded
        # downstream part of this lobe. Preserve the original primary grid and
        # never extend past the next figure-eight crossing to another lobe.
        branch_end=(math.floor(station/(self.length/2.))+1)*self.length/2.
        extended_end=min(station+live['return_goal_search_ahead_m'],branch_end)
        if local_rejoin:extended_end=end
        if not self.closed:extended_end=min(extended_end,self.length)
        if extended_end>end:
            extra=np.arange(end+cfg['goal_sample_step_m'],extended_end+1e-10,cfg['goal_sample_step_m'])
            values=np.r_[values,extra]
        # Include the exact committed source goal so the sampling grid cannot
        # ratchet the floor forward while the measured hull is stationary.
        if floor is not None and start<=floor<=values[-1]:
            values=np.sort(np.unique(np.r_[values,float(floor)]))
            primary_count=int(np.count_nonzero(values<=end+1e-10))
        points=self.spline(values%self.length if self.closed else values)
        valid=hull_wall_clearance(points)>=cfg['wall_clearance_m']
        gaps=np.full(len(points),np.inf);visible_gaps=gaps.copy()
        starts=np.broadcast_to(position,points.shape)
        for obstacle in obstacles:
            gap=surface_distance(points,obstacle)-HULL_RADIUS
            visible=segment_surface_distance(starts,points,obstacle)-HULL_RADIUS
            gaps=np.minimum(gaps,gap);visible_gaps=np.minimum(visible_gaps,visible)
            valid&=(gap>=cfg['obstacle_margin_m']+live['goal_endpoint_reserve_m'])
            valid&=(visible>=cfg['obstacle_margin_m']-1e-8)
        if floor is not None:valid&=values>=floor-1e-8
        candidates=np.flatnonzero(valid[:primary_count])
        if not len(candidates):candidates=np.flatnonzero(valid)
        if not len(candidates):
            # No occupied/across-obstacle goal fallback: temporarily remove
            # attraction and retain the same radial/wall forces at real pose.
            return np.asarray(position).copy(),float(station),dict(
                goal_status='no_visible_source_goal',goal_station_m=float(station),
                goal_forward_m=0.,goal_obstacle_gap_m=None,goal_visible_gap_m=None,
                goal_search_extended=False)
        target=float(capture) if capture is not None else station+cfg['goal_lookahead_m']
        if floor is not None:target=max(target,float(floor))
        index=int(candidates[np.argmin(abs(values[candidates]-target))])
        return points[index],float(values[index]),dict(goal_status='live_visible_source',
            goal_station_m=float(values[index]),goal_forward_m=float(values[index]-station),
            goal_obstacle_gap_m=float(gaps[index]) if obstacles else None,
            goal_visible_gap_m=float(visible_gaps[index]) if obstacles else None,
            goal_search_extended=bool(index>=primary_count),goal_branch_end_m=branch_end)

    def configure_curve(self, kind):
        """Reference adaptation, not a force or planner switch.

        Eight uses measured ordered progress for its attraction target; the
        display clock remains independent. Circle/ellipse use finer pure-
        field integration and an approach envelope; circle attraction is tuned
        separately because its original top has only 18 mm hull-wall clearance.
        """
        # Reuse the measured-pose entry and alignment contract for the real
        # figure-eight; its short ordered projection still preserves the lobe.
        self.curve_kind=kind
        self._live_entry_enabled=kind in ('椭圆','8字形')
        if kind=='圆形':
            self.parameters.update(attraction=3.6,approach_turn_time_s=.75,force_response_scale=.3,heading_slew_cap_rps=1.2,
                                   advance_goal_with_reference=True,field_micro_steps=10,clear_goal_progress_ratio=.5)
        elif kind=='椭圆':
            self.parameters.update(approach_turn_time_s=1.,force_response_scale=.05,advance_goal_with_reference=True,
                                   field_micro_steps=10,clear_goal_progress_ratio=.5,
                                   progress_catchup_gain_rps=1.2,progress_catchup_deadband_m=.04,
                                   progress_catchup_speed_cap_mps=.28,
                                   projection_search_ahead_m=self.length/2,goal_search_ahead_m=1.2,goal_uses_measured_projection=True,
                                   local_goal_return=True,local_return_min_ahead_m=.10,
                                   local_return_ontrack_m=.02,local_return_error_band_m=.08,heading_slew_cap_rps=1.2)
        elif kind=='8字形':
            # A detouring boat can lead the governed red clock. Anchoring its
            # attraction to that lagging clock can put the free goal almost at
            # the boat and keep it waiting. Use the measured ordered branch,
            # retaining the original bounded .45 m projection search.
            self.parameters.update(goal_uses_measured_projection=True,
                                   advance_goal_with_reference=True,clear_goal_progress_ratio=.5)

    def field(self, position, goal, obstacles):
        p=np.asarray(position,dtype=float);cfg=self.parameters
        attraction=cfg['attraction']*(np.asarray(goal)-p)
        radial=np.zeros(2);active=[]
        for o in obstacles:
            distance,normal=boundary_vectors(p[None],o)
            gap=float(distance[0]-HULL_RADIUS-cfg['obstacle_margin_m'])
            if gap<cfg['influence_m']:
                d=max(gap,cfg['distance_floor_m'])
                radial+=cfg['repulsion']*(1/d-1/cfg['influence_m'])/d**2*normal[0]
                active.append(o.obs_id)
        xmin,xmax,ymin,ymax=POOL_BOUNDS
        gaps=np.array([p[0]-xmin,xmax-p[0],p[1]-ymin,ymax-p[1]])-HULL_RADIUS-cfg['wall_clearance_m']
        d=np.maximum(gaps,cfg['distance_floor_m'])
        magnitudes=cfg['wall_repulsion']*np.maximum(1/d-1/cfg['wall_influence_m'],0)/d**2
        wall=magnitudes@np.array([[1.,0.],[-1.,0.],[0.,1.],[0.,-1.]])
        force=attraction+radial+wall
        if not np.isfinite(force).all():raise ValueError('在线APF势场包含非有限值')
        self.force_evaluations+=1
        return force,dict(attraction=attraction.tolist(),obstacle_repulsion=radial.tolist(),
            wall_repulsion=wall.tolist(),force=force.tolist(),active_obstacles=active,goal=list(goal))

    def _dynamic_response(self,position,heading,speed,now,contacts):
        return apf_contact_force(self,position,heading,speed,now,contacts)

    def select_goal(self, station, obstacles, previous_goal=0.):
        """Validate only a bounded forward source interval, without planning a detour.

        Prefer goals outside repulsive bands. If the local bands overlap, a
        hull-clear source goal is still admissible. In an entirely blocked
        interval retain the pure-field failure and report it, never substitute
        a goal from a different planner or a different figure-eight branch.
        """
        cfg=self.parameters
        start=max(station+cfg['goal_lookahead_m'],previous_goal)
        end=max(start,station+cfg['goal_search_ahead_m'])
        if not self.closed:start=min(start,self.length);end=min(end,self.length)
        values=np.linspace(start,end,max(1,int(math.ceil((end-start)/cfg['goal_sample_step_m']))+1))
        points=self.spline(values%self.length if self.closed else values)
        gaps=np.full(len(values),np.inf)
        for o in obstacles:
            distance,_=boundary_vectors(points,o)
            gaps=np.minimum(gaps,distance-HULL_RADIUS-cfg['obstacle_margin_m'])
        xmin,xmax,ymin,ymax=POOL_BOUNDS
        wall=np.min(np.c_[points[:,0]-xmin,xmax-points[:,0],points[:,1]-ymin,ymax-points[:,1]],axis=1)-HULL_RADIUS
        valid=wall>=cfg['wall_clearance_m']
        released=np.flatnonzero(valid&(gaps>=cfg['influence_m']))
        hull_clear=np.flatnonzero(valid&(gaps>=.01))
        chosen=int(released[0] if len(released) else hull_clear[0] if len(hull_clear) else 0)
        status='released' if len(released) else 'hull_clear' if len(hull_clear) else 'unavailable'
        return points[chosen],float(values[chosen]),dict(goal_status=status,
            goal_station_m=float(values[chosen]),goal_forward_m=float(values[chosen]-station),
            goal_obstacle_gap_m=float(gaps[chosen]+cfg['obstacle_margin_m']) if obstacles else None)

    def preview(self, state, obstacles, count, dt, desired_speed, _dynamic_retry=0):
        if getattr(self,'dynamic_contacts',()):
            original=self.parameters
            self.parameters=apf_parameters(original)
            try:return self._preview(state,obstacles,count,dt,desired_speed,_dynamic_retry)
            finally:self.parameters=original
        return self._preview(state,obstacles,count,dt,desired_speed,_dynamic_retry)

    def _preview(self, state, obstacles, count, dt, desired_speed, _dynamic_retry=0):
        begin=time.perf_counter();state=np.asarray(state,dtype=float)
        if count<1 or not np.isfinite(dt) or dt<=0:raise ValueError('在线APF预览时域无效')
        if state.shape!=(6,) or not np.isfinite(state).all():raise ValueError('在线APF状态无效')
        committed_before=(None if self.command_position is None else self.command_position.copy(),
                          self.command_heading,self.command_speed,self.goal_station,
                          dict(getattr(self,'_dynamic_side_memory',{})))
        # Governed source timing and measured progress were committed after the previous model step.
        # Local attraction follows measured progress; the red source clock stays independent.
        cfg=self.parameters;measured_goal=cfg.get('goal_uses_measured_projection',False)
        station=cfg.get('live_goal_anchor_m',self.station) if measured_goal else self.reference_station
        point=state[3:5].copy() if self.command_position is None else self.command_position.copy()
        heading=float(state[5]) if self.command_heading is None else self.command_heading
        speed=max(0.,float(state[0])) if self.command_speed is None else self.command_speed
        tracking_scale=min(1.,cfg['reference_tracking_band_m']/max(float(np.linalg.norm(point-state[3:5])),1e-8))
        rows=[];first=None;goal_station=self.goal_station
        for i in range(count+1):
            if i:
                station=(cfg['live_goal_anchor_m'] if self._live_entry_active and 'live_goal_anchor_m' in cfg
                         else self.project(point,station)) if measured_goal else station+self.reference_speed*dt
            pose=state[3:5] if i==0 else point
            return_ahead=cfg['goal_lookahead_m']
            if cfg.get('local_goal_return',False):
                cross_error=float(np.linalg.norm(pose-self.point(station)))
                blend=float(np.clip((cross_error-cfg['local_return_ontrack_m'])/cfg['local_return_error_band_m'],0.,1.))
                return_ahead-=blend*(return_ahead-cfg['local_return_min_ahead_m'])
            reset_goal=bool(cfg.get('local_goal_return',False))
            if reset_goal:
                source_point=self.point(station);return_point=self.point(station+return_ahead)
                segment=np.linspace(pose,return_point,21)
                # 1-Lipschitz surface distance bounds the gaps between 21 chord samples.
                sampling_bound=float(np.linalg.norm(return_point-pose))/40.
                for obstacle in obstacles:
                    distances,_=boundary_vectors(np.vstack([source_point,return_point,segment]),obstacle)
                    gaps=distances-HULL_RADIUS
                    visible=float(gaps[2:].min())-sampling_bound>=cfg['obstacle_margin_m']
                    clear=min(gaps[0],gaps[1])>=cfg['obstacle_margin_m']+.01
                    departing=(min(gaps[0],gaps[1],gaps[2])>=cfg['obstacle_margin_m']+cfg['influence_m']
                               or gaps[1]>=gaps[0]-1e-10)
                    reset_goal=bool(reset_goal and visible and clear and departing)
            if reset_goal:goal_station=0.
            goal_step=self.reference_speed*dt
            minimum_goal=goal_station
            goal_advancing=False
            goal_ratio=0.
            if cfg['advance_goal_with_reference'] and obstacles and not reset_goal:
                pose=state[3:5] if i==0 else point
                near_goal_obstacle=any(o.distance_to_point(pose)-HULL_RADIUS-cfg['obstacle_margin_m']<cfg['influence_m'] for o in obstacles)
                goal_ratio=1. if near_goal_obstacle else cfg['clear_goal_progress_ratio']
                goal_advancing=goal_ratio>0
                if goal_advancing:minimum_goal=min(goal_station+goal_ratio*goal_step,station+cfg['goal_search_ahead_m'])
            if cfg.get('live_visible_source_goals',False):
                goal,goal_station,selection=self._select_live_visible_goal(pose,station,obstacles)
                goal_advancing=False;goal_ratio=0.;minimum_goal=station+self.live_eight_parameters['goal_min_ahead_m']
            elif reset_goal:
                goal_station=station+return_ahead;goal=self.point(goal_station)
                gap=min((o.distance_to_point(goal)-HULL_RADIUS for o in obstacles),default=None)
                selection=dict(goal_status='local_return',goal_station_m=float(goal_station),
                               goal_forward_m=float(return_ahead),goal_obstacle_gap_m=gap)
            else:
                goal,goal_station,selection=self.select_goal(station,obstacles,minimum_goal)
            force,details=self.field(state[3:5] if i==0 else point,goal,obstacles)
            dynamic_cap=math.inf
            contacts=getattr(self,'dynamic_contacts',())
            if contacts:
                added,dynamic_cap,active=self._dynamic_response(
                    state[3:5] if i==0 else point,heading,speed,
                    getattr(self,'dynamic_now',0.)+i*dt,contacts)
                force+=added
                details['dynamic_active_obstacles']=active
                details['dynamic_steering_force']=added.tolist()
                details['force']=force.tolist()
            details.update(selection,goal_minimum_station_m=minimum_goal,goal_advance_active=bool(goal_advancing),
                           goal_advance_ratio=goal_ratio,goal_anchor_station_m=float(station),goal_advance_step_m=float(goal_step),
                           goal_reset_to_local=reset_goal,goal_return_lookahead_m=float(return_ahead))
            if first is None:first=details
            norm=float(np.linalg.norm(force))
            error=math.atan2(math.sin(math.atan2(force[1],force[0])-heading),
                             math.cos(math.atan2(force[1],force[0])-heading)) if norm>1e-10 else 0.
            yaw=float(np.clip(error/dt,-cfg['heading_slew_cap_rps'],cfg['heading_slew_cap_rps']))
            # Retain the existing source-curve yaw/speed envelope; it adds no force.
            ahead=np.linspace(station,station+cfg['goal_lookahead_m'],6)
            wrapped=ahead%self.length if self.closed else np.clip(ahead,0,self.length)
            d1=self.spline(wrapped,1);d2=self.spline(wrapped,2)
            curvature=np.abs(d1[:,0]*d2[:,1]-d1[:,1]*d2[:,0])/np.maximum(np.linalg.norm(d1,axis=1),1e-8)**3
            cap=min(max(0.,desired_speed)*tracking_scale,cfg['speed_cap_mps'],cfg['yaw_rate_cap_rps']/max(float(curvature.max()),1e-8))
            cap=min(cap,dynamic_cap)
            # Reference shaping: reserve distance for turning and deceleration.
            # This is not a proof of real-vessel braking capability.
            approach_cap=cfg['speed_cap_mps']
            if cfg['approach_turn_time_s']>0 and obstacles:
                pose=state[3:5] if i==0 else point
                gap=max(0.,min(o.distance_to_point(pose)-HULL_RADIUS-cfg['obstacle_margin_m'] for o in obstacles))
                braking=cfg['acceleration_cap_mps2'];response=braking*cfg['approach_turn_time_s']
                approach_cap=math.sqrt(response**2+2*braking*gap)-response
                cap=min(cap,approach_cap)
            details['approach_speed_cap_mps']=float(approach_cap)
            target=cap*min(norm/(cfg['force_response_scale']*cfg['attraction']*cfg['goal_lookahead_m']),1.)*max(0.,math.cos(error))
            # Integrate the same pure field more finely near steep gradients.
            # No tangent term, minimum escape speed or alternative planner.
            if cfg['field_micro_steps']>1:
                virtual=point.copy();local_force=force
                for substep in range(cfg['field_micro_steps']):
                    if substep:
                        local_force,_=self.field(virtual,goal,obstacles)
                        if contacts:
                            extra,_,_=self._dynamic_response(virtual,heading,speed,
                                getattr(self,'dynamic_now',0.)+(i+substep/cfg['field_micro_steps'])*dt,contacts)
                            local_force+=extra
                    magnitude=float(np.linalg.norm(local_force));local_cap=cap
                    if cfg['approach_turn_time_s']>0 and obstacles:
                        remaining=max(0.,min(o.distance_to_point(virtual)-HULL_RADIUS-cfg['obstacle_margin_m'] for o in obstacles))
                        response=cfg['acceleration_cap_mps2']*cfg['approach_turn_time_s']
                        local_cap=min(local_cap,math.sqrt(response**2+2*cfg['acceleration_cap_mps2']*remaining)-response)
                    velocity=local_cap*min(magnitude/(cfg['force_response_scale']*cfg['attraction']*cfg['goal_lookahead_m']),1.)
                    if magnitude>1e-10:virtual+=dt/cfg['field_micro_steps']*velocity*local_force/magnitude
                delta=virtual-point;distance=float(np.linalg.norm(delta))
                direction=math.atan2(delta[1],delta[0]) if distance>1e-10 else heading
                error=math.atan2(math.sin(direction-heading),math.cos(direction-heading)) if distance>1e-10 else 0.
                yaw=float(np.clip(error/dt,-cfg['heading_slew_cap_rps'],cfg['heading_slew_cap_rps']))
                target=min(cap,distance/dt)*max(0.,math.cos(error))
                details.update(guidance_displacement_m=delta.tolist(),field_micro_steps=cfg['field_micro_steps'])
            speed=float(np.clip(target,max(0.,speed-cfg['acceleration_cap_mps2']*dt),speed+cfg['acceleration_cap_mps2']*dt))
            rows.append([speed,0.,yaw,*point,heading])
            point=point+dt*speed*np.array([math.cos(heading),math.sin(heading)])
            heading=heading+dt*yaw
            if i==0:
                # Continuous reference, as required by the shared NMPC interface.
                # Commit one interval only; the force is recomputed from measured pose next tick.
                self.command_heading=heading;self.command_position=point.copy();self.command_speed=speed
                self.goal_station=goal_station
        self.last=dict(first,source_station_m=self.station,source_phase=self.phase(self.station),
            source_error_m=float(np.linalg.norm(state[3:5]-self.point(self.station))),
            force_norm=float(np.linalg.norm(first['force'])),preview_steps=count,
            compute_seconds=time.perf_counter()-begin)
        result=np.asarray(rows)
        if not np.isfinite(result).all():raise ValueError('在线APF局部参考数值发散')
        if getattr(self,'dynamic_contacts',()):
            velocity=state[0]*np.array([math.cos(state[5]),math.sin(state[5])])
            # Dynamic exploration only requires non-overlap; the old 50 mm
            # static-obstacle paper margin is not an execution stop threshold.
            dynamic_margin=0.
            if not check_paths(result[:,3:5],np.arange(len(result))*dt,state[3:5],velocity,
                    state[5],self.dynamic_contacts,getattr(self,'dynamic_now',0.),
                    dynamic_margin,result[:,5],enforce_rules=False)[0]:
                times=getattr(self,'dynamic_now',0.)+np.arange(len(result))*dt
                sampled=[(float(np.linalg.norm(result[:,3:5]-c.position_at(times),axis=1).min()
                           -HULL_RADIUS-c.radius),c.obs_id) for c in self.dynamic_contacts]
                gap,contact_id=min(sampled)
                if _dynamic_retry<3:
                    (self.command_position,self.command_heading,self.command_speed,
                     self.goal_station,self._dynamic_side_memory)=committed_before
                    next_retry=_dynamic_retry+1
                    self._dynamic_response_gain=1.6 if next_retry<3 else 2.
                    if next_retry>=2:
                        side=self._dynamic_side_memory.get(contact_id,1.)
                        self._dynamic_side_memory[contact_id]=-side
                    try:
                        retry_speed=desired_speed*(.7 if next_retry==3 else 1.)
                        candidate=self.preview(state,obstacles,count,dt,retry_speed,next_retry)
                        self.last['dynamic_safety_retry']=next_retry
                        return candidate
                    finally:
                        if _dynamic_retry==0:self._dynamic_response_gain=1.
                (self.command_position,self.command_heading,self.command_speed,
                 self.goal_station,self._dynamic_side_memory)=committed_before
                raise ValueError(f'APF动态障碍物理碰撞检查失败：{contact_id}，预览采样净空{gap:.3f}m；已保护停止')
        if _dynamic_retry==0:self._dynamic_response_gain=1.
        return result

# 历史离线势场参考参数
FIELD_PARAMETERS = dict(attraction=1.2, repulsion=.00015, influence=.25,
                        offset_step=.006, angle_step=.018, iterations=480,
                        obstacle_gain=10000., obstacle_band=.001,
                        wall_gain=10000., wall_band=.001,
                        wall_regularization=.03, wall_influence=.15)

# 历史参考平滑工具
def single_field_reference_offsets(station, offsets, translation, closed,
                                   sigma_m=.025, activation_m=.2):
    """[单船APF卡顿 2026-11-05] Numerical reference fit, not a new force.

    A binary translation window previously unlocked a 4cm step over one 6mm
    station. Filter station jitter and join each window with a C2 envelope.
    Keep raw force iterates separately; do not repair clearance or field traps.
    """
    station=np.asarray(station);offsets=np.asarray(offsets)
    step=float((station[-1]-station[0])/(len(station)-1))
    if step<=1e-10:raise ValueError('APF参考拟合需要非零弧长')
    uniform=np.linspace(station[0],station[-1],len(station))
    samples=np.interp(uniform,station,offsets)
    if closed:
        filtered=gaussian_filter1d(samples[:-1],sigma_m/step,mode='wrap')
        filtered=np.r_[filtered,filtered[0]]
    else:filtered=gaussian_filter1d(samples,sigma_m/step,mode='nearest')
    filtered=np.interp(station,uniform,filtered)
    def blend(z):
        z=np.clip(z,0.,1.);return z**3*(10.+z*(-15.+6.*z))
    envelope=np.zeros(len(station))
    edges=np.diff(np.r_[False,translation,False].astype(int))
    for a,b in zip(np.flatnonzero(edges==1),np.flatnonzero(edges==-1)):
        envelope[a:b]=(blend((station[a:b]-station[a])/activation_m)
                       *blend((station[b-1]-station[a:b])/activation_m))
    return filtered*envelope,envelope

# 历史势场规划接口
class FieldPlanningError(ValueError):
    """Geometric field failure evidence; no unsafe route is returned."""
    def __init__(self, message, diagnostics):
        super().__init__(message)
        self.diagnostics = diagnostics

# 保留的历史势场参考
class FieldFormationRoute:
    """Potential field on normal translation/rigid rotation, with ordered phase.

    Phase stations, pose bounds, hull margins and compact C2 interpolation use
    the same representation as the corridor planner. Field iterations generate
    references only. By default unsafe routes are rejected. The explicit
    simulation observation mode keeps failed iterates as evidence; it never
    projects them into the pool or repairs them with another algorithm.
    """
    def __init__(self, algorithm, phases, nominal, obstacles, closed=True, record_failures=False):
        if algorithm!='apf':raise ValueError('活动势场基线仅保留APF')
        self.algorithm = algorithm;self.start = float(phases[0]);self.end = float(phases[-1]);self.closed = closed
        self.smooth_rejoin = True  # common, per-member phase/yaw clock
        self.parameters = dict(FIELD_PARAMETERS)
        self.single_vessel = nominal.shape[1]==1
        self.parameters['formation_variables']=0 if self.single_vessel else 1
        # Simulation observation is not a safety-approved route. Keep the same
        # forces/iterations; record an infeasible iterate instead of repairing it.
        self.record_failures = bool(record_failures)
        self.failed_stations = []
        base = nominal[:, 0];relative = nominal-base[:, None]
        derivative = np.gradient(base, phases, axis=0)
        tangent = derivative/np.maximum(np.linalg.norm(derivative, axis=1, keepdims=True), 1e-10)
        normals = np.c_[-tangent[:, 1], tangent[:, 0]]
        if closed:normals[-1] = normals[0]
        station = np.r_[0., np.cumsum(np.linalg.norm(np.diff(base, axis=0), axis=1))]
        ds = max(float(np.diff(station).mean()), 1e-6)
        join = np.minimum(station, station[-1]-station) if closed else station
        z = np.clip(join/.4, 0., 1.);blend = 10*z**3-15*z**4+6*z**5
        initial = max(.005, min(.025, float(hull_wall_clearance(nominal[0]).min())))
        margins = initial+(.025-initial)*blend
        self.wall_margin = CubicSpline(phases, margins, bc_type='periodic' if closed else 'natural')
        self.leader_margin = max(.005, min(.04, float(hull_wall_clearance(base).min())))
        gaps = np.full(len(phases), 10.);leader_gaps = gaps.copy()
        for o in obstacles:
            gaps = np.minimum(gaps, surface_distance(nominal, o).min(axis=1)-HULL_RADIUS)
            leader_gaps = np.minimum(leader_gaps, surface_distance(base, o)-HULL_RADIUS)
        def expand(mask, length):
            n = min(len(phases)-1, max(1, int(np.ceil(length/ds))))
            pad = np.r_[mask[-n:], mask, mask[:n]] if closed else np.pad(mask, (n, n))
            return np.convolve(pad, np.ones(2*n+1), 'same')[n:-n] > 0
        active = expand((gaps < .25)|(hull_wall_clearance(nominal).min(axis=1) < margins), .3)
        translation = expand(leader_gaps < .25, .5)
        active[0] = translation[0] = False
        # Open tracks also rejoin their original endpoint, never a shifted goal.
        active[-1] = translation[-1] = False
        values = np.zeros((len(phases), 2))
        xmin, xmax, ymin, ymax = POOL_BOUNDS
        self.tangent_decisions = []

        def pose(i, q):
            c, s = np.cos(q[1]), np.sin(q[1]);rot = np.array([[c, -s], [s, c]])
            rel = relative[i]@rot.T
            return base[i]+normals[i]*q[0]+rel, rel

        for i in range(len(phases)):
            previous = values[max(i-1, 0)]
            lo = np.maximum([-.8, -np.deg2rad(100)], previous-[.04, np.deg2rad(6)])
            hi = np.minimum([.8, np.deg2rad(100)], previous+[.04, np.deg2rad(6)])
            if not translation[i]:lo[0] = hi[0] = 0.
            if not active[i]:lo[1] = hi[1] = 0.
            if self.single_vessel:lo[1] = hi[1] = 0.
            q = np.clip(previous, lo, hi);best = None
            steps = np.array([self.parameters['offset_step'], self.parameters['angle_step']])
            last_gradient = np.zeros(2)
            margin = np.full(nominal.shape[1], margins[i]);margin[0] = max(margin[0], self.leader_margin)
            for _ in range(self.parameters['iterations']):
                p, rel = pose(i, q)
                force = self.parameters['attraction']*(nominal[i]-p)
                repulsion = np.zeros_like(force)
                clearances = []
                safe = bool(np.all(hull_wall_clearance(p) >= margin-1e-9))
                for o in obstacles:
                    distance, normal = boundary_vectors(p, o)
                    required = HULL_RADIUS+np.r_[.05, np.full(len(p)-1, .04)]
                    gap = distance-required;clearances.extend(gap)
                    safe &= bool(np.all(gap >= -1e-9))
                    d = np.maximum(gap, .005);d0 = self.parameters['influence']
                    magnitude = self.parameters['repulsion']*np.maximum(1/d-1/d0, 0)/d**2
                    magnitude = magnitude/(1+magnitude/2.)
                    # [势场38%拒绝修复 2026-11-02] The old capped radial
                    # force could balance the much stronger wall potential
                    # while a member remained inside its obstacle margin.
                    # Use the same soft-band potential on obstacle surfaces;
                    # hard hull clearances are unchanged, with no route repair.
                    restore = -self.parameters['obstacle_gain']*np.minimum(gap-self.parameters['obstacle_band'], 0.)
                    repulsion += (magnitude+restore)[:, None]*normal
                # Pool walls are present in all strategies, with identical hull margins.
                wall_gaps = np.stack((p[:, 0]-xmin, xmax-p[:, 0], p[:, 1]-ymin, ymax-p[:, 1]), axis=1)-HULL_RADIUS-margin[:, None]
                wall_normals = np.array([[1., 0.], [-1., 0.], [0., 1.], [0., -1.]])
                # Regularization must retain the difference between two nearby
                # members; hard clipping both forces to the same number erases
                # the restoring torque at a narrow wall and falsely stalls.
                wd = np.maximum(wall_gaps+self.parameters['wall_regularization'], .005)
                wm = self.parameters['repulsion']*np.maximum(1/wd-1/self.parameters['wall_influence'], 0)/wd**2
                wm = wm/(1+wm/2.)
                # A quadratic wall potential remains differentiable inside the
                # soft band, preserving restoring torque where both boats have
                # almost equal clearances. This changes no hard safety margin.
                wall_restore = -self.parameters['wall_gain']*np.minimum(wall_gaps-self.parameters['wall_band'], 0.)
                force += repulsion+(wm+wall_restore)@wall_normals
                # Use the final safe field iterate, rather than selecting the
                # smallest displacement among all earlier iterates (which would
                # discard anticipatory repulsion at every safe station).
                if safe:best = q.copy()
                gradient = np.array([np.sum(force*normals[i]), np.sum(force*np.c_[-rel[:, 1], rel[:, 0]])/max(float(np.sum(rel**2)), .1)])
                steps = np.where(gradient*last_gradient < 0., np.maximum(steps/2, 1e-7), steps)
                last_gradient = gradient
                delta = steps*gradient/(1+abs(gradient))
                new = np.clip(q+delta, lo, hi)
                if np.linalg.norm(new-q) < 1e-8:break
                q = new
            if best is None:
                error = FieldPlanningError(f'{ALGORITHMS[algorithm]}在原轨迹进度{i/(len(phases)-1):.1%}未生成满足整队净空的参考；未切换其他算法',
                    dict(station=i,phase=float(phases[i]),pose=q.tolist(),previous=previous.tolist(),bounds=[lo.tolist(),hi.tolist()],
                         gradient=gradient.tolist(),steps=steps.tolist(),wall_slack_m=(hull_wall_clearance(p)-margin).tolist(),
                         obstacle_slack_m=list(map(float,clearances)),station_values=values[:i].tolist(),tangent_decisions=self.tangent_decisions))
                if not record_failures:raise error
                if not np.isfinite(q).all():raise ValueError('APF数值发散，无法继续仿真')
                self.failed_stations.append({k:v for k,v in error.diagnostics.items()
                                             if k not in ('station_values','tangent_decisions')})
                best=q.copy()
            values[i] = best
        self.raw_field_values=values.copy()
        if self.single_vessel and record_failures:
            values=values.copy()
            # [椭圆平滑 2026-11-05] Uniform phase is not uniform arc length.
            # Retain four source-node spacings at the sparsest part of the
            # curve, with the existing 25mm physical lower bound.
            sigma=max(.025,4.*float(np.diff(station).max()))
            values[:,0],self.reference_activation=single_field_reference_offsets(station,values[:,0],translation,closed,sigma_m=sigma)
            self.parameters.update(reference_fit='single_c2_activation_filtered',
                reference_filter_sigma_m=sigma,reference_filter_min_source_intervals=4,
                reference_activation_blend_m=.2)
        self._fit_reference(phases,values,normals,translation,closed)

    def _fit_reference(self,phases,values,normals,translation,closed):
        """[纯APF失败记录 2026-11-03] Fit unchanged field samples only."""
        self.start=float(phases[0]);self.end=float(phases[-1]);self.closed=closed
        bc = 'periodic' if closed else 'natural'
        first_spline = CubicSpline(phases, values[:, 0], bc_type=bc)
        locked = ~translation
        first = first_spline(phases, 1);second = first_spline(phases, 2)
        first[locked] = second[locked] = 0.
        self.offset = BPoly.from_derivatives(phases, np.c_[values[:, 0], first, second], extrapolate='periodic' if closed else True)
        self.normal = CubicSpline(phases, normals, axis=0, bc_type=bc)
        self.rotation = CubicSpline(phases, values[:, 1], bc_type=bc)
        self.max_offset = float(abs(values[:, 0]).max())
        self.max_rotation_deg = float(np.rad2deg(abs(values[:, 1]).max()))
        self.optimization_success = None  # no nonlinear optimizer in a field baseline

    def point(self, phase, nominal, leader_nominal):
        p = self.start+(phase-self.start)%(self.end-self.start) if self.closed else float(np.clip(phase, self.start, self.end))
        angle = float(self.rotation(p));c, s = np.cos(angle), np.sin(angle)
        rel = np.asarray(nominal)-leader_nominal
        return np.asarray(leader_nominal)+self.normal(p)*float(self.offset(p))+[c*rel[0]-s*rel[1], s*rel[0]+c*rel[1]]


# ======================================================================
# DWA
# ======================================================================
"""DWA: reachable velocity windows, swept braking checks and online source following."""
import math
import time
import json
from pathlib import Path
from datetime import datetime
from hashlib import sha256
import numpy as np
from scipy.interpolate import BPoly,CubicSpline,PchipInterpolator
from PoolSafety import HULL_RADIUS,hull_wall_clearance,live_obstacle_margin,LIVE_REFERENCE_SPEED_CAP,LivePwmDirectionAdapter

LIVE_DWA_BUILD='20261120-apf010-turn006-yaw-release'
LIVE_DWA_EIGHT_BUILD='20261120-eight010-turn006-yaw-release'

# DWA基础参数
DWA_PARAMETERS = dict(update_dt=.2, rollout_dt=.1,minimum_rollout_dt=.005,horizon=3., speed=.18,
                      yaw=.35, formation_yaw=.35, acceleration=.25,
                      yaw_acceleration=.15, formation_acceleration=.1,
                      speed_samples=5, yaw_samples=11, formation_samples=9,
                      max_updates=800, wall_regular=.025,
                      obstacle_leader=.05, obstacle_member=.04,
                      path_weight=12., heading_weight=.25, goal_weight=1., lookahead=.7,
                      formation_weight=.04, progress_weight=1.5,
                      clearance_weight=.015, clearance_softening=.01, velocity_weight=.25,
                      return_weight=.5,return_start=.5,return_end=.8,
                      goal_max_factor=3.,goal_samples=15,
                      goal_angle_samples=37,goal_connection_stations=25,
                      goal_local_offsets=(.1,-.1,.2,-.2,.3,-.3,.4,-.4,.45,-.45),
                      rejoin_search_start=.55,rejoin_tail_arc=.432,
                      sampling_curvature_margin=.9,
                      minimum_reference_speed=.03,max_reference_curvature=10.)

# 当前在线DWA入口与分轨迹参数
class OnlineDWA(OnlineReferenceAdapter):
    def __init__(self, phases, source, kind, algorithm, wall_clearance, closed=True):
        if algorithm != 'dwa':raise ValueError('未知在线局部算法')
        super().__init__(phases,source,closed=closed,wall_clearance=wall_clearance)
        # Reuse only curve geometry and timing, never APF force/goal generation.
        self.configure_curve(kind)
        self.algorithm=algorithm;self.kind=kind;self.planning_updates=0
        self.dwa_previous=np.zeros(3)
        self._base_horizon=float(DWA_PARAMETERS['horizon'])
        self.dwa=DWAPathReferenceRoute.__new__(DWAPathReferenceRoute)
        self.dwa.source=self.spline
        self.dwa.wall_margin=max(wall_clearance,min(DWA_PARAMETERS['wall_regular'],float(hull_wall_clearance(source[0]))))
        self.dwa.parameters=dict(DWA_PARAMETERS,update_dt=.1,formation_yaw=0.,formation_acceleration=0.,
            formation_samples=1,lookahead=.45,projection_back=.08,progress_travel_ratio=1.5,max_lateral_deviation=.5,
            admissibility_policy='physical_geometry_and_motion_with_soft_tracking',minimum_reference_speed=0.,
            tracking_preference_weight=.5,idle_cost=.02,allow_turn_in_place=True,
            reference_speed_limit_mps=.20,reference_yaw_limit_rps=.35)
        if algorithm=='dwa':
            # Use the same hull-wall floor as the runtime controller rather
            # than the extra 25 mm planning preference. The hull radius and
            # real pool bounds still apply to the entire braking sweep.
            self.dwa.wall_margin=float(wall_clearance)
        if kind=='圆形':
            # The clear-path target must cover a full nominal rollout. A
            # shorter target rewards a larger-radius arc at the same speed.
            self.dwa.parameters['lookahead']=max(.45,self.dwa.parameters['horizon']*self.dwa.parameters['speed'])
            # A 0.18 m preparation goal acted like a stop target in the
            # 3-second rollout. Keep the normal source lookahead while avoiding.
            self.dwa.parameters['curve_prepare_min_advance_m']=.45
            # If a farther preparation goal is hidden behind the inflated
            # obstacle, first select a visible lateral goal before it.
            self.dwa.parameters['curve_prepare_advances']=(.45,.30,.18,.08,0.)
            self.dwa.parameters['clear_path_weight']=100.
            # The small circle also needs the exact per-offset checks used by
            # the other curves. An intrusion-depth heuristic can discard the
            # visible outer .12 m goal and leave a very tight inner .36 m one.
            self.dwa.parameters.update(curve_geometric_offsets=True,curve_goal_min_jacobian=.1,
                                       near_goal_distance_m=.15,curve_prepare_heading_weight=.20,
                                       clearance_weight=.005)
            self.dwa.goal_sides={}
        elif kind in ('8字形','椭圆'):
            # A short preparation target can fall behind an inner-turn vessel
            # and reward almost stationary yaw. Try a visible forward station
            # first, retaining the same geometric checks and lateral offsets.
            self.dwa.parameters['curve_prepare_min_advance_m']=.45
            self.dwa.parameters['curve_prepare_advances']=(.45,.30,.18,.08,0.)
            # The hard 50 mm sweep remains mandatory. A three-second min-gap
            # soft score otherwise rewards barely moving before a safe turn.
            if kind=='8字形':self.dwa.parameters['clearance_weight']=.005
            if kind=='8字形':
                self.dwa.parameters.update(advance_reached_preparation=True,preparation_reached_m=.10,
                    goal_reserve_from_safe_start=True,
                    adaptive_preparation_side=True,curve_side_clearance_m=.03,
                    curve_side_probe_m=1.4,curve_side_probe_stations=81,
                    curve_obstacle_lookahead_m=1.25,curve_obstacle_check_stations=65,
                    preparation_advance_m=.08,preparation_refined_step_m=.03,
                    preparation_refined_offset_m=.60,preparation_new_goal_distance_m=.15,
                    clearance_cost_distance='hull_surface_gap',near_goal_distance_m=.20)
            # Validate every offset geometrically: an intrusion-depth heuristic
            # can discard a safe outer goal and leave a folded inner goal.
            self.dwa.parameters['curve_geometric_offsets']=True
            self.dwa.parameters['curve_goal_min_jacobian']=.1
            self.dwa.goal_sides={}
            if kind=='椭圆':
                self.dwa.parameters.update(near_goal_distance_m=.15,curve_side_clearance_m=.03,
                    curve_side_probe_m=.85,curve_side_reselect_before_m=.30,
                    # Score actual hull-surface distance. The independent
                    # sweep/braking gate still enforces the full 50 mm margin.
                    clearance_cost_distance='hull_surface_gap',
                    # Retire a reached lateral waypoint before the finite
                    # rollout treats it as a permanent stopping destination.
                    advance_reached_preparation=True,preparation_reached_m=.15,
                    preparation_advance_m=.08,preparation_refined_step_m=.03,
                    preparation_refined_offset_m=.60,preparation_new_goal_distance_m=.20,
                    goal_reserve_from_safe_start=True,cruise_speed_limit_mps=.12,clear_path_weight=40.)
        self.algorithm_parameters=dict(self.dwa.parameters)
        if algorithm=='dwa':
            self.algorithm_parameters['effective_wall_clearance_m']=self.dwa.wall_margin
            self.algorithm_parameters['spatial_curvature_role']='not_a_hard_motion_filter'
            self.algorithm_parameters['source_clock_lead_time_s']=self.parameters['progress_lead_time_s']
            self.algorithm_parameters['projection_travel_metric']='frenet_compensated' if kind in ('圆形','8字形') else 'ordered_source_arc'
            self.algorithm_parameters['clear_heading_metric']='source_tangent' if kind=='圆形' else 'goal_bearing'
            if kind=='椭圆':self.algorithm_parameters['near_goal_heading_metric']='connection_chord_when_detouring'
            if kind=='圆形':self.algorithm_parameters['near_goal_heading_metric']='connection_chord_when_detouring'
            if kind=='8字形':self.algorithm_parameters['near_goal_heading_metric']='connection_chord_when_detouring'
            if kind in ('8字形','椭圆'):
                self.algorithm_parameters['goal_side_policy']='keep_visible_side_per_obstacle'
            if kind=='8字形':
                self.algorithm_parameters['goal_side_policy']='probe_both_local_corridors_and_reselect_blocked_side'
            if kind=='椭圆':self.algorithm_parameters['goal_side_policy']='prefer_clear_corridor_before_commit_then_keep_visible_side'
            if kind=='圆形':
                self.algorithm_parameters['goal_side_policy']='keep_visible_side_per_obstacle'
                self.algorithm_parameters['clear_terminal_path_weight']=self.dwa.parameters['clear_path_weight']*self.dwa.parameters['horizon']
                self.algorithm_parameters['clear_heading_weight']=self.dwa.parameters['clear_path_weight']*(self.dwa.parameters['horizon']*self.dwa.parameters['speed'])**2
                # Report the curve helper's actual fixed settings, rather than
                # the inherited (unused here) circle-only goal defaults.
                self.algorithm_parameters.update(goal_samples=8,
                    goal_local_offsets=(.12,-.12,.24,-.24,.36,-.36),
                    curve_goal_max_distance_m=1.15,curve_prepare_lookahead_m=.85,
                    curve_prepare_before_block_m=.15)

    def initialize_live(self, state):
        """Ellipse/eight hardware entry: associate progress with measured pose."""
        if self.kind not in ('椭圆','8字形'):raise ValueError('实船DWA当前接入椭圆和8字形')
        state=np.asarray(state,dtype=float)
        if state.shape!=(6,) or not np.isfinite(state).all():raise ValueError('实船DWA初始状态无效')
        margin=live_obstacle_margin('dwa',self.kind)
        self.parameters['obstacle_margin_m']=margin
        self.dwa.parameters['obstacle_leader']=margin
        self.algorithm_parameters.update(obstacle_leader=margin,live_obstacle_margin_m=margin)
        # Match the saved real ellipse APF UI speed; turns use the successful
        # APF manoeuvre cap. Keep these settings local to this hardware entry.
        cruise=min(.10,LIVE_REFERENCE_SPEED_CAP)  # Saved real ellipse APF setting.
        self.dwa.parameters.update(cruise_speed_limit_mps=cruise,reference_speed_limit_mps=cruise)
        self.algorithm_parameters.update(cruise_speed_limit_mps=cruise,reference_speed_limit_mps=cruise)
        # Refine only the hardware goal adapter. Coarse 0.12 m offsets and
        # far-first preparation points inflated a single-bottle detour to 0.36 m.
        maneuver_speed=.06
        goal_reserve=.01+maneuver_speed*LivePwmDirectionAdapter.parameters['neutral_dwell_s']+maneuver_speed**2/(2*self.dwa.parameters['acceleration'])
        local=dict(curve_goal_local_offsets=tuple(v for gap in np.arange(.02,.361,.02)for v in (float(gap),-float(gap))),
            curve_prepare_advances=tuple(float(v)for v in np.arange(.02,.451,.02))+(0.,),
            rank_local_preparation=True,preparation_reached_m=.04,
            preparation_advance_m=.02,preparation_refined_step_m=.02,
            preparation_new_goal_distance_m=.15,curve_goal_min_distance_m=.15,
            goal_endpoint_reserve_m=goal_reserve,initial_goal_side='curve_outside',
            goal_reserve_role='planning_only_APF_10mm_plus_existing_ESC_dwell_and_DWA_braking_distance')
        self.dwa.parameters.update(local);self.algorithm_parameters.update(local)
        self.algorithm_parameters['goal_side_policy']='prefer_curve_outside_then_keep_visible_side'
        points=self.source[:-1] if self.closed else self.source
        distances=np.linalg.norm(points-state[3:5],axis=1)
        candidates=np.flatnonzero(distances<=distances.min()+.001)
        tangent=self.spline(self.arc[candidates],1)
        headings=np.arctan2(tangent[:,1],tangent[:,0])
        errors=np.abs(np.arctan2(np.sin(headings-state[5]),np.cos(headings-state[5])))
        self.station=self.reference_station=float(self.arc[candidates[np.argmin(errors)]])
        self.reference_speed=0.
        self._live_hardware_active=True
        self._live_alignment_active=False
        self._live_braking_recovery=False
        self._live_braking_heading=None
        self._live_execution_positions=None
        self._live_forward_turn_active=False
        self._live_forward_only_active=False
        self._live_translation_braking=False
        self.live_execution_parameters=dict(enter_angle_rad=math.pi/3,exit_angle_rad=math.pi/9,
            runtime_build=LIVE_DWA_BUILD if self.kind=='椭圆' else LIVE_DWA_EIGHT_BUILD,
            stationary_enter_angle_rad=math.pi/9,
            entry_release_distance_m=.03,minimum_curve_lookahead_m=.08,
            position_target_source='visible_DWA_goal_with_UI_speed_horizon_cap',
            forward_input_only='positive_DWA_cruise_unless_explicit_braking',forward_yaw_rate_tracking=False,
            moving_alignment_policy='checked_DWA_braking_then_alignment',
            braking_position_role='bounded_measured_velocity_feedback',
            cruise_speed_mps=cruise,maneuver_speed_mps=maneuver_speed,
            alignment_exit_policy='visible_goal_heading_within_exit_angle',
            yaw_braking_profiles=True,
            maneuver_influence_m=.45,navigation_lead_cap_m=.15,
            turn_position_lead_cap_m=self.dwa.parameters['near_goal_distance_m'],
            alignment_motion=dict(translation_enter_mps=.06,translation_exit_mps=.04,
                maximum_pwm_difference=300.,yaw_rate_cap_rps=.35,
                low_speed_maximum_pwm_difference=500.,yaw_response_min_rps=.15,
                difference_slew_pwm_per_s=100.))
        self.algorithm_parameters['live_execution_parameters']=dict(self.live_execution_parameters)
        self._live_entry_station=self.station
        self._live_entry_active=bool(np.linalg.norm(self.point(self.station)-state[3:5])>
            self.live_execution_parameters['entry_release_distance_m'])
        self._live_capture_goal=None
        self.command_position=state[3:5].copy();self.command_heading=float(state[5])
        self.command_speed=max(0.,float(state[0]))
        self.dwa_previous=np.array([self.command_speed,float(state[2]),0.])

    def preview_live(self, state, obstacles, count, dt, desired_speed):
        """Replan from real pose/rates; retain the independent DWA sampler."""
        if self.kind not in ('椭圆','8字形'):raise ValueError('实船DWA当前接入椭圆和8字形')
        state=np.asarray(state,dtype=float)
        if state.shape!=(6,) or not np.isfinite(state).all():raise ValueError('实船DWA状态无效')
        if self._live_entry_active:
            self._live_entry_active=bool(np.linalg.norm(self.point(self._live_entry_station)-state[3:5])>
                self.live_execution_parameters['entry_release_distance_m'])
        self.station=self._live_entry_station if self._live_entry_active else self.project_live(state[3:5],self.station)
        self.command_position=state[3:5].copy();self.command_heading=float(state[5])
        self.command_speed=max(0.,float(state[0]))
        self.dwa_previous=np.array([self.command_speed,float(state[2]),0.])
        p=self.dwa.parameters
        self._live_measured_state=state.copy()
        # Do not aim across a tight ellipse end-turn. Bound the angular
        # change of the original curve over the existing 0.45 m local window.
        curvature=float(np.max(np.abs(self.dwa.curvature(self.station+np.linspace(0.,.45,25)))))
        p['lookahead']=float(np.clip(self.live_execution_parameters['exit_angle_rad']/max(curvature,1e-8),
            self.live_execution_parameters['minimum_curve_lookahead_m'],.45))
        self._live_capture_goal=self.point(self._live_entry_station) if self._live_entry_active else None
        limit=min(p['cruise_speed_limit_mps'],max(0.,desired_speed))
        near=any(float(surface_distance(state[3:5],o))-HULL_RADIUS<self.live_execution_parameters['maneuver_influence_m'] for o in obstacles)
        maneuver=bool(near or p['lookahead']<p['near_goal_distance_m'] or abs(state[2])>p['yaw_acceleration']*count*dt)
        if maneuver:limit=min(limit,self.live_execution_parameters['maneuver_speed_mps'])
        if p['lookahead']<p['near_goal_distance_m']:
            limit=min(limit,p['yaw']/max(curvature,1e-8))
        self._live_speed_limit_mps=limit
        # If the measured speed can reach the limit within one normal DWA
        # update, retain the decelerating window instead of pulsing a full stop.
        outside=bool(self.command_speed>limit+p['acceleration']*dt+1e-8 or abs(state[2])>p['yaw']+1e-8)
        recovering=bool(self._live_braking_recovery and (
            self.command_speed>limit
            or abs(state[2])>max(0.,p['yaw']-p['yaw_acceleration']*count*dt)))
        self._live_braking_recovery=outside or recovering
        seed=self.dwa_previous.copy()
        rows=self.preview(state,obstacles,count,dt,desired_speed)
        self._live_braking_heading=float(rows[-1,5])
        self.last.update(reference_anchor='measured_live_pose',measured_pose=state[3:6].tolist(),
            measured_velocity_window_seed=seed.tolist(),live_curve='ellipse' if self.kind=='椭圆' else 'eight',
            live_entry_active=self._live_entry_active,live_curve_lookahead_m=p['lookahead'],
            live_speed_limit_mps=limit,live_maneuver_active=maneuver,
            live_translation_braking=self._live_translation_braking,
            live_braking_recovery=bool(self._live_braking_recovery))
        return rows

    def project_live(self, position, previous):
        # The half-ellipse search is useful for simulated detours, but while
        # joining from the centre it can select the opposite arc on every call.
        # Retain the current ordered local branch for measured hardware poses.
        original=self.parameters
        self.parameters=dict(original,projection_search_ahead_m=original['projection_ahead_m'])
        try:return super().project(position,previous)
        finally:self.parameters=original

    def live_tracking_targets(self, state, obstacles, count, dt, desired_speed):
        """Execute DWA's visible goal and checked local rollout, not the pose itself."""
        state=np.asarray(state,dtype=float)
        self._live_forward_turn_active=False
        self._live_forward_only_active=False
        if self._live_translation_braking:
            self._live_alignment_active=True
            c,s=math.cos(state[5]),math.sin(state[5])
            velocity=np.array([state[0]*c-state[1]*s,state[0]*s+state[1]*c])
            distance=min(float(np.linalg.norm(velocity))*count*dt,self.dwa.parameters['near_goal_distance_m'])
            brake_position=state[3:5]-velocity*distance/max(float(np.linalg.norm(velocity)),1e-12)
            segment=np.array([state[3:5],brake_position])
            safe=hull_wall_clearance(segment).min()>=self.parameters['wall_clearance_m']-1e-8
            for obstacle in obstacles:
                safe=bool(safe and segment_surface_distance(segment[:1],segment[1:],obstacle).min()
                    >=HULL_RADIUS+self.parameters['obstacle_margin_m']-1e-8)
            if not safe:brake_position=state[3:5].copy()
            self.last.update(live_execution_mode='active_translation_braking',
                live_heading_target_rad=self._live_braking_heading,
                live_heading_alignment_active=False,live_position_target=brake_position.tolist())
            # Do not route a moving boat through the neutral-centred spin
            # adapter: it suppresses all propulsion above 0.06 m/s. Track the
            # checked DWA brake with a bounded measured-velocity objective.
            return self._live_braking_heading,False,brake_position
        if self._live_braking_recovery:
            self._live_alignment_active=True
            self.last.update(live_execution_mode='measured_rate_braking',
                live_heading_target_rad=self._live_braking_heading,
                live_heading_alignment_active=True,live_position_target=None)
            return self._live_braking_heading,True,None
        goal=np.asarray(self.last['goal'],dtype=float)
        visible=bool(self.last['goal_info'].get('visible'))
        heading=math.atan2(goal[1]-state[4],goal[0]-state[3])
        error=math.atan2(math.sin(heading-state[5]),math.cos(heading-state[5]))
        cfg=self.live_execution_parameters
        self._live_alignment_active=self._live_alignment_required(state,error,visible,count,dt)
        # Brake measured rotation before it carries the bow through the goal.
        # This is an objective using the NMPC horizon, not a new vessel model.
        correction=float(np.clip(state[2]*count*dt,-self.dwa.parameters['yaw']*count*dt,
                                 self.dwa.parameters['yaw']*count*dt))
        target_heading=math.atan2(math.sin(heading-correction),math.cos(heading-correction))
        position=None
        path=self._live_execution_positions
        if (visible and not self._live_alignment_active and path is not None
                and self.last['selected_reference_velocity'][0]>1e-8):
            # This is a position feedback objective, separate from DWA's
            # velocity cap; keep enough lead to overcome the recorded deadband.
            limit=min(max(0.,desired_speed)*count*dt,self.dwa.parameters['cruise_speed_limit_mps']*count*dt,cfg['navigation_lead_cap_m'])
            if not self.last['goal_info'].get('source_capture') and abs(error)>cfg['exit_angle_rad']:
                limit=min(limit,cfg['turn_position_lead_cap_m'])
            # Re-anchoring the one-step velocity window at a measured near-zero
            # speed kept this objective just 24 mm ahead forever. The real
            # model then requested neutral/deadband thrust and never launched.
            # Use the visible DWA navigation goal within the existing UI/H
            # bound. Its entire straight connector is checked below; the
            # applied command still passes the independent pre-send predictor.
            distance=limit
            if distance>1e-8:
                delta=goal-state[3:5];remaining=float(np.linalg.norm(delta))
                point=state[3:5]+delta*min(distance/max(remaining,1e-12),1.)
                segment=np.array([state[3:5],point])
                safe=hull_wall_clearance(segment).min()>=self.parameters['wall_clearance_m']-1e-8
                for obstacle in obstacles:
                    safe=bool(safe and segment_surface_distance(segment[:1],segment[1:],obstacle).min()
                        >=HULL_RADIUS+self.parameters['obstacle_margin_m']-1e-8)
                if safe:position=point
        if not visible:target_heading=None
        # Ordinary curve corrections retain forward motion and track DWA's
        # checked yaw rate. The former 20-degree spin threshold repeatedly
        # neutralised propulsion while measured momentum carried the boat away.
        self._live_forward_turn_active=bool(visible and not self._live_alignment_active
            and position is not None and self.last['selected_reference_velocity'][0]>1e-8)
        self._live_forward_only_active=self._live_forward_turn_active
        self.last.update(live_execution_mode='heading_alignment' if self._live_alignment_active else 'checked_rollout_tracking',
            live_goal_bearing_rad=heading,live_heading_target_rad=target_heading,live_heading_error_rad=error,
            live_heading_brake_correction_rad=correction,
            live_heading_alignment_active=self._live_alignment_active,
            live_forward_turn_active=self._live_forward_turn_active,
            live_forward_only_active=self._live_forward_only_active,
            live_position_target=None if position is None else position.tolist(),
            live_position_target_source=cfg['position_target_source'],
            live_position_lead_limit_m=min(max(0.,desired_speed)*count*dt,self.dwa.parameters['cruise_speed_limit_mps']*count*dt,cfg['navigation_lead_cap_m']))
        return target_heading,self._live_alignment_active,position

    def _live_alignment_required(self,state,error,visible,count,dt):
        cfg=self.live_execution_parameters
        threshold=cfg['exit_angle_rad'] if self._live_alignment_active else cfg['enter_angle_rad']
        if np.linalg.norm(state[:2])<=cfg['alignment_motion']['translation_exit_mps']:
            threshold=min(threshold,cfg['stationary_enter_angle_rad'])
        # Once the bow reaches the visible goal, resume a checked forward arc.
        # Measured yaw is retained by the sampler; waiting for it to disappear
        # in a zero-speed alignment mode can hold the boat through overshoot.
        return bool(visible and abs(error)>threshold)

    def _source_window(self, progress):
        end=progress+1.8
        grid=np.arange(max(0.,progress-.10),end+.011,.01)
        self.dwa.source_s=grid;self.dwa.source_points=self.point(grid)
        self.dwa.source_length=end

    def _dwa_braking_reference(self,pose,heading,previous,steps,dt):
        """One single-vessel DWA braking primitive, with independent rate bounds."""
        p=self.dwa.parameters
        acceleration=np.array([p['acceleration'],p['yaw_acceleration'],p['formation_acceleration']])
        time_grid=np.arange(steps+1)*dt
        rates=np.sign(previous)*np.maximum(abs(previous)-time_grid[:,None]*acceleration,0.)
        average=(rates[:-1]+rates[1:])/2
        angle=heading+np.r_[0.,np.cumsum(average[:,1]*dt)]
        middle=angle[:-1]+average[:,1]*dt/2
        displacement=dt*average[:,0,None]*np.c_[np.cos(middle),np.sin(middle)]
        positions=np.asarray(pose)+np.r_[np.zeros((1,2)),np.cumsum(displacement,axis=0)]
        formation=np.r_[0.,np.cumsum(average[:,2]*dt)]
        return np.c_[positions,angle,formation][None],rates[None]

    def _dwa_preview(self, pose, heading, speed, obstacles, count, dt, desired_speed):
        if getattr(self,'dynamic_contacts',()):
            original=self.dwa.parameters
            self.dwa.parameters=dict(original)
            try:return self._dwa_preview_impl(pose,heading,speed,obstacles,count,dt,desired_speed)
            finally:self.dwa.parameters=original
        return self._dwa_preview_impl(pose,heading,speed,obstacles,count,dt,desired_speed)

    def _dwa_preview_impl(self, pose, heading, speed, obstacles, count, dt, desired_speed):
        d=self.dwa;p=d.parameters;d.obstacles=obstacles
        # A head-on moving contact needs a longer look-ahead than the static
        # three-second rollout; otherwise the boat reacts only ~3 s before CPA.
        p['horizon']=max(self._base_horizon,5.) if getattr(self,'dynamic_contacts',()) else self._base_horizon
        if getattr(self,'dynamic_contacts',()):
            # A head-on contact may need a hard turn that the normal 0.15 rad/s²
            # window cannot reach in one control step.
            p['yaw_acceleration']=max(float(p.get('yaw_acceleration',.15)),.5)
        p['update_dt']=dt;p['rollout_dt']=dt;p['speed']=min(p.get('cruise_speed_limit_mps',.18),max(0.,desired_speed))
        if getattr(self,'_live_hardware_active',False):p['speed']=min(p['speed'],self._live_speed_limit_mps)
        self._source_window(self.station)
        previous=self.dwa_previous.copy()
        candidates,lo,hi=velocity_window(previous,p)
        special=candidates.copy();look=self.station+np.maximum(candidates[:,0],.03)*dt
        special[:,1]=np.clip(candidates[:,0]*d.curvature(look),lo[1],hi[1])
        candidates=np.unique(np.r_[candidates,special],axis=0)
        predicted,velocities=rollout(np.r_[pose,heading,0.],previous,candidates,p)
        constant_count=len(candidates)
        if (getattr(self,'_live_hardware_active',False) or getattr(self,'dynamic_contacts',())) and abs(previous[1])>1e-8:
            # Keep forward speed while braking measured yaw. Constant-yaw
            # three-second samples otherwise favour the full-stop primitive
            # even when the bow already points down a clear return connector.
            speeds=np.unique(candidates[:,0]);n=predicted.shape[1]-1
            t=np.arange(n+1)*dt
            rates=np.zeros((len(speeds),n+1,3))
            rates[:,:,0]=speeds[:,None]
            rates[:,0]=previous
            rates[:,1,0]=speeds
            tail=np.maximum(0.,t-p['horizon'])
            rates[:,:,0]=np.maximum(0.,rates[:,:,0]-tail[None]*p['acceleration'])
            rates[:,:,1]=np.sign(previous[1])*np.maximum(0.,abs(previous[1])-t*p['yaw_acceleration'])
            profiles=np.empty((len(speeds),n+1,4));profiles[:,0]=np.r_[pose,heading,0.]
            for j in range(n):
                average=(rates[:,j]+rates[:,j+1])/2
                middle=profiles[:,j,2]+average[:,1]*dt/2
                profiles[:,j+1]=profiles[:,j]+dt*np.c_[average[:,0]*np.cos(middle),average[:,0]*np.sin(middle),average[:,1],average[:,2]]
            predicted=np.concatenate((predicted,profiles),axis=0)
            velocities=np.concatenate((velocities,rates),axis=0)
            candidates=np.r_[candidates,rates[:,1]]
        window_count=len(candidates)
        # A constant velocity held for three seconds can be unsafe near a
        # wall even when immediate braking is safe. Keep that DWA braking
        # primitive explicitly; its first update obeys the same rate limits.
        brake_states,brake_rates=self._dwa_braking_reference(pose,heading,previous,predicted.shape[1]-1,dt)
        predicted=np.concatenate((predicted,brake_states),axis=0)
        velocities=np.concatenate((velocities,brake_rates),axis=0)
        candidates=np.r_[candidates,np.zeros((1,3))]
        pos=predicted[:,:,:2];valid,gaps=d.safe(pos,velocities,dt)
        contacts=getattr(self,'dynamic_contacts',())
        dynamic_margin=None
        dynamic_rejoin=False
        if contacts:
            ego_velocity=speed*np.array([math.cos(heading),math.sin(heading)])
            now=getattr(self,'dynamic_now',0.)
            dynamic_rejoin=all(
                np.linalg.norm(c.position_at(now)-pose)-HULL_RADIUS-c.radius>.22
                and not encounter(pose,ego_velocity,heading,c,now)['risk'] for c in contacts)
            # Moving contacts get a small extra reserve: the rollout is a
            # simplified kinematic prediction and the ARX plant tracks it with
            # a few millimetres of error. If the current gap is already inside
            # the reserve, degrade to the hard floor instead of rejecting every
            # candidate (which would stop the boat).
            times=np.arange(pos.shape[1])*dt
            for margin in (p['obstacle_leader']+.02,p['obstacle_leader']):
                allowed=check_paths(pos,times,pose,ego_velocity,heading,
                    contacts,getattr(self,'dynamic_now',0.),margin,predicted[:,:,2],
                    enforce_rules=False)
                dynamic_margin=margin
                if allowed.any():
                    valid &= allowed
                    break
            else:
                valid[:]=False
        counts=dict(sampled=len(candidates),velocity_window_samples=window_count,
            immediate_braking_admissible=bool(valid[-1]),geometry_and_braking=int(valid.sum()),
            yaw_braking_samples=window_count-constant_count,dynamic_margin_m=dynamic_margin)
        tracking_ok=np.ones(len(candidates),dtype=bool);tracking_penalty=np.zeros(len(candidates))
        guide,distance=d.project(pos,self.station)
        h=int(round((min(3.,p['horizon']) if dynamic_rejoin else p['horizon'])/dt))
        travel=np.c_[np.zeros(len(pos)),np.cumsum(np.linalg.norm(np.diff(pos,axis=1),axis=-1),axis=1)]
        backtrack=np.maximum(0.,-np.diff(guide[:,:h+1],axis=1)-1e-3).sum(axis=1)
        lateral_excess=np.maximum(0.,distance[:,:h+1].max(axis=1)-p['max_lateral_deviation'])
        tracking_ok&=(backtrack<=1e-12)&(lateral_excess<=1e-12)
        tracking_penalty+=backtrack**2+lateral_excess**2
        tangent=self.spline(guide[:,:h+1],1);tangent/=np.maximum(np.linalg.norm(tangent,axis=-1,keepdims=True),1e-10)
        if self.kind in ('圆形','8字形'):
            # dq=(1-kappa*d)*t*ds+n*dd. Inner eight turns amplify source
            # projection just as a circle does. Use this as a soft tracking
            # metric; the bounded source window still selects the branch.
            normal=np.stack((-tangent[...,1],tangent[...,0]),axis=-1)
            lateral=np.sum((pos[:,:h+1]-self.point(guide[:,:h+1]))*normal,axis=-1)
            jacobian=1-d.curvature(guide[:,:h+1])*lateral
            advance=np.c_[(guide[:,0]-self.station)*jacobian[:,0],
                np.cumsum(np.diff(guide[:,:h+1],axis=1)*(jacobian[:,:-1]+jacobian[:,1:])/2,axis=1)]
            advance[:,1:]+=advance[:,0,None]
            deficit=np.maximum(0.,.1-jacobian.min(axis=1))
            tracking_ok&=deficit<=1e-12
            tracking_penalty+=deficit**2
        else:advance=guide[:,:h+1]-self.station
        excess=np.maximum(0.,advance-p['progress_travel_ratio']*travel[:,:h+1]-.025).max(axis=1)
        tracking_ok&=excess<=1e-12;tracking_penalty+=excess**2
        counts['ordered_progress']=int((valid&tracking_ok).sum())
        forward=np.stack((np.cos(predicted[:,:h+1,2]),np.sin(predicted[:,:h+1,2])),axis=-1)
        backward_heading=np.maximum(0.,-.03-np.sum(forward*tangent,axis=-1).min(axis=1))
        tracking_ok&=backward_heading<=1e-12;tracking_penalty+=backward_heading**2
        counts['all_tracking_preferences']=int((valid&tracking_ok).sum())
        # A slow manoeuvre or in-place turn has large/undefined spatial
        # curvature. Bound its actual reference rates and accelerations,
        # not a minimum forward speed or a curvature ratio yaw/speed.
        rates=velocities;acceleration=abs(np.diff(rates,axis=1))/dt
        executable=(np.isfinite(predicted).all(axis=(1,2))&np.isfinite(velocities).all(axis=(1,2))
            &np.all((rates[:,:,0]>=-1e-8)&(rates[:,:,0]<=p['reference_speed_limit_mps']+1e-8),axis=1)
            &np.all(abs(rates[:,:,1])<=p['reference_yaw_limit_rps']+1e-8,axis=1)
            &np.all(abs(rates[:,:,2])<=1e-8,axis=1)
            &np.all(acceleration[:,:,0]<=p['acceleration']+1e-8,axis=1)
            &np.all(acceleration[:,:,1]<=p['yaw_acceleration']+1e-8,axis=1))
        if getattr(self,'_live_hardware_active',False) and self.kind in ('椭圆','8字形'):
            # Measured k=0 rates are facts, not commands. An overspeed can
            # recover only inside a decreasing, acceleration-bounded envelope;
            # after entering the normal range all original limits apply.
            times=np.arange(rates.shape[1])*dt
            caps=np.array([p['reference_speed_limit_mps'],p['reference_yaw_limit_rps'],0.])
            braking=np.array([p['acceleration'],p['yaw_acceleration'],0.])
            bounds=np.maximum(caps,abs(previous)-times[:,None]*braking)
            executable=(np.isfinite(predicted).all(axis=(1,2))&np.isfinite(rates).all(axis=(1,2))
                &np.all(rates[:,:,0]>=-1e-8,axis=1)
                &np.all(abs(rates)<=bounds+1e-8,axis=(1,2))
                &np.all(acceleration[:,:,0]<=p['acceleration']+1e-8,axis=1)
                &np.all(acceleration[:,:,1]<=p['yaw_acceleration']+1e-8,axis=1))
        valid&=executable
        if getattr(self,'_live_braking_recovery',False):
            valid[:window_count]=False
            counts['measured_rate_braking_only']=True
        counts['executable']=int(valid.sum())
        capture=getattr(self,'_live_capture_goal',None)
        if capture is not None and d._visible_connections(pose,np.asarray(capture)[None])[0]:
            goal=np.asarray(capture);info=dict(detour=False,visible=True,offset_m=0.,
                source_arc_m=self._live_entry_station,source_capture=True)
        else:
            if capture is not None:
                # An occupied entry point is not a permanent capture target.
                # Keep DWA's ordinary obstacle goal/side selection in charge.
                self._live_entry_active=False;self._live_capture_goal=None
            goal,info=d.goal(np.r_[pose,heading,0.],self.station)
        if getattr(self,'_live_hardware_active',False) and self.kind in ('椭圆','8字形'):
            measured=self._live_measured_state;cfg=self.live_execution_parameters['alignment_motion']
            bearing=math.atan2(goal[1]-pose[1],goal[0]-pose[0])
            error=math.atan2(math.sin(bearing-heading),math.cos(bearing-heading))
            threshold=cfg['translation_exit_mps'] if self._live_translation_braking or self._live_alignment_active else cfg['translation_enter_mps']
            self._live_translation_braking=bool(np.linalg.norm(measured[:2])>threshold and
                (self._live_translation_braking or self._live_braking_recovery or
                 self._live_alignment_required(measured,error,info['visible'],count,dt)))
            if self._live_translation_braking:
                valid[:window_count]=False
                counts['active_translation_braking_only']=True
                counts['executable']=int(valid.sum())
        goal_error=np.sum((pos[:,h]-goal)**2,axis=1)
        bearing=np.arctan2(goal[1]-pos[:,h,1],goal[0]-pos[:,h,0])
        heading_error=np.arctan2(np.sin(predicted[:,h,2]-bearing),np.cos(predicted[:,h,2]-bearing))
        if ((self.kind=='圆形' and not info['detour'])
                or (self.kind=='椭圆' and not info['detour'] and np.linalg.norm(goal-pose)<p['near_goal_distance_m'])):
            # Once clear, follow the original circle tangent. Bearing to a
            # nearly reached point flips behind the horizon and biases radius.
            # The same endpoint flip stalls ellipse detours at a close goal.
            direction=np.arctan2(tangent[:,h,1],tangent[:,h,0])
            heading_error=np.arctan2(np.sin(predicted[:,h,2]-direction),np.cos(predicted[:,h,2]-direction))
        elif self.kind in ('圆形','8字形','椭圆') and info['detour'] and np.linalg.norm(goal-pose)<p['near_goal_distance_m']:
            # A nearby lateral goal still needs an outward turn. Use the
            # current connection chord instead of a terminal bearing that
            # flips backwards once a rollout has passed the goal.
            direction=math.atan2(goal[1]-pose[1],goal[0]-pose[0])
            heading_error=np.arctan2(np.sin(predicted[:,h,2]-direction),np.cos(predicted[:,h,2]-direction))
        path_error=np.mean(distance[:,:h+1]**2,axis=1)
        if info['detour']:
            line=goal-pose;q=np.clip(np.sum((pos[:,:h+1]-pose)*line,axis=-1)/max(float(line@line),1e-12),0,1)
            path_error=np.mean(np.sum((pos[:,:h+1]-pose-q[...,None]*line)**2,axis=-1),axis=1)
        physical=np.sum(np.diff(pos[:,:h+1],axis=1)*tangent[:,:h],axis=(1,2))
        soft_gap=gaps+p['obstacle_leader'] if p.get('clearance_cost_distance')=='hull_surface_gap' else gaps
        score=(p['path_weight']*path_error+p['goal_weight']*goal_error+p['heading_weight']*heading_error**2
            -p['progress_weight']*physical-p['velocity_weight']*candidates[:,0]
            +p['clearance_weight']/(np.maximum(soft_gap,0)+p['clearance_softening'])
            +p['tracking_preference_weight']*tracking_penalty)
        if self.kind=='椭圆' and not info['detour']:
            # Once the source is visible, encourage convergence along the
            # whole rollout. A heavy terminal-only error rewards stopping
            # before a short local target; keep that endpoint term circle-only.
            score+=(p['clear_path_weight']-p['path_weight'])*path_error
        if self.kind=='圆形' and not info['detour']:
            # Mean distance alone rushes across the circle before a yaw-limited
            # join. Penalize the predicted final cross-track error as well.
            clear_weight=p['clear_path_weight']
            score+=(clear_weight-p['path_weight'])*path_error
            score+=clear_weight*p['horizon']*distance[:,h]**2
            heading_weight=clear_weight*(p['horizon']*p['speed'])**2
            score+=(heading_weight-p['heading_weight'])*heading_error**2
        if dynamic_rejoin and not info['detour']:
            # Dynamic safety still checks the complete five-second rollout.
            # Score rejoining against its projected source tangent, rather
            # than the bearing back to an already-passed short waypoint.
            capture=min(h,int(round(1./dt)))
            direction=np.arctan2(tangent[:,capture,1],tangent[:,capture,0])
            terminal_heading=np.arctan2(np.sin(predicted[:,capture,2]-direction),
                                       np.cos(predicted[:,capture,2]-direction))
            score+=400.*np.mean(distance[:,:capture+1]**2,axis=1)+600.*distance[:,capture]**2+2.*terminal_heading**2
            # A curvature-fitting constant-yaw sample must not win by waiting
            # forever at the closest source point. This is a soft preference
            # among the same safety-filtered velocity-window candidates.
            score+=4.*np.maximum(0.,1.-candidates[:,0]/.04)
        score[~valid]=np.inf
        # Prefer progress softly. A safe braking/turning candidate must remain
        # available when moving forward would otherwise exhaust the window.
        idle=(candidates[:,0]<=.005)&(abs(candidates[:,1])<=.005)
        score+=p['idle_cost']*idle
        if not np.isfinite(score).any():
            self.last.update(failure_diagnostics=dict(counts),admissibility_policy=p['admissibility_policy'])
            raise ValueError(f"运行中DWA无物理安全候选：采样{counts['sampled']}，池壁/障碍及制动通过{counts['geometry_and_braking']}，运动范围通过{counts['executable']}；已记录失败，未切换算法")
        index=int(np.argmin(score));rows=np.zeros((count+1,6))
        rows[:,0]=velocities[index,:count+1,0];rows[:,2]=velocities[index,:count+1,1]
        rows[:,3:5]=predicted[index,:count+1,:2];rows[:,5]=predicted[index,:count+1,2]
        self.dwa_previous=velocities[index,1].copy()
        if getattr(self,'_live_hardware_active',False) and self.kind in ('椭圆','8字形'):
            # Execution lead belongs to the NMPC horizon, not the longer
            # three-second scoring rollout (which otherwise over-asks surge).
            self._live_execution_positions=predicted[index,:count+1,:2].copy()
        return rows,dict(candidate_count=len(candidates),admissible_candidates=int(valid.sum()),
            admissibility_policy=p['admissibility_policy'],tracking_preferences_soft=True,
            reference_wall_clearance_m=d.wall_margin,
            selected_profile='immediate_braking' if index==window_count else 'forward_yaw_braking' if index>=constant_count else 'velocity_window',
            selected_reference_velocity=candidates[index].tolist(),selected_tracking_penalty=float(tracking_penalty[index]),
            **({'dynamic_rejoin_active':dynamic_rejoin} if contacts else {}),
            goal=goal.tolist(),goal_info=info,braking_tail_checked=True,planner='velocity_window',candidate_counts=counts)

    def _record_dwa_stagnation(self,state,obstacles,dt,pose,heading,speed,previous,memory):
        """Save one exact local decision state after 5 s within a 3 cm area."""
        probe=getattr(self,'_dwa_stall_probe',None)
        if probe is None or np.linalg.norm(state[3:5]-probe['origin'])>.03:
            self._dwa_stall_probe=dict(origin=state[3:5].copy(),elapsed=0.,written=False)
            return
        probe['elapsed']+=dt
        if probe['elapsed']<5. or probe['written']:return
        probe['written']=True
        payload=dict(kind='online_dwa_stagnation_decision_state',curve=self.kind,
            phases=self.phases,source=self.source,source_station_m=self.station,
            reference_station_m=self.reference_station,reference_speed_mps=self.reference_speed,
            state=state,command_before=dict(position=pose,heading=heading,speed=speed),
            previous_velocity=previous,parameters=self.dwa.parameters,
            wall_margin_m=self.dwa.wall_margin,last_decision=self.last,
            goal_sides=memory['goal_sides'],preparation_history=memory['preparation_history'],
            preparation_consumed=memory['preparation_consumed'],
            obstacles=[dict(id=o.obs_id,position=o.position,radius=getattr(o,'radius',None),
                width=getattr(o,'width',None),height=getattr(o,'height',None),angle=getattr(o,'angle',0.)) for o in obstacles])
        try:
            folder=PROJECT_ROOT/'artifacts'/'dwa_stagnation'
            folder.mkdir(parents=True,exist_ok=True)
            path=folder/('state_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
            payload['source_hashes']=source_hashes(('Avoidance.py',))
            def serial(value):
                if isinstance(value,np.ndarray):return value.tolist()
                if isinstance(value,np.generic):return value.item()
                raise TypeError(type(value).__name__)
            path.write_text(json.dumps(payload,ensure_ascii=False,indent=2,default=serial)+'\n',encoding='utf-8')
            self.last['stagnation_state_file']=str(path)
        except (OSError,TypeError,ValueError) as error:
            self.last['diagnostic_capture_error']=str(error)

# 速度窗与预测基础工具
class DWAPlanningError(ValueError):
    def __init__(self, message, diagnostics):
        super().__init__('DWA（刚体参考适配）：'+message+'；未切换其他算法')
        self.diagnostics = diagnostics

def rigid_points(states, relative):
    c, s = np.cos(states[..., 3]), np.sin(states[..., 3])
    x = c[..., None]*relative[:, 0]-s[..., None]*relative[:, 1]
    y = s[..., None]*relative[:, 0]+c[..., None]*relative[:, 1]
    return states[..., None, :2]+np.stack((x, y), axis=-1)

def tangential_travel(positions,center,direction):
    angle=np.arctan2(positions[...,1]-center[1],positions[...,0]-center[0])
    turn=np.arctan2(np.sin(np.diff(angle,axis=-1)),np.cos(np.diff(angle,axis=-1)))
    mid=angle[...,:-1]+turn/2+direction*np.pi/2
    tangent=np.stack((np.cos(mid),np.sin(mid)),axis=-1)
    return np.sum(np.diff(positions,axis=-2)*tangent,axis=(-1,-2))

def executable_rollouts(states,velocities,relative,dt,min_speed=.03,max_curvature=np.inf):
    """Member course limits under the SAME shared .2 m/s / .35 rad/s clock.

    V_i = v*t + Omega*J*r_i; A_i adds Omega' and centripetal terms.
    A safe pose alone does not make a moving rigid reference executable.
    """
    acceleration=np.diff(velocities,axis=1)/dt
    combined=np.ones(len(states),dtype=bool);minimum=None
    for fraction in (0.,.5,1.):
        tau=dt*fraction
        middle=states[:,:-1].copy()
        middle[...,2:]=states[:,:-1,2:]+velocities[:,:-1,1:]*tau+.5*acceleration[...,1:]*tau**2
        u=velocities[:,:-1]+fraction*np.diff(velocities,axis=1)
        c,s=np.cos(middle[...,3]),np.sin(middle[...,3])
        r=np.stack((c[...,None]*relative[:,0]-s[...,None]*relative[:,1],s[...,None]*relative[:,0]+c[...,None]*relative[:,1]),axis=-1)
        jr=np.stack((-r[...,1],r[...,0]),axis=-1)
        t=np.stack((np.cos(middle[...,2]),np.sin(middle[...,2])),axis=-1)
        normal=np.stack((-t[...,1],t[...,0]),axis=-1)
        velocity=u[...,0,None,None]*t[...,None,:]+u[...,2,None,None]*jr
        acc=acceleration[...,0,None,None]*t[...,None,:]+(u[...,0]*u[...,1])[...,None,None]*normal[...,None,:]
        acc=acc+acceleration[...,2,None,None]*jr-u[...,2,None,None]**2*r
        speed=np.linalg.norm(velocity,axis=-1)
        yaw=abs(velocity[...,0]*acc[...,1]-velocity[...,1]*acc[...,0])/np.maximum(speed**2,1e-14)
        scale=np.minimum(.2/np.maximum(speed.max(axis=-1),1e-10),.35/np.maximum(yaw.max(axis=-1),1e-10))
        possible=speed.min(axis=-1)*scale
        stationary=speed.max(axis=-1)<1e-9
        curvature=yaw/np.maximum(speed,1e-10)
        good=((possible>=min_speed-1e-8)&(curvature.max(axis=-1)<=max_curvature+1e-8))|stationary
        combined&=np.all(good,axis=1)
        minimum=possible if minimum is None else np.minimum(minimum,possible)
    return combined,minimum

def velocity_window(previous, parameters=DWA_PARAMETERS):
    """All sampled velocities are reachable in one reference update."""
    p = parameters
    limits = np.array([p['speed'], p['yaw'], p['formation_yaw']])
    acceleration = np.array([p['acceleration'], p['yaw_acceleration'], p['formation_acceleration']])
    lo = np.maximum([0., -limits[1], -limits[2]], previous-acceleration*p['update_dt'])
    hi = np.minimum(limits, previous+acceleration*p['update_dt'])
    grids = [np.unique(np.r_[np.linspace(a, b, n), np.clip(0., a, b), np.clip(old, a, b)])
             for a, b, n, old in zip(lo, hi, (p['speed_samples'], p['yaw_samples'], p['formation_samples']), previous)]
    grids[0]=np.unique(np.r_[grids[0],np.clip(previous[0]*np.array([.5,.75,1.25,1.5]),lo[0],hi[0])])
    controls = np.stack(np.meshgrid(*grids, indexing='ij'), axis=-1).reshape(-1, 3)
    return controls, lo, hi

def rollout(state, previous, controls, parameters=DWA_PARAMETERS):
    """Ramp to each sample, predict, then brake ALL rates to zero together."""
    p = parameters;dt = p['rollout_dt'];count = len(controls)
    acc = np.array([p['acceleration'], p['yaw_acceleration'], p['formation_acceleration']])
    if np.any(abs(controls[:,acc==0.])>1e-12):raise ValueError('禁用的速度维度不能有非零指令')
    stop_times = np.max(np.divide(abs(controls),acc,out=np.zeros_like(controls),where=acc>0.),axis=1)
    n = int(np.ceil((p['horizon']+stop_times.max())/dt))
    states = np.empty((count, n+1, 4));states[:, 0] = state
    velocities = np.empty((count, n+1, 3));velocities[:, 0] = previous
    for j in range(n):
        t = (j+1)*dt
        if t <= p['update_dt']+1e-9:
            u = previous+(controls-previous)*min(t/p['update_dt'], 1.)
        elif t <= p['horizon']+1e-9:u = controls
        else:u = controls*np.maximum(0., 1.-(t-p['horizon'])/np.maximum(stop_times, 1e-10))[:, None]
        average = (velocities[:, j]+u)/2
        middle = states[:, j, 2]+average[:, 1]*dt/2
        states[:, j+1] = states[:, j]+dt*np.c_[average[:, 0]*np.cos(middle), average[:, 0]*np.sin(middle), average[:, 1], average[:, 2]]
        velocities[:, j+1] = u
    return states, velocities

def rigid_velocity_window(previous,relative,radius,direction,parameters=DWA_PARAMETERS,reverse_coupling=True):
    """[UI拒启排查 2026-11-03] Sample both directions of rate coupling."""
    p=parameters
    candidates, lo, hi = velocity_window(previous, p)
    # Include exact original-circle curvature and zero world-frame
    # formation rotation when reachable, without using another planner.
    special = candidates.copy();special[:, 1] = np.clip(direction*special[:, 0]/radius, lo[1], hi[1])
    candidates = np.unique(np.r_[candidates, special], axis=0)
    # Add fine formation-rate samples dictated by member course limits;
    # a .015 rad/s grid increment was too coarse at low forward speed.
    radius_max=max(float(np.linalg.norm(relative,axis=1).max()),.1)
    extra=[]
    for sign in (-1.,1.):
        refined=candidates.copy()
        budget=.5*.35*np.maximum(refined[:,0],.03)/radius_max*p['update_dt']
        refined[:,2]=np.clip(previous[2]+sign*budget,lo[2],hi[2]);extra.append(refined)
        refined=candidates.copy()
        budget=.1*p['max_reference_curvature']*np.maximum(refined[:,0],.002)**2/radius_max*p['update_dt']
        base=previous[2]*refined[:,0]/previous[0] if previous[0]>1e-6 else np.zeros(len(refined))
        refined[:,2]=np.clip(base+sign*budget,lo[2],hi[2]);extra.append(refined)
    coupled=candidates.copy()
    coupled[:,2]=np.clip(previous[2]*coupled[:,0]/previous[0] if previous[0]>1e-6 else 0.,lo[2],hi[2])
    extra.append(coupled)
    if reverse_coupling and abs(previous[2])>1e-6 and previous[0]>1e-6:
        reverse=candidates.copy()
        reverse[:,0]=np.clip(reverse[:,2]*previous[0]/previous[2],lo[0],hi[0])
        extra.append(reverse)
    candidates=np.unique(np.concatenate([candidates]+extra),axis=0)
    return candidates,lo,hi

# 有序曲线局部目标、安全工具与历史路径适配
class DWAPathReferenceRoute:
    algorithm='dwa'
    smooth_rejoin=True

    def __init__(self,phases,nominal,obstacles):
        if nominal.shape[1]!=1:raise ValueError('有序曲线DWA当前仅开放单船')
        self.start=float(phases[0]);self.end=float(phases[-1]);self.obstacles=obstacles
        self.optimization_success=None
        self.parameters=dict(DWA_PARAMETERS,formation_yaw=0.,formation_acceleration=0.,formation_samples=1,
            formation_weight=0.,return_weight=0.,lookahead=.45,max_updates=1500,
            progress_coordinate='ordered_source_arc_m',projection_step=.01,projection_back=.08,
            max_lateral_deviation=.5,progress_travel_ratio=1.5)
        p=self.parameters
        source=nominal[:,0].copy();source[-1]=source[0]
        initial=CubicSpline(phases,source,axis=0,bc_type='periodic')
        dense=np.linspace(self.start,self.end,5761);points=initial(dense)
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
        if arc[-1]<1e-6:raise ValueError('DWA需要非零长度原轨迹')
        self.source_length=float(arc[-1]);self.source=CubicSpline(arc,points,axis=0,bc_type='periodic')
        self.source_phase=PchipInterpolator(arc,dense)
        self.source_s=np.linspace(0.,arc[-1],int(np.ceil(arc[-1]/p['projection_step']))+1)
        self.source_points=self.source(self.source_s)
        self.wall_margin=max(.005,min(p['wall_regular'],float(hull_wall_clearance(source[0]))))
        tangent=self.source(0.,1);heading=float(np.arctan2(tangent[1],tangent[0]))
        state=np.r_[source[0],heading,0.];previous=np.zeros(3);progress=0.
        positions=[state[:2].copy()];source_progress=[0.];self.search_trace=[];self.braking_candidates_checked=0;stalled=0
        for iteration in range(p['max_updates']):
            candidates,lo,hi=velocity_window(previous,p)
            # Original-curve curvature is one reachable sample, not a route
            # replacement. Every sample still passes the same DWA gates.
            special=candidates.copy();look=np.minimum(progress+np.maximum(candidates[:,0],.03)*p['update_dt'],self.source_length)
            special[:,1]=np.clip(special[:,0]*self.curvature(look),lo[1],hi[1])
            candidates=np.unique(np.r_[candidates,special],axis=0)
            predicted,velocities=rollout(state,previous,candidates,p)
            pos=predicted[:,:,:2]
            valid,gaps=self.safe(pos,velocities,p['rollout_dt'])
            counts={'sampled':len(candidates),'geometry_and_braking':int(valid.sum())}
            guide,distance=self.project(pos,progress)
            h=int(round(p['horizon']/p['rollout_dt']));step=int(round(p['update_dt']/p['rollout_dt']))
            travel=np.concatenate((np.zeros((len(pos),1)),np.cumsum(np.linalg.norm(np.diff(pos,axis=1),axis=-1),axis=1)),axis=1)
            valid&=(np.diff(guide[:,:h+1],axis=1).min(axis=1)>=-1e-3)
            valid&=np.all(guide[:,:h+1]-progress<=p['progress_travel_ratio']*travel[:,:h+1]+.025,axis=1)
            valid&=(distance[:,:h+1].max(axis=1)<=p['max_lateral_deviation'])
            tangent=self.source(guide[:,:h+1],1);tangent/=np.maximum(np.linalg.norm(tangent,axis=-1,keepdims=True),1e-10)
            forward=np.stack((np.cos(predicted[:,:h+1,2]),np.sin(predicted[:,:h+1,2])),axis=-1)
            valid&=np.all(np.sum(forward*tangent,axis=-1)>=-.03,axis=1)
            counts['ordered_progress']=int(valid.sum())
            executable,_=executable_rollouts(predicted[:,:h+1],velocities[:,:h+1],np.zeros((1,2)),p['rollout_dt'],p['minimum_reference_speed'],p['sampling_curvature_margin']*p['max_reference_curvature'])
            valid&=executable
            valid&=~((candidates[:,0]<1e-8)&(abs(candidates[:,1])>1e-8))
            counts['executable']=int(valid.sum())
            goal,goal_info=self.goal(state,progress)
            goal_error=np.sum((pos[:,h]-goal)**2,axis=1)
            bearing=np.arctan2(goal[1]-pos[:,h,1],goal[0]-pos[:,h,0])
            heading_error=np.arctan2(np.sin(predicted[:,h,2]-bearing),np.cos(predicted[:,h,2]-bearing))
            path_error=np.mean(distance[:,:h+1]**2,axis=1)
            if goal_info['detour']:
                line=goal-state[:2];q=np.clip(np.sum((pos[:,:h+1]-state[:2])*line,axis=-1)/max(float(line@line),1e-12),0.,1.)
                path_error=np.mean(np.sum((pos[:,:h+1]-state[:2]-q[...,None]*line)**2,axis=-1),axis=1)
            physical_progress=np.sum(np.diff(pos[:,:h+1],axis=1)*tangent[:,:h],axis=(1,2))
            score=(p['path_weight']*path_error+p['goal_weight']*goal_error+p['heading_weight']*heading_error**2
                   -p['progress_weight']*physical_progress-p['velocity_weight']*candidates[:,0]
                   +p['clearance_weight']/(np.maximum(gaps,0.)+p['clearance_softening']))
            score[~valid]=np.inf
            moving=valid&(candidates[:,0]>.005)&(np.linalg.norm(pos[:,step]-state[:2],axis=1)>1e-4)
            if moving.any():score[~moving]=np.inf
            self.braking_candidates_checked+=len(candidates)
            if not np.isfinite(score).any():self.fail('当前有序分支速度窗没有安全可执行候选',iteration,progress,state,previous,counts)
            index=int(np.argmin(score));advance=max(0.,float(guide[index,step])-progress)
            self.search_trace.append(dict(update=iteration,progress=progress/self.source_length,
                source_arc_m=progress,velocity=candidates[index].tolist(),advance_m=advance,
                goal=goal.tolist(),goal_info=goal_info,candidate_counts=counts))
            stalled=stalled+1 if advance<.0003 else 0
            if stalled>=15:self.fail('有序分支局部卡滞',iteration,progress,state,previous,counts)
            for j in range(1,step+1):
                positions.append(pos[index,j].copy());source_progress.append(max(source_progress[-1],float(guide[index,j])))
            state=predicted[index,step].copy();previous=candidates[index].copy();progress=source_progress[-1]
            if progress>self.source_length*.85:
                joined=self.join(state,previous,progress)
                if joined is not None:
                    tail,tail_progress=joined;positions.extend(tail[1:]);source_progress.extend(tail_progress[1:]);break
            if progress>self.source_length-.025:self.fail('末端尚未找到平滑回接',iteration,progress,state,previous,counts)
        else:self.fail('有序曲线规划预算用完',iteration,progress,state,previous,counts)
        positions=np.asarray(positions);positions[-1]=positions[0]
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(positions,axis=0),axis=1))]
        keep=np.r_[True,np.diff(arc)>1e-7];positions=positions[keep];arc=arc[keep];source_progress=np.asarray(source_progress)[keep]
        self.length=float(arc[-1]);self.path=CubicSpline(arc,positions,axis=0,bc_type='periodic')
        self.progress_map=PchipInterpolator(arc,source_progress)
        self.validation=self.validate()
        self.validation.update(updates=iteration+1,braking_candidates_checked=self.braking_candidates_checked,
            original_source_length_m=self.source_length,reference_length_m=self.length,branch_tracking='bounded_ordered_arc',online_runtime_validated=False)
        # Effective ordered-curve policy (the inherited circle-only goal
        # defaults are not the settings used by this adapter).
        self.parameters.update(rejoin_search_start=.85,goal_samples=8,
            goal_local_offsets=(.12,-.12,.24,-.24,.36,-.36),
            curve_goal_max_distance_m=1.15,curve_prepare_lookahead_m=.85,
            curve_prepare_min_advance_m=.18,curve_prepare_before_block_m=.15)

    def curvature(self,s):
        v=self.source(s,1);a=self.source(s,2)
        return (v[...,0]*a[...,1]-v[...,1]*a[...,0])/np.maximum(np.linalg.norm(v,axis=-1),1e-10)**3

    def project(self,points,progress):
        """Search ONLY the reachable local source interval, never the other lobe."""
        span=self.parameters['horizon']*self.parameters['speed']+.25
        lo=max(0,int(np.searchsorted(self.source_s,progress-self.parameters['projection_back']))-1)
        hi=min(len(self.source_s),int(np.searchsorted(self.source_s,progress+span))+2)
        ref=self.source_points[lo:hi];ss=self.source_s[lo:hi]
        index=np.argmin(np.sum((points[...,None,:]-ref)**2,axis=-1),axis=-1)
        best_d=np.full(index.shape,np.inf);best_s=np.zeros(index.shape)
        for shift in (-1,0):
            i=np.clip(index+shift,0,len(ref)-2);a=ref[i];d=ref[i+1]-a
            q=np.clip(np.sum((points-a)*d,axis=-1)/np.maximum(np.sum(d*d,axis=-1),1e-12),0.,1.)
            distance=np.linalg.norm(points-a-q[...,None]*d,axis=-1);s=ss[i]+q*(ss[i+1]-ss[i])
            better=distance<best_d;best_d=np.where(better,distance,best_d);best_s=np.where(better,s,best_s)
        return best_s,best_d

    def safe(self,points,velocities,dt):
        maximum=np.maximum(abs(velocities[:,:-1]),abs(velocities[:,1:]));acc=abs(np.diff(velocities,axis=1))/dt
        error=(acc[...,0]+maximum[...,0]*maximum[...,1])*dt**2/8+1e-6
        wall=np.minimum(hull_wall_clearance(points[:,:-1]),hull_wall_clearance(points[:,1:]))-error
        valid=np.all(wall>=self.wall_margin-1e-8,axis=1);gaps=np.full(len(points),10.)
        for o in self.obstacles:
            gap=segment_surface_distance(points[:,:-1],points[:,1:],o)-error-HULL_RADIUS-self.parameters['obstacle_leader']
            valid&=np.all(gap>=0.,axis=1);gaps=np.minimum(gaps,gap.min(axis=1))
        return valid,gaps

    def side_clearances(self,obstacle,start):
        """Bounded source-offset geometry, used only to prefer a wider side."""
        p=self.parameters;s=np.linspace(start,min(start+p['curve_side_probe_m'],self.source_length),
                                        p.get('curve_side_probe_stations',45))
        base=self.source(s);blocked=surface_distance(base,obstacle)<HULL_RADIUS+p['obstacle_leader']
        if not blocked.any():return {}
        s=s[blocked];base=base[blocked];t=self.source(s,1);t/=np.linalg.norm(t,axis=-1,keepdims=True)
        normal=np.c_[-t[:,1],t[:,0]];result={}
        for side in (-1.,1.):
            best=None
            for offset in side*np.array([.12,.24,.36]):
                if np.min(1-self.curvature(s)*offset)<=p.get('curve_goal_min_jacobian',.1):continue
                points=base+offset*normal;gap=hull_wall_clearance(points)-self.wall_margin
                for o in self.obstacles:gap=np.minimum(gap,surface_distance(points,o)-HULL_RADIUS-p['obstacle_leader'])
                value=float(gap.min())
                if value>=0.:best=value if best is None else max(best,value)
            result[side]=best
        return result

    def _visible_connections(self,start,goals):
        """Check local goal chords without demanding extra reserve at the start.

        The online eight adapter may start between the hard 50 mm clearance
        and the optional extra 0.5 mm goal reserve. Such a safe start must be
        able to leave the obstacle. The chord may not lose its initial
        clearance there, and its destination still needs the full reserve.
        DWA's independent swept motion/braking checks remain authoritative.
        """
        goals=np.asarray(goals);start=np.asarray(start);p=self.parameters
        safe=np.ones(goals.shape[:-1],dtype=bool)
        reserve=p.get('goal_endpoint_reserve_m',.0005);hard=p['obstacle_leader']
        adaptive=p.get('goal_reserve_from_safe_start',False)
        for obstacle in self.obstacles:
            required=hard+reserve
            if adaptive:
                initial=float(surface_distance(start,obstacle))-HULL_RADIUS
                if initial<hard-1e-10:return np.zeros_like(safe)
                required=min(required,max(hard,initial-1e-10))
                safe&=surface_distance(goals,obstacle)>=HULL_RADIUS+hard+reserve
            safe&=segment_surface_distance(np.broadcast_to(start,goals.shape),goals,obstacle)>=HULL_RADIUS+required
        return safe

    def _advancing_preparation(self,state,progress,owner,options,memory):
        """Advance reached lateral DWA goals without replacing the velocity window."""
        p=self.parameters;history=getattr(self,'preparation_history',{})
        consumed=getattr(self,'preparation_consumed',{})
        old=history.get(owner);floor=consumed.get(owner,-np.inf);reached=False
        if old is not None and np.linalg.norm(old[0]-state[:2])<=p['preparation_reached_m']:
            floor=max(floor,old[2]);reached=True
        preferred=memory.get(owner)
        side_gaps={};reselected=False
        if p.get('adaptive_preparation_side',False) and owner is not None:
            # Judge the coming blocked arc, not only a visible point on this
            # side. A goal near the wall may be reachable yet lead nowhere.
            obstacle=next(o for o in self.obstacles if o.obs_id==owner)
            side_gaps=self.side_clearances(obstacle,progress)
            viable=[side for side,gap in side_gaps.items() if gap is not None]
            if viable:
                best=max(viable,key=lambda side:side_gaps[side])
                here=side_gaps.get(preferred)
                if (preferred is None or here is None
                        or (here<p['curve_side_clearance_m'] and side_gaps[best]>=p['curve_side_clearance_m'])):
                    reselected=preferred is not None and preferred!=best
                    preferred=best
            # The constant-offset probes are preferences, never executable
            # paths or a replacement for the DWA swept/braking safety gate.
        def select(available):
            minimum=p.get('curve_goal_min_distance_m',0.)
            if minimum:available=[item for item in available if np.linalg.norm(item[0]-state[:2])>=minimum-1e-8]
            if p.get('rank_local_preparation',False):
                def local_cost(option):
                    delta=option[0]-state[:2]
                    angle=np.arctan2(delta[1],delta[0])-state[2]
                    return (round(abs(option[1]),8),abs(np.arctan2(np.sin(angle),np.cos(angle))),
                        float(np.linalg.norm(delta)),option[2]-progress)
                available=sorted(available,key=local_cost)
            same=[item for item in available if np.sign(item[1])==preferred]
            if p.get('adaptive_preparation_side',False) and side_gaps.get(preferred) is not None:
                # Refine the promising side before settling for an available
                # endpoint on a side whose continuation probe was blocked.
                return same[0] if same else None
            return (same or available)[0] if available else None
        available=[item for item in options if item[2]>=floor+p['preparation_advance_m']-1e-8]
        chosen=select(available)
        if chosen is not None and np.linalg.norm(chosen[0]-state[:2])<=p['preparation_reached_m']:
            floor=max(floor,chosen[2]);reached=True
            available=[item for item in available if item[2]>=floor+p['preparation_advance_m']-1e-8]
            chosen=select(available)
        refined=False
        if chosen is None:
            start=max(progress+p['preparation_advance_m'],floor+p['preparation_advance_m'])
            end=min(progress+p.get('curve_prepare_lookahead_m',.85),self.source_length-.02)
            ss=np.arange(start,end+1e-8,.04)
            if len(ss):
                # The old .12 m lateral grid can miss the corridor between an
                # inflated obstacle and the wall. Refine only this local goal
                # search; all candidate connections retain exact hard checks.
                offsets=np.arange(-p['preparation_refined_offset_m'],p['preparation_refined_offset_m']+1e-8,
                                  p['preparation_refined_step_m'])
                offsets=np.round(offsets,8)
                s=np.repeat(ss,len(offsets));offset=np.tile(offsets,len(ss))
                tangent=self.source(s,1);tangent/=np.linalg.norm(tangent,axis=1,keepdims=True)
                goals=self.source(s)+np.c_[-tangent[:,1],tangent[:,0]]*offset[:,None]
                distance=np.linalg.norm(goals-state[:2],axis=1)
                safe=(hull_wall_clearance(goals)>=self.wall_margin)&(distance>=p['preparation_new_goal_distance_m'])
                safe&=distance<=p.get('curve_goal_max_distance_m',1.15)
                safe&=1-self.curvature(s)*offset>p.get('curve_goal_min_jacobian',.1)
                safe&=self._visible_connections(state[:2],goals)
                choices=np.flatnonzero(safe)
                same=choices[np.sign(offset[choices])==preferred]
                if len(same):choices=same
                if len(choices):
                    cost=abs(offset)+.2*np.maximum(np.sign(self.curvature(s))*offset,0.)+.02*(s-progress)
                    index=int(choices[np.argmin(cost[choices])])
                    chosen=(goals[index],float(offset[index]),float(s[index]));refined=True
        self.preparation_consumed=consumed;self.preparation_history=history
        if np.isfinite(floor):consumed[owner]=floor
        if chosen is None:return None
        history[owner]=(chosen[0].copy(),chosen[1],chosen[2]);memory[owner]=float(np.sign(chosen[1]))
        return chosen[0],dict(detour=True,visible=True,offset_m=chosen[1],source_arc_m=chosen[2],
            preparing_blocked_arc=True,obstacle_id=owner,preferred_side=preferred,chosen_side=memory[owner],
            side_corridor_clearances_m=side_gaps,side_reselected_for_clearance=reselected,
            reached_preparation_advanced=reached,preparation_refined=refined,
            preparation_consumed_source_m=float(floor) if np.isfinite(floor) else None,
            preparation_goal_distance_m=float(np.linalg.norm(chosen[0]-state[:2])))

    def goal(self,state,progress):
        p=self.parameters;distances=np.linspace(p['lookahead'],1.15,8)
        check_s=np.linspace(progress,min(progress+p.get('curve_obstacle_lookahead_m',.85),self.source_length),
                            p.get('curve_obstacle_check_stations',45))
        slack=np.full(len(check_s),10.)
        for o in self.obstacles:slack=np.minimum(slack,surface_distance(self.source(check_s),o)-HULL_RADIUS-p['obstacle_leader'])
        blocked=np.flatnonzero(slack<0.)
        if len(blocked):
            # Prepare a local lateral goal BEFORE the blocked part, rather
            # than waiting until a distant post-obstacle goal cuts the turn.
            memory=getattr(self,'goal_sides',None);options=[];owner=None
            if memory is None and p.get('advance_reached_preparation',False):
                memory={};self.goal_sides=memory
            if memory is not None:
                blocking_point=self.source(check_s[blocked[0]])
                owner=min(self.obstacles,key=lambda o:float(surface_distance(blocking_point,o))).obs_id
                if p.get('initial_goal_side')=='curve_outside':
                    memory.setdefault(owner,float(-np.sign(self.curvature(check_s[blocked[0]])) or 1.))
            for prepare_advance in p.get('curve_prepare_advances',(p.get('curve_prepare_min_advance_m',.18),)):
                prepare=min(max(progress+prepare_advance,float(check_s[blocked[0]])-.15),self.source_length-.02)
                tangent=self.source(prepare,1);tangent/=np.linalg.norm(tangent);normal=np.array([-tangent[1],tangent[0]])
                needed=max(.12,min(.36,float(-slack.min())+.03))
                offsets=np.array(p.get('curve_goal_local_offsets',(.12,-.12,.24,-.24,.36,-.36)))
                if not p.get('curve_geometric_offsets',False):offsets=offsets[abs(offsets)>=needed-1e-9]
                goals=self.source(prepare)+offsets[:,None]*normal
                safe=hull_wall_clearance(goals)>=self.wall_margin
                if 'curve_goal_min_jacobian' in p:
                    safe&=1-self.curvature(prepare)*offsets>p['curve_goal_min_jacobian']
                safe&=self._visible_connections(state[:2],goals)
                choices=np.flatnonzero(safe)
                if len(choices):
                    cost=abs(offsets)+.2*np.maximum(np.sign(self.curvature(prepare))*offsets,0.)
                    if memory is None:
                        index=int(choices[np.argmin(cost[choices])])
                        return goals[index],dict(detour=True,visible=True,offset_m=float(offsets[index]),source_arc_m=prepare,preparing_blocked_arc=True)
                    for index in choices[np.argsort(cost[choices])]:
                        options.append((goals[index],float(offsets[index]),float(prepare)))
            if p.get('advance_reached_preparation',False):
                advanced=self._advancing_preparation(state,progress,owner,options,memory)
                if advanced is not None:return advanced
                # Never select the consumed preparation point again. Continue
                # the existing visible-source search if no continuation fits.
                options=[]
            if options:
                if p.get('curve_prepare_heading_weight',0.)>0.:
                    # Rank ALL visible preparation stations on the circle,
                    # rather than always taking the first (farthest) one.
                    # A far inner goal can demand a sharp turn and suppress
                    # speed although an earlier shallow outer goal is clear.
                    def preparation_cost(option):
                        delta=option[0]-state[:2]
                        bearing=np.arctan2(delta[1],delta[0])
                        turn=np.arctan2(np.sin(bearing-state[2]),np.cos(bearing-state[2]))
                        return (abs(option[1])+.2*max(float(np.sign(self.curvature(option[2]))*option[1]),0.)
                            +p['curve_prepare_heading_weight']*turn**2+.02*(option[2]-progress))
                    options.sort(key=preparation_cost)
                preferred=memory.get(owner)
                side_gaps={};reselected=False
                if 'curve_side_clearance_m' in p and (preferred is None or progress<=float(check_s[blocked[0]])-p['curve_side_reselect_before_m']):
                    obstacle=next(o for o in self.obstacles if o.obs_id==owner)
                    side_gaps=self.side_clearances(obstacle,float(check_s[blocked[0]]))
                    current=preferred if preferred is not None else float(np.sign(options[0][1]))
                    other=-current;here=side_gaps.get(current);there=side_gaps.get(other)
                    if (here is None or here<p['curve_side_clearance_m']) and there is not None and there>=p['curve_side_clearance_m'] and any(np.sign(x[1])==other for x in options):
                        preferred=other;reselected=True
                same=[x for x in options if np.sign(x[1])==preferred]
                chosen=(same or options)[0];memory[owner]=float(np.sign(chosen[1]))
                return chosen[0],dict(detour=True,visible=True,offset_m=chosen[1],source_arc_m=chosen[2],
                    preparing_blocked_arc=True,obstacle_id=owner,preferred_side=preferred,chosen_side=memory[owner],
                    side_corridor_clearances_m=side_gaps,side_reselected_for_clearance=reselected)
        ss=np.minimum(progress+distances,self.source_length-.02)
        offsets=np.r_[0.,p.get('curve_goal_local_offsets',(.12,-.12,.24,-.24,.36,-.36))]
        s=np.repeat(ss,len(offsets));offset=np.tile(offsets,len(ss));t=self.source(s,1);t/=np.linalg.norm(t,axis=-1,keepdims=True)
        goals=self.source(s)+np.c_[-t[:,1],t[:,0]]*offset[:,None]
        safe=hull_wall_clearance(goals)>=self.wall_margin
        if 'curve_goal_min_jacobian' in p:
            safe&=1-self.curvature(s)*offset>p['curve_goal_min_jacobian']
        safe&=self._visible_connections(state[:2],goals)
        choices=np.flatnonzero(safe)
        if not len(choices):return self.source(min(progress+p['lookahead'],self.source_length)),dict(detour=True,visible=False,offset_m=0.)
        # Stay with the first visible source station. A distant zero-offset
        # goal beyond a tight end-turn otherwise shortcuts its medial axis,
        # where closest-point projection becomes ambiguous even on an ellipse.
        choices=choices[abs(s[choices]-s[choices].min())<1e-8]
        cost=abs(offset)+.02*np.maximum(np.sign(self.curvature(s))*offset,0.)
        index=int(choices[np.argmin(cost[choices])])
        return goals[index],dict(detour=bool(abs(offset[index])>1e-9 or s[index]-progress>p['lookahead']+.1),
            visible=True,offset_m=float(offset[index]),source_arc_m=float(s[index]))

    def join(self,state,previous,progress):
        for advance in (.25,.45,.65):
            target=min(progress+advance,self.source_length-self.parameters['rejoin_tail_arc'])
            if target<=progress+.05:continue
            point=self.source(target);v=self.source(target,1);v/=np.linalg.norm(v)
            tangent=np.array([np.cos(state[2]),np.sin(state[2])]);k=previous[1]/max(previous[0],.01)
            length=max(target-progress,float(np.linalg.norm(point-state[:2])))
            poly=BPoly.from_derivatives([0.,length],[[state[:2],tangent,k*np.array([-tangent[1],tangent[0]])],
                [point,v,self.curvature(target)*np.array([-v[1],v[0]])]])
            x=np.linspace(0.,length,max(40,int(length/.003)));s=progress+(target-progress)*x/length
            tail=np.linspace(target,self.source_length,max(40,int((self.source_length-target)/.003)))[1:]
            points=np.r_[poly(x),self.source(tail)];guide=np.r_[s,tail]
            arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
            v=np.gradient(points,arc,axis=0);a=np.gradient(v,arc,axis=0);speed=np.linalg.norm(v,axis=1)
            k=abs(v[:,0]*a[:,1]-v[:,1]*a[:,0])/np.maximum(speed,1e-10)**3
            safe=hull_wall_clearance(points).min()>=self.wall_margin
            for o in self.obstacles:safe&=bool(surface_distance(points,o).min()>=HULL_RADIUS+self.parameters['obstacle_leader']+.0005)
            if safe and speed.min()>.5 and k.max()<9. and np.all(np.sum(v*self.source(guide,1),axis=1)>0.):
                self.rejoin_info=dict(start_fraction=progress/self.source_length,return_fraction=target/self.source_length,exact_original_tail_m=self.source_length-target)
                return points,guide
        return None

    def validate(self):
        grid=np.linspace(0.,self.length,5761);p=self.path(grid);v=self.path(grid,1);a=self.path(grid,2)
        rate=np.linalg.norm(v,axis=1);k=abs(v[:,0]*a[:,1]-v[:,1]*a[:,0])/np.maximum(rate,1e-10)**3
        gap=min((float(surface_distance(p,o).min()-HULL_RADIUS) for o in self.obstacles),default=10.)
        clock=np.minimum(.2/np.maximum(rate,1e-10),.35/np.maximum(k*rate,1e-10));minimum=float((rate*clock).min())
        if gap<self.parameters['obstacle_leader']-1e-5 or hull_wall_clearance(p).min()<self.wall_margin-1e-5 or k.max()>10. or minimum<.03:
            raise DWAPlanningError('有序曲线连续插值未通过净空/可执行性检查',dict(stage='curve_interpolant',obstacle_gap_m=gap,
                wall_gap_m=float(hull_wall_clearance(p).min()),max_curvature=float(k.max()),min_clock_speed_mps=minimum))
        return dict(obstacle_gap_m=gap,max_curvature=float(k.max()),min_clock_speed_mps=minimum,rejoin=self.rejoin_info)

    def fail(self,message,iteration,progress,state,previous,counts):
        raise DWAPlanningError(message,dict(stage='ordered_curve_window',update=iteration,progress=progress/self.source_length,
            state=state.tolist(),velocity=previous.tolist(),candidate_counts=counts,search_trace=self.search_trace[-20:],
            braking_candidates_checked=self.braking_candidates_checked))

    def point(self,phase,nominal,leader_nominal):
        fraction=((phase-self.start)/(self.end-self.start))%1.
        return self.path(fraction*self.length)

    def nominal_phase(self,phase):
        q=(np.asarray(phase)-self.start)/(self.end-self.start);cycles=np.floor(q);fraction=q-cycles
        return self.source_phase(np.clip(self.progress_map(fraction*self.length),0.,self.source_length))+cycles*(self.end-self.start)

# 保留的历史圆形/编队适配
class DWAReferenceRoute:
    """Rigid velocity sampling for one unchanged circle; no optimizer fallback."""
    def __init__(self, phases, nominal, obstacles, center, radius):
        self.algorithm = 'dwa';self.parameters = dict(DWA_PARAMETERS)
        self.obstacles = obstacles
        self.start = float(phases[0]);self.end = float(phases[-1]);self.smooth_rejoin = True
        self.optimization_success = None
        self.center = np.asarray(center, dtype=float);self.radius = float(radius)
        base = nominal[:, 0];self.relative = nominal[0]-base[0]
        self.single_vessel=len(self.relative)==1
        if self.single_vessel:
            # The sampled controls reduce to (v,w). No independent formation
            # rotation, orientation target or rotation-return cost survives.
            self.parameters.update(formation_yaw=0.,formation_acceleration=0.,
                formation_samples=1,formation_weight=0.,return_weight=0.,
                consistent_rotation=False)
        self.half_turn_symmetric=all(np.linalg.norm(self.relative+r,axis=1).min()<1e-9 for r in self.relative)
        if radius<=1e-8 or np.max(abs(np.linalg.norm(base-self.center,axis=1)-radius))>1e-6:
            raise DWAPlanningError('当前试验入口要求领船为未偏置原圆',dict(radius=radius))
        radial = base[0]-self.center
        self.initial_angle = float(np.arctan2(radial[1], radial[0]))
        delta = base[1]-base[0]
        cross = radial[0]*delta[1]-radial[1]*delta[0]
        self.direction = 1. if cross > 0 else -1.
        heading = self.initial_angle+self.direction*np.pi/2
        state = np.r_[base[0], heading, 0.];previous = np.zeros(3)
        states = [state.copy()];controls_history = [previous.copy()];progress_history = [0.]
        progress = 0.;stall = 0;self.braking_candidates_checked = 0
        self.search_trace=[]
        self.integration_steps=[]
        initial_wall = float(hull_wall_clearance(nominal[0]).min())
        self.initial_wall = max(.005, min(.025, initial_wall))
        p = self.parameters;step = int(round(p['update_dt']/p['rollout_dt']))
        for iteration in range(p['max_updates']):
            base,lo,hi=rigid_velocity_window(previous,self.relative,radius,self.direction,p,False)
            candidates,_,_=rigid_velocity_window(previous,self.relative,radius,self.direction,p,True)
            base_keys=set(map(tuple,base))
            base_sample=np.array([tuple(value) in base_keys for value in candidates])
            # [扫掠误拒修复 2026-11-03] Near a safety boundary, a coarse
            # chord-error bound can reject motion that moves away immediately.
            # Refine the SAME dynamics/geometry, never lower the safety line.
            for integration_dt in (p['rollout_dt'],p['rollout_dt']/5,p['minimum_rollout_dt']):
                predicted, velocities = rollout(state, previous, candidates,dict(p,rollout_dt=integration_dt))
                points = rigid_points(predicted, self.relative)
                angle = np.arctan2(predicted[..., 1]-self.center[1], predicted[..., 0]-self.center[0])
                guide = progress+self.direction*np.arctan2(np.sin(angle-angle[:, :1]), np.cos(angle-angle[:, :1]))
                valid, gaps = self._safe_rollouts(points, velocities, guide,integration_dt)
                if np.any(valid&base_sample&(candidates[:,0]>.005)):break
            step=int(round(p['update_dt']/integration_dt))
            if p.get('consistent_rotation',False):
                rotation_progress=self.direction*predicted[...,3]
                valid&=(self.direction*candidates[:,2]>=-1e-9)
                valid&=(rotation_progress.min(axis=1)>=-1e-8)&(rotation_progress.max(axis=1)<=2*np.pi+1e-8)
            counts=dict(sampled=len(candidates),geometry_and_braking=int(valid.sum()))
            valid &= (np.diff(guide, axis=1).min(axis=1) >= -1e-5)
            # Per-member reference speed; the shared controller still applies
            # its existing speed/yaw clock. Avoid vanishing-speed cusps here.
            distances = np.linalg.norm(np.diff(points, axis=1), axis=-1)/integration_dt
            cruise = distances[:, 1:int(p['horizon']/integration_dt)]
            valid &= (cruise.max(axis=(1, 2)) <= .2+1e-5)
            moving = candidates[:, 0] > .015
            h = int(round(p['horizon']/integration_dt))
            instantaneous=(velocities[:,:h,0]+velocities[:,1:h+1,0])/2
            valid&=np.all(distances[:,:h]>=.2*instantaneous[...,None]-1e-8,axis=(1,2))
            counts['before_member_course']=int(valid.sum())
            counts['moving_before_member_course']=int((valid&(candidates[:,0]>.005)).sum())
            executable,_=executable_rollouts(predicted[:,:h+1],velocities[:,:h+1],self.relative,integration_dt,p['minimum_reference_speed'],p['sampling_curvature_margin']*p['max_reference_curvature'])
            valid&=executable
            valid&=~((candidates[:,0]<1e-8)&(abs(candidates[:,1])>1e-8))
            # Refine only when the old mesh has no executable forward sample.
            # This keeps accepted old references unchanged while filling a
            # missing coupled-deceleration direction; all gates remain active.
            base_moving=valid&base_sample&(candidates[:,0]>.005)
            counts['base_moving_admissible']=int(base_moving.sum())
            if base_moving.any():valid&=base_sample
            counts['refined_moving_admissible']=int((valid&~base_sample&(candidates[:,0]>.005)).sum())
            counts.update(admissible=int(valid.sum()),moving_admissible=int((valid&(candidates[:,0]>.005)).sum()))
            self.last_candidate_counts=counts
            radial_error = np.linalg.norm(predicted[:, :h+1, :2]-self.center, axis=-1)-radius
            goal,lookahead,goal_visible,goal_phi,goal_info=self._joint_goal(state,progress)
            difference=predicted[:,h,3]-goal_phi
            formation_error=np.arctan2(np.sin(difference),np.cos(difference))
            # [DWA20.4%卡滞排查 2026-11-03] Evaluate the bearing to a
            # local original-track goal rather than the original tangent.
            target_angle=np.arctan2(goal[1]-predicted[:,h,1],goal[0]-predicted[:,h,0])
            heading_error=np.arctan2(np.sin(predicted[:,h,2]-target_angle),np.cos(predicted[:,h,2]-target_angle))
            # [整队目标位姿 2026-11-03] Score labelled boat positions at
            # the same rigid goal. Leader-only goals missed member passages.
            goal_points=rigid_points(np.r_[goal,0.,goal_phi],self.relative)
            goal_error=np.mean(np.sum((points[:,h]-goal_points)**2,axis=-1),axis=1)
            # A blocked nominal arc must not pull the window back through
            # its obstacle. During a checked local detour, score distance to
            # the current joint-goal connection; restore circle distance as
            # soon as a normal lookahead goal is available. Guidance only:
            # reachable/braking/member constraints still choose the prefix.
            local_detour=(not goal_visible or lookahead>p['lookahead']+1e-6 or abs(goal_info.get('normal_offset_m',0.))>1e-8)
            path_error=np.mean(radial_error**2,axis=1)
            if local_detour:
                line=goal-state[:2]
                projection=np.clip(np.sum((predicted[:,:h+1,:2]-state[:2])*line,axis=-1)/max(float(line@line),1e-12),0.,1.)
                nearest=state[:2]+projection[...,None]*line
                path_error=np.mean(np.sum((predicted[:,:h+1,:2]-nearest)**2,axis=-1),axis=1)
            # Reward physical tangential travel, not angular phase gain: the
            # latter paid more per metre on a shrunken inner circle.
            travel=tangential_travel(predicted[:,:h+1,:2],self.center,self.direction)/radius
            z=np.clip((guide[:,h]/(2*np.pi)-p['return_start'])/(p['return_end']-p['return_start']),0.,1.)
            return_blend=10*z**3-15*z**4+6*z**5
            labelled_error=(predicted[:,h,3]-self.direction*2*np.pi) if p.get('consistent_rotation',False) else np.arctan2(np.sin(predicted[:,h,3]),np.cos(predicted[:,h,3]))
            score = (p['goal_weight']*goal_error+p['path_weight']*path_error+p['heading_weight']*heading_error**2
                     +p['formation_weight']*formation_error**2-p['progress_weight']*travel
                     +p['return_weight']*return_blend*labelled_error**2
                     -p['velocity_weight']*candidates[:, 0]+p['clearance_weight']/(np.maximum(gaps,0.)+p['clearance_softening']))
            score[~valid] = np.inf
            # Continuous static bypass is the task. A safe stationary option
            # must not outrank available executable forward motion merely
            # because it temporarily has a smaller goal/path error.
            translating=valid&(candidates[:,0]>.005)&(np.linalg.norm(predicted[:,step,:2]-state[:2],axis=1)>1e-4)
            initial_bearing=np.arctan2(goal[1]-state[1],goal[0]-state[0])
            error=np.arctan2(np.sin(initial_bearing-state[2]),np.cos(initial_bearing-state[2]))
            turn_speed=max(p['minimum_reference_speed'],p['speed']*max(0.,np.cos(error))**2,lo[0])
            prepared=translating&(candidates[:,0]<=turn_speed+1e-9)
            if prepared.any():score[~prepared]=np.inf
            elif translating.any():score[~translating]=np.inf
            self.braking_candidates_checked += len(candidates)
            if not np.isfinite(score).any():
                self._fail('当前速度窗内没有同时满足整队净空、制动及转弯可执行性的候选', iteration, progress, state, previous, states)
            index = int(np.argmin(score))
            advance = float(guide[index, step]-progress)
            self.search_trace.append(dict(update=iteration,progress=progress/(2*np.pi),
                sampled=len(candidates),valid=int(valid.sum()),moving_valid=int((valid&(candidates[:,0]>.005)).sum()),
                velocity=candidates[index].tolist(),score=float(score[index]),advance=advance,
                lookahead_m=float(lookahead),goal_visible=bool(goal_visible),goal=goal.tolist(),
                goal_phi=float(goal_phi),goal_info=goal_info,local_detour_guide=bool(local_detour),integration_dt=integration_dt))
            stall = stall+1 if advance < .0005 else 0
            if stall >= 12:self._fail('局部卡滞，未生成等待障碍通过的参考', iteration, progress, state, previous, states)
            for j in range(1, step+1):
                states.append(predicted[index, j].copy());controls_history.append(velocities[index, j].copy())
                self.integration_steps.append(integration_dt)
                progress_history.append(float(guide[index, j]))
            state = predicted[index, step].copy();previous = candidates[index].copy();progress = float(guide[index, step])
            targets=sorted(set((2*np.pi-p['rejoin_tail_arc']/self.radius,(progress+2*np.pi)/2)))
            if progress > 2*np.pi*p['rejoin_search_start']:
                joined=None
                for target_progress in targets:
                    if target_progress<=progress+.02:continue
                    for length_scale in (1.,1.2,.8):
                        end_phi=self.direction*2*np.pi if p.get('consistent_rotation',False) else None
                        joined=self._join(state,previous,progress,target_progress,length_scale,end_phi)
                        if joined is not None:break
                    if joined is not None:break
                if joined is not None:
                    path, orientation = joined
                    for pos, phi in zip(path[1:], orientation[1:]):states.append(np.r_[pos, heading, phi])
                    self.rejoin_info=dict(start_progress_fraction=progress/(2*np.pi),
                        original_circle_return_fraction=target_progress/(2*np.pi),
                        exact_original_tail_m=(2*np.pi-target_progress)*self.radius,length_scale=length_scale)
                    break
            if progress > 2*np.pi-.08:
                self._fail('整圈末端没有找到满足净空的平滑原轨迹回接', iteration, progress, state, previous, states)
        else:self._fail('规划预算用完', iteration, progress, state, previous, states)
        states = np.asarray(states)
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(states[:, :2], axis=0), axis=1))]
        keep = np.r_[True, np.diff(arc) > 1e-7];states = states[keep];arc = arc[keep]
        states[-1, :2] = states[0, :2]
        self.length = float(arc[-1]);self.positions = states[:, :2];self.angles = states[:, 3];self.arc = arc
        winding = round((states[-1, 3]-states[0, 3])/(2*np.pi))
        self.angle_winding = winding
        detrended = states[:, 3]-2*np.pi*winding*arc/self.length;detrended[-1] = detrended[0]
        self.path = CubicSpline(arc, states[:, :2], axis=0, bc_type='periodic')
        self.rotation = CubicSpline(arc, detrended, bc_type='periodic')
        execution=self._validate_execution()
        self.validation = dict(updates=iteration+1,braking_candidates_checked=self.braking_candidates_checked,
                               original_radius_m=radius,reference_length_m=self.length,
                               reference_only=True,online_runtime_validated=False,
                               rejoin=getattr(self,'rejoin_info',None),**execution)

    def _validate_execution(self):
        """Gate the ACTUAL interpolant before any dynamics/UI timer starts."""
        grid=np.linspace(0.,self.length,5761)
        angle=self.rotation(grid)+2*np.pi*self.angle_winding*grid/self.length
        rate=self.rotation(grid,1)+2*np.pi*self.angle_winding/self.length
        second=self.rotation(grid,2)
        c,s=np.cos(angle),np.sin(angle)
        r=np.stack((c[:,None]*self.relative[:,0]-s[:,None]*self.relative[:,1],s[:,None]*self.relative[:,0]+c[:,None]*self.relative[:,1]),axis=-1)
        jr=np.stack((-r[...,1],r[...,0]),axis=-1)
        velocity=self.path(grid,1)[:,None]+rate[:,None,None]*jr
        acceleration=self.path(grid,2)[:,None]+second[:,None,None]*jr-rate[:,None,None]**2*r
        speed=np.linalg.norm(velocity,axis=-1)
        curvature=abs(velocity[...,0]*acceleration[...,1]-velocity[...,1]*acceleration[...,0])/np.maximum(speed,1e-10)**3
        clock=np.minimum(.2/np.maximum(speed.max(axis=1),1e-10),(.35/np.maximum(curvature*speed,1e-10)).min(axis=1))
        minimum=float((speed*clock[:,None]).min());maximum=float(curvature.max())
        result=dict(minimum_member_reference_speed_mps=minimum,max_member_curvature_per_m=maximum,
                    execution_validation_stations=len(grid))
        if minimum<self.parameters['minimum_reference_speed'] or maximum>self.parameters['max_reference_curvature']:
            raise DWAPlanningError('连续参考可执行性不足，已在启动前拒绝',dict(stage='interpolant_execution',**result))
        return result

    def _margin(self, guide):
        distance = self.radius*np.minimum(np.maximum(guide, 0.), np.maximum(2*np.pi-guide, 0.))
        z = np.clip(distance/.4, 0., 1.);blend = 10*z**3-15*z**4+6*z**5
        return self.initial_wall+(self.parameters['wall_regular']-self.initial_wall)*blend

    def _local_goal(self,state,progress):
        """First visible forward goal on the UNCHANGED original circle.

        Only leader visibility is used for guidance; full rigid rollouts still
        decide admissibility. No offset waypoint, field or optimizer is used.
        This bounded visibility rule is an explicit path-following adaptation.
        """
        maximum=min(self.parameters['goal_max_factor']*self.parameters['lookahead'],(np.pi-.05)*self.radius)
        distances=np.linspace(self.parameters['lookahead'],maximum,self.parameters['goal_samples'])
        angles=self.initial_angle+self.direction*(progress+distances/self.radius)
        goals=self.center+self.radius*np.c_[np.cos(angles),np.sin(angles)]
        visible=np.ones(len(goals),dtype=bool)
        for obstacle in self.obstacles:
            visible&=segment_surface_distance(np.broadcast_to(state[:2],goals.shape),goals,obstacle)>=HULL_RADIUS+self.parameters['obstacle_leader']
        index=int(np.flatnonzero(visible)[0]) if visible.any() else 0
        return goals[index],distances[index],bool(visible[index])

    def _joint_goal(self,state,progress,offsets=(0.,),allow_detour=True):
        """Rigid pose goals, with bounded local offsets at blocked encounters.

        Check labelled members throughout a straight-centre/rotating connection.
        It is guidance only: the DWA velocity rollout still owns the executed
        prefix, its acceleration, braking and course checks. Original-circle
        goals have priority; temporary offsets never change the original curve.
        A sampled straight
        connection is not a proof of dynamic reachability from current velocity.
        """
        p=self.parameters
        maximum=min(p['goal_max_factor']*p['lookahead'],(np.pi-.05)*self.radius)
        distances=np.linspace(p['lookahead'],maximum,p['goal_samples'])
        target_progress=np.repeat(progress+distances/self.radius,len(offsets))
        distances=np.repeat(distances,len(offsets));normal_offset=np.tile(offsets,p['goal_samples'])
        target_progress=np.minimum(target_progress,2*np.pi)
        return_phase=2*np.pi-p['rejoin_tail_arc']/self.radius
        if progress>=2*np.pi*p['rejoin_search_start'] and progress<return_phase-.02:
            target_progress=np.r_[target_progress,np.full(len(offsets),return_phase)]
            normal_offset=np.r_[normal_offset,offsets]
        distances=(target_progress-progress)*self.radius
        theta=self.initial_angle+self.direction*target_progress
        goals=self.center+(self.radius-normal_offset)[:,None]*np.c_[np.cos(theta),np.sin(theta)]
        grid=np.r_[np.linspace(-np.pi,np.pi,p['goal_angle_samples']),np.arctan2(np.sin(state[3]),np.cos(state[3]))]
        phi=np.broadcast_to(grid,(len(goals),len(grid))).copy()
        phi=np.c_[phi,self.direction*target_progress]
        if self.single_vessel:phi=np.zeros((len(goals),1))
        phi+=2*np.pi*np.round((state[3]-phi)/(2*np.pi))
        if p.get('consistent_rotation',False):phi=np.c_[phi,np.full(len(phi),self.direction*2*np.pi)]
        centres=np.broadcast_to(goals[:,None,:],phi.shape+(2,))
        end_states=np.concatenate((centres,np.zeros(phi.shape+(1,)),phi[...,None]),axis=-1)
        end_points=rigid_points(end_states,self.relative)
        wall_margin=self._margin(target_progress%(2*np.pi))
        slack=hull_wall_clearance(end_points)-wall_margin[:,None,None]
        required=HULL_RADIUS+np.r_[p['obstacle_leader'],np.full(len(self.relative)-1,p['obstacle_member'])]
        for obstacle in self.obstacles:slack=np.minimum(slack,surface_distance(end_points,obstacle)-required)
        safe=slack.min(axis=-1)>=-1e-8
        if p.get('consistent_rotation',False):
            safe&=(self.direction*(phi-state[3])>=-1e-8)&(self.direction*phi<=2*np.pi+1e-8)&(self.direction*phi>=-1e-8)
        rows,cols=np.nonzero(safe)
        info=dict(endpoint_safe=int(safe.sum()),connected=0,selection='none')
        if not len(rows):
            if allow_detour:
                detour=self._joint_goal(state,progress,p['goal_local_offsets'],False)
                if detour[2]:return detour
            goal,distance,_=self._local_goal(state,progress)
            return goal,distance,False,float(state[3]),info
        end=end_states[rows,cols]
        tau=np.linspace(0.,1.,p['goal_connection_stations'])
        connection=state[None,None,:]+tau[None,:,None]*(end[:,None,:]-state[None,None,:])
        points=rigid_points(connection,self.relative)
        angles=np.arctan2(connection[...,1]-self.center[1],connection[...,0]-self.center[0])
        guide=progress+self.direction*np.arctan2(np.sin(angles-angles[:,:1]),np.cos(angles-angles[:,:1]))
        clear=hull_wall_clearance(points)-self._margin(guide%(2*np.pi))[...,None]
        allowed=np.all(clear>=-1e-8,axis=(1,2))&(np.diff(guide,axis=1).min(axis=1)>=-1e-8)
        # The centre is linear. Only rotating offsets depart from each chord.
        turn=(end[:,3]-state[3])/(len(tau)-1)
        error=turn[:,None,None]**2*np.linalg.norm(self.relative,axis=1)[None,None,:]/8+1e-6
        for obstacle in self.obstacles:
            lower=segment_surface_distance(points[:,:-1],points[:,1:],obstacle)-error
            allowed&=np.all(lower>=required,axis=(1,2))
            clear=np.minimum(clear,surface_distance(points,obstacle)-required)
        info['connected']=int(allowed.sum())
        available=np.flatnonzero(allowed)
        if not len(available):
            if allow_detour:
                detour=self._joint_goal(state,progress,p['goal_local_offsets'],False)
                if detour[2]:return detour
            # Safe endpoint only; do not falsely claim a straight connection.
            available=np.arange(len(rows));info['selection']='endpoint_only'
            clearance=slack[rows,cols].min(axis=-1)
        else:
            info['selection']='joint_connection'
            clearance=.5*clear[:,-1].min(axis=-1)+.5*clear[:,1:].min(axis=-1).mean(axis=-1)
            terminal_phi=self.direction*2*np.pi if p.get('consistent_rotation',False) else round(state[3]/(2*np.pi))*2*np.pi
            recovering=available[(abs(target_progress[rows[available]]-return_phase)<1e-8)&(abs(end[available,3]-terminal_phi)<1e-8)&(abs(normal_offset[rows[available]])<1e-8)]
            if len(recovering):available=recovering;info['selection']='rejoin_goal'
        labelled=end[:,3]-self.direction*2*np.pi if p.get('consistent_rotation',False) else np.arctan2(np.sin(end[:,3]),np.cos(end[:,3]))
        z=np.clip((target_progress[rows]/(2*np.pi)-p['return_start'])/(p['return_end']-p['return_start']),0.,1.)
        returning=10*z**3-15*z**4+6*z**5
        rank=.01*(end[:,3]-state[3])**2-.5*clearance+.1*returning*labelled**2
        rank+=3.*normal_offset[rows]**2
        rank+=.2*(distances[rows]-p['lookahead'])**2
        if info['selection']=='endpoint_only':rank+=distances[rows]
        pick=available[np.argmin(rank[available])]
        info['normal_offset_m']=float(normal_offset[rows[pick]])
        return end[pick,:2],distances[rows[pick]],bool(allowed[pick]),float(end[pick,3]),info

    def _safe_rollouts(self, points, velocities, guide,integration_dt=None):
        """Sampled walls; exact chords/bound; return spare obstacle-margin slack."""
        wall = hull_wall_clearance(points)
        valid = np.all(wall >= self._margin(guide)[..., None]-1e-8, axis=(1, 2))
        gaps = np.full(len(points), 10.)
        member_radius = np.linalg.norm(self.relative, axis=1)
        dt = self.parameters['rollout_dt'] if integration_dt is None else integration_dt
        maximum = np.maximum(abs(velocities[:, :-1]),abs(velocities[:, 1:]))
        acceleration = abs(np.diff(velocities,axis=1))/dt
        # |p_i''| <= |v'|+|v*w|+|Omega'|*r+Omega^2*r.
        bound = (acceleration[...,0]+maximum[...,0]*maximum[...,1])[...,None]
        bound = bound+(acceleration[...,2]+maximum[...,2]**2)[...,None]*member_radius
        error = bound*dt**2/8+1e-6
        required = HULL_RADIUS+np.r_[self.parameters['obstacle_leader'], np.full(points.shape[2]-1, self.parameters['obstacle_member'])]
        for obstacle in self.obstacles:
            lower = segment_surface_distance(points[:, :-1],points[:, 1:],obstacle)-error
            valid &= np.all(lower >= required, axis=(1, 2))
            gaps = np.minimum(gaps, (lower-required).min(axis=(1, 2)))
        return valid, gaps

    def _join(self, state, previous, progress,target_progress=2*np.pi,length_scale=1.,end_phi=None,orientation_fraction=1.):
        def reject(reason,**details):
            self.last_join_failure=dict(reason=reason,**details)
            return None
        self.last_join_failure=None
        if target_progress<=progress+1e-5:return reject('non_forward_target')
        tangent = np.array([np.cos(state[2]), np.sin(state[2])])
        target_angle=self.initial_angle+self.direction*target_progress
        target = self.center+self.radius*np.array([np.cos(target_angle), np.sin(target_angle)])
        remaining=max((target_progress-progress)*self.radius,float(np.linalg.norm(target-state[:2])))*length_scale
        if remaining<.02:return reject('too_short')
        end_tangent = np.array([np.cos(target_angle+self.direction*np.pi/2), np.sin(target_angle+self.direction*np.pi/2)])
        curvature = previous[1]/max(previous[0], .01)
        end_curvature = self.direction/self.radius
        path = BPoly.from_derivatives([0., remaining], [[state[:2], tangent, curvature*np.array([-tangent[1], tangent[0]])],
            [target, end_tangent, end_curvature*np.array([-end_tangent[1], end_tangent[0]])]])
        phi_end = round(state[3]/(2*np.pi))*2*np.pi if end_phi is None else end_phi
        # Restore orientation over the connection AND the original-circle tail.
        # Forcing it all into the short radial connection produced curvature
        # spikes even though the remaining original arc was available.
        tail_length=(2*np.pi-target_progress)*self.radius
        total_length=remaining+tail_length
        fade_length=total_length*orientation_fraction
        rotation = BPoly.from_derivatives([0., fade_length], [[state[3], previous[2]/max(previous[0], .01), 0.], [phi_end, 0., 0.]])
        first=np.linspace(0.,remaining,max(50,int(remaining/.003)))
        grid=first;pos=path(first);derivative_leader=path(first,1)
        guide=progress+(target_progress-progress)*first/remaining
        if tail_length>1e-8:
            second=np.linspace(remaining,total_length,max(30,int(tail_length/.003)))[1:]
            phases=target_progress+(second-remaining)/self.radius
            theta=self.initial_angle+self.direction*phases
            pos=np.r_[pos,self.center+self.radius*np.c_[np.cos(theta),np.sin(theta)]]
            derivative_leader=np.r_[derivative_leader,np.c_[np.cos(theta+self.direction*np.pi/2),np.sin(theta+self.direction*np.pi/2)]]
            grid=np.r_[first,second];guide=np.r_[guide,phases]
        phi = rotation(np.minimum(grid,fade_length))
        points = rigid_points(np.c_[pos, np.zeros(len(grid)), phi], self.relative)
        wall_slack=float((hull_wall_clearance(points)-self._margin(guide)[:,None]).min())
        if wall_slack < -1e-8:return reject('wall',slack_m=wall_slack)
        for obstacle in self.obstacles:
            slack=float((surface_distance(points,obstacle)-HULL_RADIUS-np.r_[.0505,np.full(len(self.relative)-1,.0405)]).min())
            if slack<0.:return reject('obstacle',slack_m=slack)
        derivative = np.gradient(points, grid, axis=0);second = np.gradient(derivative, grid, axis=0)
        rates = np.linalg.norm(derivative, axis=-1)
        curvature = abs(derivative[..., 0]*second[..., 1]-derivative[..., 1]*second[..., 0])/np.maximum(rates, 1e-8)**3
        if rates.min() < .3 or curvature.max() > 10.:return reject('kinematic',minimum_rate=float(rates.min()),max_curvature=float(curvature.max()))
        original_tangent = np.c_[np.cos(self.initial_angle+self.direction*guide+ self.direction*np.pi/2), np.sin(self.initial_angle+self.direction*guide+self.direction*np.pi/2)]
        if np.any(np.sum(derivative_leader*original_tangent, axis=1) <= 0.):return reject('reversed_progress')
        return pos, phi

    def _fail(self, message, iteration, progress, state, previous, states):
        raise DWAPlanningError(message, dict(update=iteration,progress=progress/(2*np.pi),state=state.tolist(),
            velocity=previous.tolist(),path=np.asarray(states).tolist(),parameters=self.parameters,
            braking_candidates_checked=self.braking_candidates_checked,search_trace=self.search_trace[-30:],
            candidate_counts=getattr(self,'last_candidate_counts',None),integration_steps=self.integration_steps))

    def point(self, phase, nominal, leader_nominal):
        p = self.start+(phase-self.start)%(self.end-self.start)
        arc = (p-self.start)/(self.end-self.start)*self.length
        phi = float(self.rotation(arc))+2*np.pi*self.angle_winding*arc/self.length
        phi -= self.direction*2*np.pi*(p-self.start)/(self.end-self.start)
        c, s = np.cos(phi), np.sin(phi);rel = np.asarray(nominal)-leader_nominal
        return self.path(arc)+[c*rel[0]-s*rel[1], s*rel[0]+c*rel[1]]

    def nominal_phase(self, phase):
        p = (phase-self.start)/(self.end-self.start)
        arc = np.clip(p, 0., 1.)*self.length
        point = self.path(arc);angle = np.arctan2(point[..., 1]-self.center[1], point[..., 0]-self.center[0])
        progress = np.mod(self.direction*(angle-self.initial_angle),2*np.pi)
        progress = np.where((p<=1e-10)&(progress>np.pi),0.,progress)
        progress = np.where((p>=1.-1e-10)&(progress<np.pi),2*np.pi,progress)
        return self.start+progress/(2*np.pi)*(self.end-self.start)


# ======================================================================
# LCCO
# ======================================================================
"""LCCO: local normal-corridor optimization, smooth rolling joins and worker."""
import math
import time
import sys
import json
import pickle
import tempfile
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from scipy.interpolate import BPoly,CubicSpline
from scipy.optimize import minimize,lsq_linear
from PySide6.QtCore import QCoreApplication,QObject,QProcess,QProcessEnvironment
from PoolSafety import HULL_RADIUS,hull_wall_clearance,live_obstacle_margin

# LCCO基础参数
CORRIDOR_PARAMETERS=dict(planner='local_normal_corridor',horizon_m=2.4,stations=121,
    optimizer_maxiter=300,planning_clearance_m=.06,execution_clearance_m=.05,
    preferred_wall_clearance_m=.04,interpolation_reserve_m=.003,
    replan_remaining_m=1.25,preserved_prefix_m=.35,blend_lengths_m=(.30,.45,.60),
    grid_steps_m=(.005,.0025),initial_transition_m=.60,wall_cost_weight=.003,
    forward_floors=(.2,.1),max_reference_curvature=6.,optimization_curvature=5.5,minimum_curve_rate=.25,
    sample_spacing_m=.004,retry_travel_m=.10,speed_cap_mps=.20,
    yaw_rate_cap_rps=.35,acceleration_cap_mps2=.30,speed_lookahead_m=.40,
    smoothing_solver='bounded_lsq',cartesian_smoothing=True,initial_offset='continuous_command',
    restore_window_endpoint=False,geometry_execution='persistent_background_process',worker_timeout_s=15.,
    speed_reserve_policy='two_max_speed_steps',prefer_outer_turns=False,outer_preference_weight=1.)

LIVE_LCCO_BUILD='20261121-lcco010-turn006-measured-curve'
LIVE_LCCO_EIGHT_BUILD='20261121-lcco-eight010-turn006-measured-curve'

# 当前在线LCCO入口与分轨迹参数
class OnlineLCCO(OnlineReferenceAdapter):
    def __init__(self,phases,source,kind,algorithm,wall_clearance,closed=True):
        if algorithm!='corridor':raise ValueError('未知在线局部算法')
        super().__init__(phases,source,closed=closed,wall_clearance=wall_clearance)
        self.configure_curve(kind)
        self.algorithm=algorithm;self.kind=kind;self.planning_updates=0
        self.algorithm_parameters=dict(CORRIDOR_PARAMETERS,formation_variables=0)
        if kind=='椭圆':self.algorithm_parameters['speed_reserve_policy']='one_step_travel_bound'
        if kind=='8字形':
            self.algorithm_parameters.update(optimization_curvature=8.,max_reference_curvature=10.,
                prefer_outer_turns=True,outer_preference_weight=1.)

    def initialize_live(self,state):
        if self.kind not in ('椭圆','8字形'):raise ValueError('实船LCCO当前接入椭圆和8字形')
        state=np.asarray(state,dtype=float)
        if state.shape!=(6,) or not np.isfinite(state).all():raise ValueError('实船LCCO初始状态无效')
        self.close()
        if hasattr(self,'_corridor_planner'):del self._corridor_planner
        points=self.source[:-1] if self.closed else self.source
        distance=np.linalg.norm(points-state[3:5],axis=1)
        candidates=np.flatnonzero(distance<=distance.min()+.001)
        tangent=self.spline(self.arc[candidates],1);angles=np.arctan2(tangent[:,1],tangent[:,0])
        errors=abs(np.arctan2(np.sin(angles-state[5]),np.cos(angles-state[5])))
        self.station=self.reference_station=float(self.arc[candidates[np.argmin(errors)]])
        self.reference_speed=0.
        margin=live_obstacle_margin('corridor',self.kind)
        self.parameters['obstacle_margin_m']=margin
        self.live_execution_parameters=dict(runtime_build=LIVE_LCCO_BUILD if self.kind=='椭圆' else LIVE_LCCO_EIGHT_BUILD,cruise_speed_mps=.10,
            maneuver_speed_mps=.06,enter_angle_rad=math.pi/3,exit_angle_rad=math.pi/9,
            navigation_lead_cap_m=.10,curve_lookahead_m=.15,maximum_cross_track_m=.20,
            yaw_rate_cap_rps=.35,acceleration_mps2=.25,yaw_acceleration_rps2=.15,
            alignment_motion=dict(translation_enter_mps=.06,translation_exit_mps=.04,
                maximum_pwm_difference=300.,yaw_rate_cap_rps=.35,
                low_speed_maximum_pwm_difference=500.,yaw_response_min_rps=.15,difference_slew_pwm_per_s=100.))
        self.algorithm_parameters.update(live_execution=True,execution_clearance_m=margin,
            planning_clearance_m=max(margin+.01,.0472),speed_cap_mps=.10,
            optimization_curvature=8.,max_reference_curvature=10.,
            prefer_outer_turns=True,speed_reserve_policy='one_step_travel_bound',
            live_obstacle_margin_m=margin,live_execution_parameters=dict(self.live_execution_parameters))
        self._live_hardware_active=True;self._live_alignment_active=False
        self._live_forward_turn_active=False;self._live_forward_only_active=False
        self._live_translation_braking=False;self._live_reference_pending=True
        self._live_curve_station=0.;self._live_goal=None;self._live_reset_pending=False
        self.command_position=state[3:5].copy();self.command_heading=float(state[5]);self.command_speed=0.
        self._live_plan_origin=state[3:5].copy()
        delta=self.point(self.station+.15)-state[3:5]
        self._live_plan_heading=math.atan2(delta[1],delta[0])

    def project_live(self,position,previous):
        original=self.parameters
        self.parameters=dict(original,projection_search_ahead_m=original['projection_ahead_m'])
        try:return super().project(position,previous)
        finally:self.parameters=original

    def _live_path_safe(self,points,obstacles):
        points=np.asarray(points)
        return bool(np.isfinite(points).all() and hull_wall_clearance(points).min()>=self.parameters['wall_clearance_m']-1e-8
            and all(segment_surface_distance(points[:-1],points[1:],o).min()>=
                    HULL_RADIUS+self.parameters['obstacle_margin_m']-1e-8 for o in obstacles))

    def _live_brake_preview(self,state,obstacles,count,dt):
        cfg=self.live_execution_parameters
        duration=max(count*dt,abs(state[0])/cfg['acceleration_mps2'],abs(state[2])/cfg['yaw_acceleration_rps2'])
        steps=max(count,int(math.ceil(duration/dt)));rows=np.zeros((steps+1,6));rows[0]=state
        for j in range(steps):
            t=(j+1)*dt;u=np.sign(state[0])*max(0.,abs(state[0])-t*cfg['acceleration_mps2'])
            r=np.sign(state[2])*max(0.,abs(state[2])-t*cfg['yaw_acceleration_rps2'])
            average=(rows[j,[0,2]]+[u,r])/2;middle=rows[j,5]+average[1]*dt/2
            rows[j+1]=[u,0.,r,rows[j,3]+dt*average[0]*math.cos(middle),
                rows[j,4]+dt*average[0]*math.sin(middle),rows[j,5]+dt*average[1]]
        if not self._live_path_safe(rows[:,3:5],obstacles):raise ValueError('实船LCCO制动扫掠净空不足，已停止')
        return rows[:count+1]

    def preview_live(self,state,obstacles,count,dt,desired_speed):
        begin=time.perf_counter();state=np.asarray(state,dtype=float)
        if state.shape!=(6,) or not np.isfinite(state).all() or not 1<=count<=30 or dt<=0:raise ValueError('实船LCCO预览输入无效')
        cfg=self.live_execution_parameters;previous_station=self.station
        self.station=self.project_live(state[3:5],previous_station)
        if self._live_reset_pending:
            self._corridor_planner.close();del self._corridor_planner
            self._live_curve_station=0.;self._live_reset_pending=False
            self._live_plan_origin=state[3:5].copy()
            delta=self.point(self.station+.15)-state[3:5];self._live_plan_heading=math.atan2(delta[1],delta[0])
        if not hasattr(self,'_corridor_planner'):self._corridor_planner=OnlineCorridorReference(self,self.algorithm_parameters)
        planner=self._corridor_planner
        adopted=False
        if planner.curve is None:
            adopted=planner._take_plan(self._live_plan_origin,self._live_plan_heading,obstacles)
        else:
            planner.station=self._live_curve_station
            origin=planner.curve(planner.station);angle=math.atan2(*planner.curve(planner.station,1)[::-1])
            adopted=planner._take_plan(origin,angle,obstacles)
            if adopted:self._live_curve_station=planner.station
        if planner.curve is None:
            if planner._worker is None or not planner._worker.pending:
                planner._request_plan(self._live_plan_origin,self._live_plan_heading,obstacles)
            self._live_reference_pending=True;self._live_goal=None
            rows=np.tile(np.r_[0.,0.,0.,state[3:]],(count+1,1))
            meta=dict(initial_reference_pending=True,background_planning=True)
        else:
            lo=self._live_curve_station;hi=min(planner.length,lo+.45)
            grid=np.linspace(lo,hi,max(3,int(math.ceil((hi-lo)/.002))+1))
            positions=planner.curve(grid);q=float(grid[np.argmin(np.linalg.norm(positions-state[3:5],axis=1))])
            error=float(np.linalg.norm(planner.curve(q)-state[3:5]))
            if error>cfg['maximum_cross_track_m']:
                self._live_reset_pending=True;self._live_reference_pending=True;self._live_goal=None
                rows=np.tile(np.r_[0.,0.,0.,state[3:]],(count+1,1));meta=dict(replan_from_measured_pose=True,cross_track_m=error)
            else:
                self._live_reference_pending=False;self._live_curve_station=q;planner.station=q
                pose=planner.curve(q);direction=math.atan2(*planner.curve(q,1)[::-1])
                near=any(float(surface_distance(state[3:5],o))-HULL_RADIUS<.45 for o in obstacles)
                k=float(np.max(abs(curvature(planner.curve,np.linspace(q,min(q+.45,planner.length),25)))))
                self._live_speed_limit=min(max(0.,desired_speed),cfg['cruise_speed_mps'],cfg['yaw_rate_cap_rps']/max(k,1e-8))
                if near or k>.35/.10:self._live_speed_limit=min(self._live_speed_limit,cfg['maneuver_speed_mps'])
                rows,meta=planner.preview(pose,direction,min(max(0.,state[0]),self._live_speed_limit),obstacles,count,dt,self._live_speed_limit)
                self._live_curve_station=planner.station=q  # Actual projection owns progress, not preview travel.
                mapped=float(np.interp(q,planner.source_arc,planner.source_stations))
                self.station=max(previous_station,min(previous_station+self.parameters['projection_ahead_m'],mapped))
                self._live_goal=None
                for lead in (.15,.12,.10,.06,.03):
                    goal=planner.curve(min(q+lead,planner.length))
                    if np.linalg.norm(goal-state[3:5])>1e-4 and self._live_path_safe([state[3:5],goal],obstacles):
                        self._live_goal=np.asarray(goal);break
                if self._live_goal is None:self._live_reset_pending=self._live_reference_pending=True
                meta['replanned']=bool(adopted or meta.get('replanned'))
                meta.update(local_measured_station_m=q,local_cross_track_m=error,live_speed_limit_mps=self._live_speed_limit,
                    goal=None if self._live_goal is None else self._live_goal.tolist())
        speed=float(np.linalg.norm(state[:2]));limit=getattr(self,'_live_speed_limit',cfg['maneuver_speed_mps'])
        heading=None if self._live_goal is None else math.atan2(*(self._live_goal-state[3:5])[::-1])
        error=0. if heading is None else math.atan2(math.sin(heading-state[5]),math.cos(heading-state[5]))
        threshold=cfg['exit_angle_rad'] if self._live_alignment_active or speed<=.04 else cfg['enter_angle_rad']
        align=heading is not None and abs(error)>threshold
        speed_threshold=.04 if self._live_translation_braking else .06
        self._live_translation_braking=bool(speed>speed_threshold and
            (self._live_translation_braking or self._live_reference_pending or align or state[0]>limit+.025 or self._live_goal is None))
        self._live_rate_braking=bool(abs(state[2])>cfg['yaw_rate_cap_rps'])
        if self._live_translation_braking or self._live_rate_braking:rows=self._live_brake_preview(state,obstacles,count,dt)
        if not self._live_path_safe(rows[:,3:5],obstacles):raise ValueError('实船LCCO参考净空不足，已停止')
        self._live_alignment_active=bool(align or self._live_rate_braking)
        self._live_forward_turn_active=False;self._live_forward_only_active=False
        self._live_braking_heading=float(rows[-1,5]);self.planning_updates+=1
        self.last=dict(meta,planner='local_normal_corridor',algorithm='corridor',reference_generation='online_local',
            offline_avoidance_route=False,source_station_m=self.station,source_phase=self.phase(self.station),
            compute_seconds=time.perf_counter()-begin,planning_updates=self.planning_updates,
            reference_anchor='measured_pose_projected_to_checked_LCCO_curve',live_curve=self.kind,
            live_reference_pending=self._live_reference_pending,live_translation_braking=self._live_translation_braking)
        self.command_position=rows[1,3:5].copy();self.command_heading=float(rows[1,5]);self.command_speed=float(rows[1,0])
        self.corridor_curve=planner.curve;self.corridor_length=planner.length
        self.corridor_station=planner.station;self.corridor_meta=dict(meta)
        return rows

    def live_tracking_targets(self,state,obstacles,count,dt,desired_speed):
        state=np.asarray(state);cfg=self.live_execution_parameters
        self._live_forward_turn_active=False;self._live_forward_only_active=False
        if self._live_translation_braking:
            c,s=math.cos(state[5]),math.sin(state[5]);v=np.array([state[0]*c-state[1]*s,state[0]*s+state[1]*c])
            target=state[3:5]-v*min(count*dt,.15/max(float(np.linalg.norm(v)),1e-12))
            if not self._live_path_safe([state[3:5],target],obstacles):target=state[3:5].copy()
            mode='active_translation_braking';heading=self._live_braking_heading;alignment=False
        elif self._live_reference_pending or self._live_goal is None:
            mode='waiting_for_checked_LCCO_curve';heading=None;alignment=False;target=None
        else:
            heading=math.atan2(*(self._live_goal-state[3:5])[::-1])-float(np.clip(state[2]*count*dt,-.35,.35))
            heading=math.atan2(math.sin(heading),math.cos(heading));alignment=self._live_alignment_active
            delta=self._live_goal-state[3:5];length=float(np.linalg.norm(delta))
            target=None if alignment else state[3:5]+delta*min(1.,min(desired_speed*count*dt,cfg['navigation_lead_cap_m'])/max(length,1e-12))
            mode='heading_alignment' if alignment else 'checked_LCCO_curve_tracking'
            self._live_forward_turn_active=self._live_forward_only_active=not alignment and target is not None
        self.last.update(live_execution_mode=mode,live_heading_target_rad=heading,live_heading_alignment_active=alignment,
            live_forward_turn_active=self._live_forward_turn_active,live_position_target=None if target is None else target.tolist())
        return heading,alignment,target

    def _corridor_preview(self, pose, heading, speed, obstacles, count, dt, desired_speed):
        if not self.closed and self.length-self.station<.02:
            rows=np.tile(np.r_[0.,0.,0.,pose,heading],(count+1,1))
            return rows,dict(planner='local_normal_corridor',terminal_hold=True,replanned=False)
        if not hasattr(self,'_corridor_planner'):
            self._corridor_planner=OnlineCorridorReference(self,self.algorithm_parameters)
        rows,meta=self._corridor_planner.preview(pose,heading,speed,obstacles,count,dt,desired_speed)
        self.corridor_curve=self._corridor_planner.curve
        self.corridor_length=self._corridor_planner.length;self.corridor_station=self._corridor_planner.station
        self.corridor_meta=meta
        return rows,meta

    def close(self):
        if hasattr(self,'_corridor_planner'):self._corridor_planner.close()

# 滚动局部规划、接续与参考生成
class OnlineCorridorReference:
    def __init__(self,source,parameters=None):
        self.source=source;self.parameters=dict(CORRIDOR_PARAMETERS if parameters is None else parameters)
        p=self.parameters;nominal_wall=float(hull_wall_clearance(source.source).min())
        self.wall_margin=max(source.parameters['wall_clearance_m'],min(p['preferred_wall_clearance_m'],nominal_wall))
        self.curve=None;self.length=0.;self.station=0.;self.source_arc=None;self.source_stations=None
        self.retry_after=0.;self.last_replan_error=None;self.meta={};self.plan_count=0
        self._worker=None;self._pending_snapshot=None;self.stale_results=0
        self.last_dynamic_trigger=False;self.last_dynamic_brake=False
        self.last_dynamic_evasion=False;self.last_evasion_offset=None

    def close(self):
        if self._worker is not None:self._worker.close()
        self._worker=None;self._pending_snapshot=None

    @staticmethod
    def _obstacle_signature(obstacles):
        return tuple((tuple(np.asarray(o.position,dtype=float)),getattr(o,'radius',None),
            getattr(o,'width',None),getattr(o,'height',None),getattr(o,'angle',None)) for o in obstacles)

    def _dynamic_trigger(self,pose,heading,speed,contacts):
        """True when the adopted curve needs a replan before the 1 s gate fails.

        The trigger looks three seconds ahead with an extra buffer; the 5 s
        planning window then has time to move the corridor to the give-way side.
        """
        if self.curve is None or not contacts:return False
        horizon=3.;speed=max(speed,.03)
        length=max(0.,min(self.length-self.station,horizon*speed))
        if length<.05:return False
        q=np.linspace(self.station,self.station+length,max(3,int(math.ceil(length/.01))+1))
        points=self.curve(q);times=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]/speed
        tangent=self.curve(q,1);headings=np.arctan2(tangent[:,1],tangent[:,0])
        velocity=speed*np.array([math.cos(heading),math.sin(heading)])
        return not check_paths(points,times,pose,velocity,heading,contacts,
            float(getattr(self.source,'dynamic_now',0.)),
            self.source.parameters['obstacle_margin_m']+.05,headings,enforce_rules=False)[0]

    def _rows_dynamic_safe(self,rows,pose,heading,speed,contacts,dt):
        """Same clearance contract as the shared adapter gate, with 2 cm reserve."""
        times=np.arange(len(rows))*dt
        velocity=float(speed)*np.array([math.cos(heading),math.sin(heading)])
        return bool(check_paths(rows[:,3:5],times,pose,velocity,heading,contacts,
            float(getattr(self.source,'dynamic_now',0.)),
            self.source.parameters['obstacle_margin_m']+.02,rows[:,5],enforce_rules=False)[0])

    def _braking_rows(self,heading,speed,count,dt):
        """Decelerate along the adopted curve instead of driving into a contact."""
        p=self.parameters;progress=self.station;velocity=max(0.,float(speed));angle=float(heading)
        rows=[]
        for i in range(count+1):
            direction=math.atan2(self.curve(progress,1)[1],self.curve(progress,1)[0])
            angle+=math.atan2(math.sin(direction-angle),math.cos(direction-angle))
            rows.append([velocity,0.,0.,*self.curve(progress),angle])
            if i==count:break
            next_velocity=max(0.,velocity-p['acceleration_cap_mps2']*dt)
            rate=float(np.linalg.norm(self.curve(progress,1)))
            progress=min(progress+dt*(velocity+next_velocity)/2/max(rate,1e-8),max(0.,self.length-1e-6))
            velocity=next_velocity
        return np.asarray(rows)

    def _normal(self,station):
        d=np.asarray(self.curve(station,1),dtype=float)
        n=np.array([-d[1],d[0]])
        return n/max(float(np.linalg.norm(n)),1e-9)

    def _evasion_rows(self,pose,heading,speed,contacts,count,dt):
        """Bounded lateral escape on the original curve when braking is unsafe.

        This is the same lateral-offset family the corridor uses; it only moves
        to the free side slowly enough for the NMPC to follow.
        """
        now=float(getattr(self.source,'dynamic_now',0.))
        nearest=min(contacts,key=lambda c:float(np.linalg.norm(c.position_at(now)-pose)))
        centre=nearest.position_at(now)
        preferred=1. if float(np.dot(centre-pose,self._normal(self.station)))<0 else -1.
        for offset in sorted((.15,-.15,.25,-.25,.35,-.35),key=lambda o:o*preferred<0):
            velocity=min(.12,max(.05,float(speed)+.05));progress=self.station;angle=float(heading);rows=[]
            for i in range(count+1):
                travel=max(0.,progress-self.station);ramp=min(1.,travel/.08)
                blend=ramp*ramp*(3-2*ramp)
                base=np.asarray(self.curve(progress));point=base+offset*blend*self._normal(progress)
                tangent=np.asarray(self.curve(progress,1))
                direction=math.atan2(tangent[1],tangent[0])
                angle+=math.atan2(math.sin(direction-angle),math.cos(direction-angle))
                rows.append([velocity,0.,0.,*point,angle])
                if i==count:break
                progress=min(progress+velocity*dt/max(float(np.linalg.norm(tangent)),1e-8),
                             max(0.,self.length-1e-6))
            rows=np.asarray(rows)
            if hull_wall_clearance(rows[:,3:5]).min()<self.wall_margin-1e-8:
                continue
            if self._rows_dynamic_safe(rows,pose,heading,speed,contacts,dt):
                self.last_evasion_offset=float(offset)
                return rows
        return None

    def _request_plan(self,pose,heading,obstacles):
        if self._worker is None:self._worker=CorridorWorker()
        source=self.source
        self.parameters['dynamic_contacts']=tuple(getattr(source,'dynamic_contacts',()))
        self.parameters['dynamic_now']=float(getattr(source,'dynamic_now',0.))
        payload=dict(source={name:getattr(source,name) for name in
            ('source','spline','parameters','station','length','closed')},parameters=dict(self.parameters),
            state={name:getattr(self,name) for name in
                ('curve','length','station','source_arc','source_stations','plan_count')},
            pose=np.asarray(pose).copy(),heading=float(heading),obstacles=obstacles)
        end=min(self.length,self.station+self.parameters['preserved_prefix_m'])
        old_stations=np.linspace(self.station,end,max(2,int(math.ceil(max(0.,end-self.station)/self.parameters['sample_spacing_m']))+1))
        prefix_arc=(np.r_[0.,np.cumsum(np.linalg.norm(np.diff(self.curve(old_stations),axis=0),axis=1))]
                    if self.curve is not None else None)
        self._worker.submit(payload)
        self._pending_snapshot=dict(old_stations=old_stations,prefix_arc=prefix_arc,
            obstacle_signature=self._obstacle_signature(obstacles),initial=self.curve is None)

    def _dynamic_parameters(self):
        """Moving contacts need sharper local detours than the static corridor."""
        p=self.parameters
        if not p.get('dynamic_contacts'):return p
        return dict(p,optimization_curvature=max(p['optimization_curvature'],8.),
            max_reference_curvature=max(p['max_reference_curvature'],10.))

    def _take_plan(self,pose,heading,obstacles):
        if self._worker is None:return False
        if self._worker.pending and time.perf_counter()-self._worker.started_at>self.parameters['worker_timeout_s']:
            self.close();raise ValueError('后台局部规划超时；未执行未经检查的参考')
        result=self._worker.take_result()
        if result is None:return False
        snapshot=self._pending_snapshot;self._pending_snapshot=None
        if 'error' in result:
            self.last_replan_error=result['error'];self.retry_after=self.station+self.parameters['retry_travel_m']
            if self.curve is None:raise ValueError(self.last_replan_error)
            return False
        reason=None;new_station=0.;plan=result['plan']
        if snapshot is None or snapshot['obstacle_signature']!=self._obstacle_signature(obstacles):
            reason='障碍或任务已变更'
        elif not snapshot['initial']:
            old_stations=snapshot['old_stations']
            if self.station<old_stations[0]-1e-8 or self.station>old_stations[-1]-1e-5:
                reason='已越过共同保留前缀'
            else:new_station=float(np.interp(self.station,old_stations,snapshot['prefix_arc']))
        if reason is None:
            curve=plan['curve'];direction=math.atan2(*curve(new_station,1)[::-1])
            contacts=getattr(self.source,'dynamic_contacts',())
            if contacts:
                q=np.linspace(new_station,plan['length'],max(2,int((plan['length']-new_station)/.01)+1))
                points=curve(q);speed=max(.03,self.parameters['speed_cap_mps'])
                times=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))/speed]
                keep=times<=DYNAMIC_LOOKAHEAD_S+1e-9
                if keep.sum()<2:keep[:2]=True
                tangent=curve(q,1);headings=np.arctan2(tangent[:,1],tangent[:,0])
                ego_velocity=speed*np.array([math.cos(heading),math.sin(heading)])
                if not check_paths(points[keep],times[keep],pose,ego_velocity,heading,contacts,
                        getattr(self.source,'dynamic_now',0.),self.source.parameters['obstacle_margin_m']+.02,
                        headings[keep],enforce_rules=False)[0]:
                    reason='动态障碍预计到达时刻净空或COLREGs不满足'
        if reason is None:
            curve=plan['curve'];direction=math.atan2(*curve(new_station,1)[::-1])
            live_initial=bool(self.parameters.get('live_execution') and snapshot['initial'])
            if (np.linalg.norm(curve(new_station)-pose)>1e-4
                    or (not live_initial and abs(math.atan2(math.sin(direction-heading),math.cos(direction-heading)))>1e-3)):
                reason='当前参考位置或航向不匹配'
            elif self.curve is not None and abs(float(curvature(curve,new_station)-curvature(self.curve,self.station)))>5e-3:
                reason='当前参考曲率不匹配'
        if reason is not None:
            self.stale_results+=1;self.last_replan_error='丢弃过期局部结果：'+reason
            self.retry_after=self.station
            return False
        for name,value in plan.items():setattr(self,name,value)
        # Keep the progress already made on the identical retained prefix.
        # Resetting this to zero would rewind/jump the reference on each reply.
        self.station=new_station;self.retry_after=0.;self.last_replan_error=None
        self.meta.update(geometry_compute_seconds=result['geometry_compute_seconds'],
            background_wall_seconds=result['worker_wall_seconds'],background_adopted_station_m=new_station)
        return True

    def _project(self,point,guess):
        lo=max(0.,guess-.20);hi=guess+.20
        if not self.source.closed:hi=min(hi,self.source.length)
        stations=np.linspace(lo,hi,161);base=self.source.point(stations)
        a=base[:-1];delta=np.diff(base,axis=0)
        fraction=np.clip(np.sum((point-a)*delta,axis=1)/np.maximum(np.sum(delta*delta,axis=1),1e-14),0.,1.)
        index=int(np.argmin(np.linalg.norm(point-a-fraction[:,None]*delta,axis=1)))
        return float(stations[index]+fraction[index]*(stations[index+1]-stations[index]))

    def _spline(self,points,first_derivative=None,last_derivative=None,first_second_derivative=None):
        distance=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
        keep=np.r_[True,np.diff(distance)>1e-7]
        if int(keep.sum())<4:raise ValueError('候选局部路径有效长度不足')
        boundary='not-a-knot' if first_derivative is None else (
            (1,first_derivative),(1,last_derivative) if last_derivative is not None else (2,np.zeros(2)))
        arc=distance[keep];selected=points[keep]
        curve=CubicSpline(arc,selected,axis=0,bc_type=boundary)
        if first_second_derivative is not None:
            velocity=curve(arc,1);acceleration=curve(arc,2)
            velocity[0]=first_derivative;acceleration[0]=first_second_derivative
            curve=BPoly.from_derivatives(arc,[[point,v,a] for point,v,a in zip(selected,velocity,acceleration)])
        return curve,arc,keep

    def _validate(self,curve,length,arc,source_stations,obstacles,initial_curvature):
        p=self._dynamic_parameters();n=max(121,int(math.ceil(length/p['sample_spacing_m']))+1)
        q=np.unique(np.r_[np.linspace(0.,length,n),arc,(arc[:-1]+arc[1:])/2])
        points=curve(q);v=curve(q,1);rate=np.linalg.norm(v,axis=1)
        if not np.isfinite(points).all() or rate.min()<p['minimum_curve_rate']:
            raise ValueError('候选局部接续存在近零切速')
        k=abs(curvature(curve,q));maximum=float(k.max())
        if maximum>p['max_reference_curvature']:
            raise ValueError(f"候选局部接续曲率过大：{maximum:.3f} > {p['max_reference_curvature']:.3f}m⁻¹")
        if abs(float(curvature(curve,0.))-initial_curvature)>1e-4:
            raise ValueError('候选局部接续初始曲率不连续')
        guide=np.interp(q,arc,source_stations);original=self.source.spline(guide,1)
        forward=np.sum(v*original,axis=1)/np.maximum(rate*np.linalg.norm(original,axis=1),1e-10)
        if forward.min()<=.02:raise ValueError('候选局部接续发生折返')
        spacing=float(np.linalg.norm(np.diff(points,axis=0),axis=1).max())
        interpolation_error=maximum*spacing**2/8+1e-6
        wall=float(hull_wall_clearance(points).min())-interpolation_error
        if wall<self.source.parameters['wall_clearance_m'] or wall<self.wall_margin-1e-4:
            raise ValueError('候选局部接续池壁净空不足')
        gap=min((float(segment_surface_distance(points[:-1],points[1:],o).min()-HULL_RADIUS-interpolation_error)
                 for o in obstacles),default=10.)
        if gap<p['execution_clearance_m']+p['interpolation_reserve_m']:
            raise ValueError('候选局部接续障碍净空不足')
        contacts=p.get('dynamic_contacts',())
        if contacts:
            times=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1)) /
                           max(.03,p['speed_cap_mps'])]
            keep=times<=DYNAMIC_LOOKAHEAD_S+1e-9
            if keep.sum()<2:keep[:2]=True
            heading=math.atan2(v[0,1],v[0,0]);headings=np.arctan2(v[:,1],v[:,0])
            velocity=p['speed_cap_mps']*np.array([math.cos(heading),math.sin(heading)])
            if not check_paths(points[keep],times[keep],points[0],velocity,heading,contacts,
                    p.get('dynamic_now',0.),p['execution_clearance_m']+.02,headings[keep],
                    enforce_rules=False)[0]:
                detail=path_diagnostics(points[keep],times[keep],points[0],velocity,heading,
                    contacts,p.get('dynamic_now',0.))
                closest=min(detail,key=lambda item:item['minimum_gap_m'])
                raise ValueError('候选局部曲线动态碰撞或COLREGs检查失败'
                    f"（{closest['obs_id']} 净空{closest['minimum_gap_m']:.3f}m）")
        return dict(max_curve_curvature_1pm=maximum,minimum_curve_rate=float(rate.min()),
                    minimum_forward_cosine=float(forward.min()),local_wall_gap_m=wall,local_obstacle_gap_m=gap)

    def _replan(self,pose,heading,obstacles):
        p=self._dynamic_parameters();old=self.curve
        if old is None:
            prefix=np.asarray([pose]);prefix_source=np.asarray([self.source.station])
            first=np.array([math.cos(heading),math.sin(heading)]);start_velocity=first;start_acceleration=np.zeros(2)
            start_curvature=0.;first_second=np.zeros(2);guess=self.source.station;join_pose=pose
        else:
            begin=self.station;end=min(self.length,begin+p['preserved_prefix_m'])
            q=np.linspace(begin,end,max(2,int(math.ceil((end-begin)/p['sample_spacing_m']))+1))
            prefix=old(q);prefix_source=np.interp(q,self.source_arc,self.source_stations)
            if np.linalg.norm(prefix[0]-pose)>1e-4:raise ValueError('候选保留路径与当前参考位置不一致')
            first=old(begin,1);first_second=old(begin,2);start_curvature=float(curvature(old,begin))
            start_velocity=old(end,1);start_acceleration=old(end,2)
            guess=float(prefix_source[-1]);join_pose=prefix[-1]
        anchor=self._project(join_pose,guess)
        if old is not None:anchor=max(float(prefix_source[-1]),anchor)
        source_end=anchor+p['horizon_m'] if self.source.closed else min(anchor+p['horizon_m'],self.source.length)
        if source_end-anchor<.10:raise ValueError('候选局部原轨迹剩余长度不足')
        stations=np.linspace(anchor,source_end,p['stations']);base=self.source.point(stations)
        tangent=self.source.spline(stations,1);tangent/=np.linalg.norm(tangent,axis=1,keepdims=True)
        normals=np.c_[-tangent[:,1],tangent[:,0]];offset=float((join_pose-base[0])@normals[0])
        failures=[]
        for grid_step in p['grid_steps_m']:
            try:
                route=NormalCorridorRoute(stations,base,normals,base[:,None],obstacles,closed=False,
                    dynamic_contacts=p.get('dynamic_contacts',()),dynamic_now=p.get('dynamic_now',0.),
                    arrival_speed=p['speed_cap_mps'],
                    initial_offset=offset,optimization_maxiter=p['optimizer_maxiter'],
                    obstacle_clearance=p['planning_clearance_m'],restore_endpoint=False,
                    grid_step=grid_step,smoothing_solver=p['smoothing_solver'],
                    initial_transition_m=p['initial_transition_m'],wall_clearance=self.wall_margin,
                    wall_cost_weight=p['wall_cost_weight'],forward_floors=p['forward_floors'],
                    cartesian_smoothing=p['cartesian_smoothing'],maximum_curvature=p['optimization_curvature'],
                    guide_spline=self.source.spline,prefer_outer_turns=p.get('prefer_outer_turns',False),
                    inward_penalty=p.get('outer_preference_weight',1.))
                check=np.linspace(anchor,source_end,max(401,int(math.ceil((source_end-anchor)/.006))+1))
                points=self.source.point(check)+np.asarray([route.translation(s) for s in check])
                raw,raw_arc,keep=self._spline(points);raw_source=check[keep];raw_length=float(raw_arc[-1])
                if old is None and p.get('live_execution'):
                    # The optimiser owns the initial navigation tangent.
                    # The measured bow aligns before translation, so forcing
                    # the nominal tangent here can cut the bottle envelope.
                    first=start_velocity=raw(0.,1)
            except ValueError as error:
                failures.append(str(error));continue
            for blend in p['blend_lengths_m']:
                try:
                    tail=min(blend,raw_length-.10)
                    if tail<=.02:raise ValueError('候选局部过渡长度不足')
                    endpoint=raw(tail);length=max(tail,float(np.linalg.norm(endpoint-join_pose)))
                    join=BPoly.from_derivatives([0.,length],[[join_pose,start_velocity,start_acceleration],
                                                              [endpoint,raw(tail,1),raw(tail,2)]])
                    blend_q=np.linspace(0.,length,max(4,int(math.ceil(length/p['sample_spacing_m']))+1))
                    tail_q=np.linspace(tail,raw_length,max(4,int(math.ceil((raw_length-tail)/p['sample_spacing_m']))+1))
                    candidate=np.r_[prefix[:-1],join(blend_q),raw(tail_q)[1:]]
                    mapped=np.r_[prefix_source[:-1],np.linspace(anchor,np.interp(tail,raw_arc,raw_source),len(blend_q)),
                                 np.interp(tail_q,raw_arc,raw_source)[1:]]
                    curve,arc,kept=self._spline(candidate,first,raw(raw_length,1),first_second);mapped=mapped[kept]
                    if np.diff(mapped).min()<-1e-5:raise ValueError('候选局部源进度发生倒退')
                    validation=self._validate(curve,float(arc[-1]),arc,mapped,obstacles,start_curvature)
                except ValueError as error:
                    failures.append(str(error));continue
                self.curve=curve;self.length=float(arc[-1]);self.station=0.
                self.source_arc=arc;self.source_stations=mapped;self.retry_after=0.;self.last_replan_error=None
                self.plan_count+=1
                self.meta=dict(optimizer_converged=bool(route.optimization_success),max_offset_m=route.max_offset,
                    optimization_curvature_1pm=p['optimization_curvature'],
                    curvature_optimization_iterations=route.curvature_optimization_iterations,
                    curvature_solver_reports=route.curvature_solver_reports,
                    linear_solver_report=route.linear_solver_report,
                    prefer_outer_turns=p.get('prefer_outer_turns',False),
                    planning_horizon_m=p['horizon_m'],retained_prefix_m=float(np.linalg.norm(np.diff(prefix,axis=0),axis=1).sum()),
                    blend_length_m=length,offset_grid_step_m=grid_step,local_window_checked=True,
                    reference_wall_clearance_m=self.wall_margin,local_plan_count=self.plan_count,**validation)
                return
        raise ValueError('候选局部平滑接续暂不可用：'+('；'.join(dict.fromkeys(failures[-3:])) or '未生成安全窗口'))

    def preview(self,pose,heading,speed,obstacles,count,dt,desired_speed):
        p=self.parameters;replanned=self._take_plan(pose,heading,obstacles)
        remaining=self.length-self.station
        pending=self._worker is not None and self._worker.pending
        contacts=getattr(self.source,'dynamic_contacts',())
        self.last_dynamic_trigger=False
        if (contacts and self.curve is not None and not pending and self.station>=self.retry_after
                and self._dynamic_trigger(pose,heading,speed,contacts)):
            self.last_dynamic_trigger=True
            try:self._request_plan(pose,heading,obstacles)
            except RuntimeError as error:raise ValueError(str(error)) from error
            pending=True
        if not pending and (self.curve is None or (remaining<p['replan_remaining_m'] and self.station>=self.retry_after)):
            try:self._request_plan(pose,heading,obstacles)
            except RuntimeError as error:raise ValueError(str(error)) from error
            pending=True
        if self.curve is None:
            if speed>.005:raise ValueError('初始局部参考尚未就绪且参考速度非零')
            rows=np.tile(np.r_[0.,0.,0.,pose,heading],(count+1,1))
            return rows,dict(planner='local_normal_corridor',initial_reference_pending=True,
                background_planning=True,replanned=False,geometry_execution=p['geometry_execution'])
        if remaining<max(.10,count*dt*max(speed,.03)) and (self.last_replan_error or pending):
            # Out of planned corridor while a new window is still computing:
            # brake on the spot instead of jumping, then try a bounded lateral
            # escape if the contact keeps closing.
            rows=None;mode=None
            brake=self._braking_rows(heading,speed,count,dt)
            if contacts and self._rows_dynamic_safe(brake,pose,heading,speed,contacts,dt):
                rows,mode=brake,'corridor_exhausted_brake'
            elif contacts:
                evasion=self._evasion_rows(pose,heading,speed,contacts,count,dt)
                if evasion is not None:rows,mode=evasion,'corridor_exhausted_evasion'
            if rows is not None:
                if not pending and self.station>=self.retry_after:
                    try:self._request_plan(pose,heading,obstacles)
                    except RuntimeError:pass
                return rows,dict(self.meta,planner='local_normal_corridor',horizon_m=p['horizon_m'],
                    replanned=replanned,geometry_execution=p['geometry_execution'],
                    background_planning=pending,stale_results=self.stale_results,
                    corridor_exhausted=True,corridor_exhausted_mode=mode,
                    last_local_replan_error=self.last_replan_error)
            raise ValueError(self.last_replan_error or '后台局部接续尚未就绪，已有安全参考不足；底层保护停止')
        curve=self.curve;progress=self.station;velocity=speed;angle=heading;rows=[];committed=progress
        for i in range(count+1):
            end=min(progress+p['speed_lookahead_m'],self.length)
            knots=self.source_arc[(self.source_arc>=progress)&(self.source_arc<=end)]
            ahead=np.unique(np.r_[np.linspace(progress,end,25),knots,(knots[:-1]+knots[1:])/2])
            rate=np.linalg.norm(curve(ahead,1),axis=1);k=curvature(curve,ahead)
            if abs(k[0]*velocity)>p['yaw_rate_cap_rps']+1e-5:raise ValueError('候选局部参考转速超限')
            direction=math.atan2(*curve(progress,1)[::-1]);angle+=math.atan2(math.sin(direction-angle),math.cos(direction-angle))
            rows.append([velocity,0.,float(k[0]*velocity),*curve(progress),angle])
            if i==count:break
            limits=np.minimum(min(max(0.,desired_speed),p['speed_cap_mps']),p['yaw_rate_cap_rps']/np.maximum(abs(k),1e-8))
            # Brake for actual distance to a bend instead of crawling for the
            # entire fixed lookahead because one future sample is highly curved.
            travel=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(curve(ahead),axis=0),axis=1))]
            reserve=2*p['speed_cap_mps']*dt
            if p.get('speed_reserve_policy')=='one_step_travel_bound':
                next_upper=max(velocity,min(p['speed_cap_mps'],max(0.,desired_speed),velocity+p['acceleration_cap_mps2']*dt))
                reserve=dt*(velocity+next_upper)/2+p['sample_spacing_m']
            distance=np.maximum(0.,travel-reserve)
            target=float(np.sqrt(limits**2+2*p['acceleration_cap_mps2']*distance).min())
            if not self.source.closed and self.source_stations[-1]>=self.source.length-1e-6:
                target=min(target,math.sqrt(2*p['acceleration_cap_mps2']*max(0.,self.length-progress)))
            next_velocity=float(np.clip(target,max(0.,velocity-p['acceleration_cap_mps2']*dt),velocity+p['acceleration_cap_mps2']*dt))
            progress=min(progress+dt*(velocity+next_velocity)/2/max(float(rate[0]),1e-8),self.length)
            velocity=next_velocity
            if i==0:committed=progress
        self.station=committed
        rows=np.asarray(rows)
        if contacts and not self._rows_dynamic_safe(rows,pose,heading,speed,contacts,dt):
            # The adopted corridor went stale for this contact. Brake along it,
            # then try a bounded lateral escape, and ask for a new window.
            brake=self._braking_rows(heading,speed,count,dt)
            self.last_dynamic_brake=False;self.last_dynamic_evasion=False
            if self._rows_dynamic_safe(brake,pose,heading,speed,contacts,dt):
                rows=brake;self.last_dynamic_brake=True
            else:
                evasion=self._evasion_rows(pose,heading,speed,contacts,count,dt)
                if evasion is None:
                    raise ValueError('动态障碍净空不足且沿原参考制动/侧向避让均不安全；未输出参考')
                rows=evasion;self.last_dynamic_evasion=True
            if not pending and self.station>=self.retry_after:
                try:self._request_plan(pose,heading,obstacles)
                except RuntimeError:pass
        else:
            self.last_dynamic_brake=False;self.last_dynamic_evasion=False
        return rows,dict(self.meta,planner='local_normal_corridor',horizon_m=p['horizon_m'],replanned=replanned,
            geometry_execution=p['geometry_execution'],background_planning=pending,stale_results=self.stale_results,
            dynamic_replan_trigger=self.last_dynamic_trigger,dynamic_brake=self.last_dynamic_brake,
            dynamic_evasion=self.last_dynamic_evasion,
            speed_reserve_policy=p.get('speed_reserve_policy','two_max_speed_steps'),
            continued_checked_local_reference=pending or self.last_replan_error is not None,
            last_local_replan_error=self.last_replan_error,local_remaining_m=self.length-self.station)

# 几何与优化基础工具
def curvature(curve,s):
    v=curve(s,1);a=curve(s,2)
    return (v[...,0]*a[...,1]-v[...,1]*a[...,0])/np.maximum(np.linalg.norm(v,axis=-1),1e-10)**3

class NormalCorridorRoute:
    def __init__(self,phases,base,normals,nominal,obstacles,closed=True,inward_penalty=3.,initial_offset=0.,
                 optimization_maxiter=2500,obstacle_clearance=.05,restore_endpoint=None,
                 grid_step=.01,smoothing_solver='lbfgs',initial_transition_m=0.,
                 wall_clearance=None,wall_cost_weight=0.,forward_floors=(.2,.001),
                 cartesian_smoothing=False,maximum_curvature=None,guide_spline=None,
                 prefer_outer_turns=False,dynamic_contacts=(),dynamic_now=0.,arrival_speed=.1):
        self.start,self.end=float(phases[0]),float(phases[-1]);self.closed=closed
        self.curvature_optimization_iterations=0
        self.curvature_solver_reports=[]
        self.linear_solver_report=None
        if not np.isfinite(grid_step) or not .001<=grid_step<=.02:raise ValueError('局部走廊网格步长无效')
        if smoothing_solver not in ('lbfgs','bounded_lsq'):raise ValueError('未知局部走廊平滑器')
        if cartesian_smoothing and smoothing_solver!='bounded_lsq':raise ValueError('几何平滑需要有界最小二乘')
        if maximum_curvature is not None and (not cartesian_smoothing or maximum_curvature<=0.):
            raise ValueError('曲率约束需要几何平滑和正曲率上限')
        if not forward_floors or any(not np.isfinite(x) or x<=0. for x in forward_floors):raise ValueError('局部走廊正向比例无效')
        grid=np.linspace(-.8,.8,int(round(1.6/grid_step))+1)
        if not np.isfinite(initial_offset) or abs(initial_offset)>.8:raise ValueError('局部走廊起始横向偏移无效')
        if initial_offset!=0.:grid=np.unique(np.r_[grid,initial_offset])
        zero=int(np.argmin(abs(grid)));initial=int(np.argmin(abs(grid-initial_offset)))
        trial=nominal[:,None,:,:]+normals[:,None,None,:]*grid[None,:,None,None]
        # [圆形编队池界修复 2026-10-28] 原圆已安全时保留其半径，不人为要求更大净空而缩圆。
        wall_target=max(.005,min(.04,float(hull_wall_clearance(nominal).min())))
        if wall_clearance is not None:
            if not np.isfinite(wall_clearance) or wall_clearance<.005:raise ValueError('局部走廊池壁条件无效')
            wall_target=float(wall_clearance)
        feasible=np.all(hull_wall_clearance(trial)>=wall_target-1e-10,axis=-1)
        nominal_gap=np.full(len(phases),10.)
        for obstacle in obstacles:
            feasible&=np.all(surface_distance(trial,obstacle)>=HULL_RADIUS+obstacle_clearance,axis=-1)
            nominal_gap=np.minimum(nominal_gap,surface_distance(nominal,obstacle).min(axis=1)-HULL_RADIUS)
        if dynamic_contacts:
            times=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(base,axis=0),axis=1)) /
                           max(.03,arrival_speed)]
            near=times<=DYNAMIC_LOOKAHEAD_S+1e-9
            tangent0=base[1]-base[0];heading0=math.atan2(tangent0[1],tangent0[0])
            velocity0=arrival_speed*tangent0/max(np.linalg.norm(tangent0),1e-9)
            dynamic_active=np.zeros(len(phases),bool)
            for contact in dynamic_contacts:
                centers=contact.position_at(dynamic_now+times)
                clear=np.all(np.linalg.norm(trial-centers[:,None,None,:],axis=-1)
                    >=HULL_RADIUS+contact.radius+obstacle_clearance+.02,axis=-1)
                feasible &= np.where(near[:,None],clear,True)
                # A contact near the nominal path must be able to push the
                # corridor sideways even when no static obstacle activates it.
                dynamic_active |= np.linalg.norm(base-centers,axis=-1)<contact.radius+1.0
                rule=encounter(base[0],velocity0,heading0,contact,dynamic_now)
                # The rule is applied through the feasible offset set, so it
                # really removes non-compliant corridor candidates. Negative
                # offsets are starboard (see STARBOARD_SIDE); an overtaking or
                # stand-on contact must not force any side.
                if rule['risk'] and starboard_required(rule):
                    feasible &= (STARBOARD_SIDE*grid[None,:])>=-1e-8
            dynamic_active &= near
        else:
            dynamic_active=np.zeros(len(phases),bool)
        # Keep a positive forward projection: no folded loop can replace the ellipse.
        derivative=np.gradient(base,axis=0);normal_d=np.gradient(normals,axis=0)
        rate=np.linalg.norm(derivative,axis=1);tangent=derivative/np.maximum(rate[:,None],1e-10)
        # The nominal curve itself can exceed the reference curvature limit (the
        # ellipse ends reach 7.5 1/m while LCCO allows 6). Those stations must be
        # able to move sideways, otherwise no corridor can ever be represented.
        second=np.gradient(derivative,axis=0)
        d1=derivative;d2=second
        kappa=np.abs(d1[:,0]*d2[:,1]-d1[:,1]*d2[:,0])/np.maximum(np.linalg.norm(d1,axis=1),1e-10)**3
        tight=((kappa>0.98*maximum_curvature) if (dynamic_contacts and maximum_curvature is not None)
               else np.zeros(len(phases),bool))
        projection=rate[:,None]+(normal_d*tangent).sum(axis=1)[:,None]*grid[None,:]
        # [全轨迹统一规划 2026-10-28] 闭合曲线优先可行外侧，避免多个障碍将整圈过度内收。
        curvature=-(normal_d*tangent).sum(axis=1)/np.maximum(rate,1e-10)
        inward=np.maximum(np.sign(curvature)[:,None]*grid[None,:],0.)
        station_cost=np.broadcast_to(grid[None,:]**2,feasible.shape).copy()
        if wall_cost_weight>0.:
            slack=np.maximum(hull_wall_clearance(trial).min(axis=-1)-wall_target,0.)
            station_cost+=wall_cost_weight/(slack+.02)
        # [多布局误拒修复 2026-10-28] 编队无法通过首选外侧时，允许上层重试无侧向偏好。
        # 只改变候选排序；物理净空、正向推进和局部回轨约束保持相同。
        if closed or prefer_outer_turns:station_cost+=inward_penalty*np.minimum(abs(curvature),1.)[:,None]*inward**2
        ds=float(np.linalg.norm(np.diff(base,axis=0),axis=1).mean())
        active=(nominal_gap<.40)|tight|dynamic_active
        # A quarter metre on each side gives the compact detour room to join.
        radius=min(len(phases)-1,max(1,int(np.ceil(.25/max(ds,1e-6)))))
        active=np.convolve(np.r_[active[-radius:],active,active[:radius]] if closed else np.pad(active,(radius,radius)),np.ones(2*radius+1),'same')[radius:-radius]>0
        if initial_transition_m>0. and abs(initial_offset)>1e-8:
            initial_arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(base,axis=0),axis=1))]
            active[initial_arc<=initial_transition_m+abs(initial_offset)]=True
        feasible[~active,:]=False;feasible[~active,zero]=True
        feasible[0,:]=False;feasible[0,initial]=True
        # [全轨迹统一规划 2026-10-28] 开放曲线原终点安全时，也必须接回原终点。
        restore_endpoint=closed or (bool(feasible[-1,zero]) if restore_endpoint is None else restore_endpoint)
        if restore_endpoint:feasible[-1,:]=False;feasible[-1,zero]=True
        # Never let zero-locks override actual endpoint/nominal safety.
        initial_position=nominal[0]+normals[0]*initial_offset
        if hull_wall_clearance(initial_position).min()<.005 or any(surface_distance(initial_position,o).min()<HULL_RADIUS+.01 for o in obstacles):
            raise ValueError('共同绕行起点净空不足')
        indices=np.arange(len(grid))
        # [走廊搜索回退 2026-10-28] 20%是参数化偏好，不是船体安全距离。
        # 优先保留原路线；其失败后搜索全部正向候选，物理净空保持不变。
        physical_feasible=feasible.copy();self.search_attempts=[]
        delta_limit=max(1,int(round(.04/grid_step)))
        for forward_floor in forward_floors:
            feasible=physical_feasible & (projection>=forward_floor*rate[:,None])
            predecessors=np.full(feasible.shape,-1,dtype=np.int16)
            cost=np.full(len(grid),np.inf);cost[initial]=0.;blocked=None
            for i in range(1,len(phases)):
                choices=[]
                for delta in range(-delta_limit,delta_limit+1):
                    prev=indices-delta;valid=(prev>=0)&(prev<len(grid))
                    value=np.full(len(grid),np.inf)
                    difference=delta*.01 if grid_step==.01 else grid[indices[valid]]-grid[prev[valid]]
                    value[valid]=cost[prev[valid]]+.04*(difference/max(ds,1e-6))**2
                    choices.append(value)
                choices=np.asarray(choices);which=np.argmin(choices,axis=0)
                predecessors[i]=indices-(which-delta_limit)
                cost=choices[which,indices]+station_cost[i]
                cost[~feasible[i]]=np.inf
                if not np.isfinite(cost).any():blocked=i;break
            index=zero if restore_endpoint else int(np.argmin(cost))
            solved=blocked is None and np.isfinite(cost[index])
            self.search_attempts.append({'minimum_forward_ratio':forward_floor,
                'solved':bool(solved),'blocked_fraction':None if blocked is None else blocked/(len(phases)-1)})
            if solved:break
        else:
            fraction=self.search_attempts[-1]['blocked_fraction']
            where='' if fraction is None else f'在参考进度{fraction:.1%}'
            raise ValueError(f'局部正向走廊搜索{where}尚未找到连续安全参考（船体净空约束保留）')
        self.used_forward_fallback=forward_floor<.2
        self.minimum_forward_ratio=forward_floor
        selected=np.zeros(len(phases),dtype=int);selected[-1]=index
        for i in range(len(phases)-1,0,-1):selected[i-1]=predecessors[i,selected[i]]
        bounds=[]
        for row,index in zip(feasible,selected):
            lo=hi=int(index)
            while lo>0 and row[lo-1]:lo-=1
            while hi<len(grid)-1 and row[hi+1]:hi+=1
            bounds.append((float(grid[lo]),float(grid[hi])))
        w1=.02/max(ds,1e-6)**2;w2=.002/max(ds,1e-6)**4
        def objective(d):
            d1=np.diff(d);d2=np.diff(d,n=2)
            value=float(d@d+w1*(d1@d1)+w2*(d2@d2))
            gradient=2*d.copy();gradient[:-1]-=2*w1*d1;gradient[1:]+=2*w1*d1
            gradient[:-2]+=2*w2*d2;gradient[1:-1]-=4*w2*d2;gradient[2:]+=2*w2*d2
            return value,gradient
        if smoothing_solver=='bounded_lsq':
            # By default this is the same quadratic as objective(), solved
            # with exact bounds. The online candidate can request Cartesian
            # smoothing and the additional geometric curvature constraints.
            count=len(phases);identity=np.eye(count)
            first=np.diff(identity,axis=0);second=np.diff(identity,n=2,axis=0)
            if cartesian_smoothing:
                # Smooth the generated Cartesian path, not just the scalar
                # offset. A smooth offset on a curved guide can still create
                # a tight inner turn. This remains the same bounded corridor
                # optimization, with the original obstacle/wall intervals.
                matrix=np.vstack((identity,np.sqrt(w1)*first,
                    *(np.sqrt(w2)*second*normals[:,j] for j in range(2))))
                rhs=np.r_[np.zeros(count+len(first)),
                    *(-np.sqrt(w2)*second@base[:,j] for j in range(2))]
            else:
                matrix=np.vstack((identity,np.sqrt(w1)*first,np.sqrt(w2)*second))
                rhs=np.zeros(len(matrix))
            lower,upper=np.asarray(bounds).T;free=upper-lower>1e-12
            values=np.array(grid[selected],copy=True);values[~free]=lower[~free]
            if free.any():
                target=rhs-matrix[:,~free]@values[~free]
                solution=lsq_linear(matrix[:,free],target,bounds=(lower[free],upper[free]),
                    method='bvls',tol=1e-8,max_iter=optimization_maxiter)
                self.linear_solver_report=dict(method='bvls',success=bool(solution.success),
                    status=int(solution.status),iterations=int(solution.nit),message=str(solution.message))
                values[free]=solution.x;converged=bool(solution.success)
            else:
                converged=True
                self.linear_solver_report=dict(method='fixed_bounds',success=True,status=0,iterations=0)
            if maximum_curvature is not None and free.any():
                # Offset smoothness alone cannot bound the curvature of an
                # offset curved guide. Constrain the actual Cartesian curve
                # at each quarter interval using analytic spline derivatives.
                q=np.linspace(phases[0],phases[-1],4*(count-1)+1)
                basis=CubicSpline(phases,identity,axis=0,bc_type='natural')
                normal=CubicSpline(phases,normals,axis=0,bc_type='natural')
                # Use the caller's original guide derivatives at the window
                # ends; an open natural approximation falsely sets its second
                # derivative to zero there, especially on a small circle.
                guide=guide_spline if guide_spline is not None else CubicSpline(phases,base,axis=0,bc_type='natural')
                b,b1,b2=basis(q),basis(q,1),basis(q,2)
                n,n1,n2=normal(q),normal(q,1),normal(q,2)
                vmap=n1[:,:,None]*b[:,None,:]+n[:,:,None]*b1[:,None,:]
                amap=n2[:,:,None]*b[:,None,:]+2*n1[:,:,None]*b1[:,None,:]+n[:,:,None]*b2[:,None,:]
                fixed=values.copy();fixed[free]=0.
                v0=guide(q,1)+vmap@fixed;a0=guide(q,2)+amap@fixed
                vm=vmap[:,:,free];am=amap[:,:,free]
                cached_x=None;cached_result=None
                def curvature_constraint(x):
                    nonlocal cached_x,cached_result
                    if cached_x is not None and np.array_equal(x,cached_x):return cached_result
                    v=v0+vm@x;a=a0+am@x
                    rate=np.maximum(np.linalg.norm(v,axis=1),1e-8)
                    cross=v[:,0]*a[:,1]-v[:,1]*a[:,0]
                    k=cross/rate**3
                    derivative=(vm[:,0]*a[:,1,None]-vm[:,1]*a[:,0,None]
                        +v[:,0,None]*am[:,1]-v[:,1,None]*am[:,0])/rate[:,None]**3
                    derivative-=3*cross[:,None]*np.sum(v[:,:,None]*vm,axis=1)/rate[:,None]**5
                    cached_x=x.copy()
                    cached_result=(np.r_[maximum_curvature-k,maximum_curvature+k],np.r_[-derivative,derivative])
                    return cached_result
                reduced=matrix[:,free];target=rhs-matrix[:,~free]@values[~free]
                x=values[free].copy();dense=curvature_constraint(x)[0];samples=len(q)
                # Whiten the positive quadratic objective. In raw offsets its
                # second-difference term is very ill-conditioned; a generic
                # SQP otherwise spends many iterations learning this Hessian.
                # This changes coordinates only, not the objective or bounds.
                origin=x.copy();transform=np.linalg.solve(np.linalg.cholesky(reduced.T@reduced/count).T,np.eye(len(x)))
                linear=transform.T@(2*reduced.T@(reduced@origin-target)/count)
                def geometric_objective(y):return float(y@y+linear@y),2*y+linear
                bound_matrix=np.r_[transform,-transform]
                def offset_bounds(y):
                    trial=origin+transform@y
                    return np.r_[trial-lower[free],upper[free]-trial]
                y=np.zeros(len(x))
                active=np.flatnonzero(np.minimum(dense[:samples],dense[samples:])<.25*maximum_curvature)
                # Constraint generation keeps the nonlinear subproblem small.
                # Every result is still checked on ALL quarter stations; newly
                # violated stations are added before any path can be accepted.
                for refinement in range(5):
                    if dense.min()>=-1e-5:break
                    selected=np.r_[active,active+samples]
                    constrained=minimize(geometric_objective,y,jac=True,method='SLSQP',
                        constraints=[{'type':'ineq','fun':offset_bounds,'jac':lambda y:bound_matrix},
                            {'type':'ineq','fun':lambda y:curvature_constraint(origin+transform@y)[0][selected],
                             'jac':lambda y:curvature_constraint(origin+transform@y)[1][selected]@transform}],
                        options={'maxiter':optimization_maxiter,'ftol':1e-8})
                    self.curvature_optimization_iterations+=int(constrained.nit)
                    self.curvature_solver_reports.append(dict(status=int(constrained.status),
                        success=bool(constrained.success),iterations=int(constrained.nit),message=str(constrained.message)))
                    if not constrained.success:
                        raise ValueError(f'局部走廊曲率约束优化未收敛（SLSQP状态{constrained.status}，{constrained.nit}次）')
                    y=constrained.x;x=origin+transform@y;dense=curvature_constraint(x)[0]
                    active=np.union1d(active,np.flatnonzero(np.minimum(dense[:samples],dense[samples:])<1e-5))
                if (dense.min()<-1e-5 or np.any(x<lower[free]-1e-7)
                        or np.any(x>upper[free]+1e-7)):
                    raise ValueError('局部走廊曲率或偏移边界约束未满足')
                values[free]=x;converged=True
        else:
            solution=minimize(objective,grid[selected],jac=True,bounds=bounds,method='L-BFGS-B',
                              options={'maxiter':optimization_maxiter,'ftol':1e-12,'gtol':1e-6,'maxcor':30})
            values=solution.x;converged=bool(solution.success)
        self.offset=CubicSpline(phases,values,bc_type='periodic' if closed else 'natural')
        self.normal=CubicSpline(phases,normals,axis=0,bc_type='periodic' if closed else 'natural')
        self.max_offset=float(abs(values).max())
        self.optimization_success=converged
        if self.used_forward_fallback:
            # 不以离散节点代替曲线验证：平滑后也必须沿原参考站正向推进。
            check=np.linspace(phases[0],phases[-1],8*(len(phases)-1)+1)
            base_spline=CubicSpline(phases,base,axis=0,bc_type='periodic' if closed else 'natural')
            original_velocity=base_spline(check,1)
            velocity=(original_velocity+self.normal(check,1)*self.offset(check)[:,None]
                      +self.normal(check)*self.offset(check,1)[:,None])
            original_speed2=np.sum(original_velocity**2,axis=1)
            moving=original_speed2>1e-16
            ratios=np.sum(velocity[moving]*original_velocity[moving],axis=1)/original_speed2[moving]
            self.verified_minimum_forward_ratio=float(ratios.min()) if len(ratios) else 1.
            if self.verified_minimum_forward_ratio<=1e-4:
                raise ValueError('局部走廊平滑后出现折返或近零切速，已拒绝启动')
        # The caller validates the continuous interpolation on a denser grid.

    def translation(self,phase):
        p=self.start+(phase-self.start)%(self.end-self.start) if self.closed else float(np.clip(phase,self.start,self.end))
        return np.asarray(self.normal(p))*float(self.offset(p))

# 后台进程及计算入口
class CorridorWorker(QObject):
    def __init__(self):
        app=QCoreApplication.instance()
        if app is None:raise RuntimeError('后台局部规划需要Qt事件循环')
        super().__init__(app)
        self.closed=False;self.pending=False;self.result=None;self.sequence=0
        self.started_at=0.;self.error=None;self._buffer=b''
        base=PROJECT_ROOT/'artifacts'/'background_corridor'
        base.mkdir(parents=True,exist_ok=True)
        self.folder=Path(tempfile.mkdtemp(prefix='session_',dir=base))
        self.process=QProcess(self)
        self.process.setWorkingDirectory(str(PROJECT_ROOT))
        env=QProcessEnvironment.systemEnvironment()
        # Avoid competing with the main process's NMPC for all CPU cores.
        for key in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS'):env.insert(key,'1')
        self.process.setProcessEnvironment(env)
        self.process.readyReadStandardOutput.connect(self._read)
        self.process.readyReadStandardError.connect(self._read_error)
        self.process.errorOccurred.connect(self._error)
        self.process.finished.connect(self._finished)
        app.aboutToQuit.connect(self.close)
        self.process.start(sys.executable,['-u','-m','Avoidance','--worker'])

    def submit(self,payload):
        if self.closed or self.pending:raise RuntimeError('后台局部规划任务状态无效')
        if self.error:raise RuntimeError(self.error)
        self.sequence+=1;self.result=None;self.pending=True;self.started_at=time.perf_counter()
        request=self.folder/f'request_{self.sequence}.pkl'
        with request.open('wb') as stream:pickle.dump(payload,stream,pickle.HIGHEST_PROTOCOL)
        command=json.dumps(dict(sequence=self.sequence,input=str(request),output=str(self.folder/f'result_{self.sequence}.pkl')))
        if self.process.write((command+'\n').encode('utf-8'))<0:
            self.pending=False;raise RuntimeError('无法发送后台局部规划任务')

    def _read_error(self):
        text=bytes(self.process.readAllStandardError()).decode('utf8','ignore')
        self.stderr=(getattr(self,'stderr','')+text)[-2000:]

    def _read(self):
        self._buffer+=bytes(self.process.readAllStandardOutput())
        while b'\n' in self._buffer:
            line,self._buffer=self._buffer.split(b'\n',1)
            if self.closed:continue
            try:
                notice=json.loads(line)
                if notice['sequence']!=self.sequence:continue
                # Only consume our own child's output in this private task folder.
                with (self.folder/f'result_{self.sequence}.pkl').open('rb') as stream:self.result=pickle.load(stream)
                self.result['worker_wall_seconds']=time.perf_counter()-self.started_at
            except (OSError,ValueError,KeyError,EOFError,pickle.UnpicklingError) as error:
                self.result=dict(error='后台局部规划结果读取失败：'+str(error))
            self.pending=False

    def take_result(self):
        result=self.result;self.result=None
        if self.error and result is None:return dict(error=self.error)
        return result

    def _error(self,error):
        if not self.closed:self.error='后台局部规划进程异常：'+self.process.errorString();self.pending=False

    def _finished(self,*args):
        if not self.closed:
            tail=getattr(self,'stderr','')
            self.error='后台局部规划进程已退出'+(f'：{tail}' if tail else '')
            self.pending=False
        else:self.deleteLater()

    def close(self):
        if self.closed:return
        self.closed=True;self.pending=False;self.result=None
        # Never waitForFinished() on the GUI thread. Late results are ignored.
        if self.process.state()!=QProcess.NotRunning:self.process.kill()
        else:self.deleteLater()

def compute(payload):
    import numpy as np
    from types import SimpleNamespace
    source=SimpleNamespace(**payload['source'])
    source.point=lambda s:source.spline(np.asarray(s)%source.length if source.closed else np.clip(s,0.,source.length))
    planner=OnlineCorridorReference(source,payload['parameters'])
    for name,value in payload['state'].items():setattr(planner,name,value)
    begin=time.perf_counter()
    planner._replan(payload['pose'],payload['heading'],payload['obstacles'])
    return dict(plan={name:getattr(planner,name) for name in
        ('curve','length','source_arc','source_stations','meta','plan_count')},
        geometry_compute_seconds=time.perf_counter()-begin)

def worker_loop():
    for line in sys.stdin:
        command=json.loads(line)
        try:
            with Path(command['input']).open('rb') as stream:payload=pickle.load(stream)
            result=compute(payload)
        except Exception as error:
            result=dict(error=str(error))
        with Path(command['output']).open('wb') as stream:pickle.dump(result,stream,pickle.HIGHEST_PROTOCOL)
        print(json.dumps(dict(sequence=command['sequence'])),flush=True)

# 保留的历史单船路径适配
class SingleVesselCorridorRoute:
    algorithm='corridor'
    smooth_rejoin=True

    def __init__(self,phases,nominal,obstacles,closed=True):
        if nominal.shape[1]!=1:raise ValueError('单船参考只允许一条船')
        self.start=float(phases[0]);self.end=float(phases[-1]);self.closed=closed
        base=nominal[:,0];derivative=np.gradient(base,phases,axis=0)
        tangent=derivative/np.maximum(np.linalg.norm(derivative,axis=1,keepdims=True),1e-10)
        normals=np.c_[-tangent[:,1],tangent[:,0]]
        if closed:normals[-1]=normals[0]
        self.local=NormalCorridorRoute(phases,base,normals,nominal,obstacles,closed)
        self.parameters=dict(planner='single_vessel_normal_corridor',formation_variables=0,
            obstacle_clearance_m=.05)
        self.optimization_success=self.local.optimization_success

    def point(self,phase,nominal,leader_nominal):
        return np.asarray(nominal)+self.local.translation(phase)


class AvoidancePlanner:
    """Create one independent online planner; does not run a ship or controller.

    ``create('apf'|'dwa'|'lcco', phases, source, kind='椭圆')`` returns the
    original algorithm class, with its preview/project/advance_reference API.
    State order is [u, v, r, x, y, psi]; preview rows follow the same order.
    Static use is the default. Moving contacts must be explicitly attached to
    that instance, with dynamic_now updated by the simulation's own clock.

    Example (one call per control tick, SI units)::

        planner = AvoidancePlanner.create('apf', phases, xy, kind='椭圆')
        planner.station = planner.project(state[3:5], planner.station)
        planner.advance_reference(state, obstacles, 0.1, desired_speed)
        reference = planner.preview(state, obstacles, 10, 0.1, desired_speed)

    Pass the returned reference to the existing controller. This library does
    not convert thrust to PWM or send commands. For dynamic simulation only,
    explicitly set planner.dynamic_contacts and planner.dynamic_now before
    each tick. Keep separate planner instances for static/dynamic experiments.
    LCCO requires a running QCoreApplication event loop; call planner.close()
    when finished, and process Qt events while its local worker is pending.
    """

    @staticmethod
    def create(algorithm, phases, source, kind='椭圆', closed=True,
               wall_clearance=NUMERICAL_CLEARANCE):
        name = str(algorithm).strip().lower()
        if name == 'apf':
            planner = OnlineAPF(phases, source, closed, wall_clearance)
            planner.configure_curve(kind)
            return planner
        if name in ('dwa', 'lcco', 'corridor'):
            name = 'corridor' if name == 'lcco' else name
            return OnlineLocalReference(phases, source, kind, name, wall_clearance, closed)
        raise ValueError('algorithm must be apf, dwa, lcco or corridor')


if __name__ == '__main__' and sys.argv[1:] == ['--worker']:
    worker_loop()
