"""Simulation-only tracking controllers; never used with measured boat state.

Inputs are signed ARX model units, not PWM microseconds. The unchanged nine-state
plant is stepped exactly once per sample. Live controller instances are not tuned.
"""
import math
import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class SimulationLoop:
    INPUT_LIMIT = 60.

    def __init__(self):
        self.integral = np.zeros(2)
        self.previous_error = None
        self.previous_target = None
        self.previous_velocity = None
        self.previous_acceleration = None
        self.disturbance = np.zeros(2)
        self.mpc = None
        self.law = None
        self.sideslip = 0.
        self.yaw_reference = 0.
        self.previous_reference_heading = None
        self.corner_rate = 0.

    def update(self, system, point, following, obstacles, preview):
        if system.current_control != self.law:
            self.__init__()
            self.law = system.current_control
        x = system.dynamics.get_augmented_state()
        dt = system.dynamics.T
        reference_velocity = (np.asarray(following)-point)/dt
        # A moving reference needs velocity feedforward even at zero position error.
        gain = 1.0 if system.current_guidance == 'LOS' else .8
        velocity = reference_velocity + gain*(np.asarray(point)-x[3:5])
        magnitude = np.linalg.norm(velocity)
        heading = math.atan2(velocity[1], velocity[0]) if magnitude > 1e-7 else x[5]
        # Compensate the ARX model's nonzero sway instead of commanding v=0.
        beta = float(np.clip(math.atan2(x[1], max(abs(x[0]), .2)), -.7, .7))
        self.sideslip += (1.-math.exp(-dt/.8))*(beta-self.sideslip)
        heading -= self.sideslip
        speed = min(magnitude, .8)*max(.1, math.cos(wrap(heading-x[5])))
        reference_speed = float(np.linalg.norm(reference_velocity))
        if reference_speed > 1e-7:
            tangent = reference_velocity/reference_speed
            ahead = max(0.,float((x[3:5]-np.asarray(point))@tangent))
            # Slow down only after passing the moving reference in its direction
            # of travel. Cross-track distance alone must not trigger this brake.
            # Smoothly retain at least half the target speed to avoid stop/go turns.
            speed *= 1.-float(np.clip(3.*ahead,0.,.5))
        if system.current_control != 'NMPC':
            self.corner_rate = 0.
            if self.previous_reference_heading is not None and reference_speed > 1e-7:
                reference_angle = math.atan2(reference_velocity[1],reference_velocity[0])
                self.corner_rate = wrap(reference_angle-self.previous_reference_heading)/dt
                turn_weight = float(np.clip((abs(self.corner_rate)-.2)/.3,0.,1.))
                # Cross-track correction may increase the guidance-vector norm.
                # In a turn that must not command faster travel than the reference.
                # Apply this cap even outside the predictive governor's corridor.
                speed = (1.-turn_weight)*speed+turn_weight*min(speed,reference_speed)
        if obstacles and not getattr(system, '_planned_reference_active', False):
            heading, speed, point = system.obstacle_avoidance.compute_avoidance(
                x[3:5], wrap(x[5]), heading, speed, obstacles, point)
        system.desired_heading, system.desired_speed = wrap(heading), float(speed)
        error = np.array([speed-x[0], wrap(heading-x[5])])
        reference_heading = math.atan2(reference_velocity[1],reference_velocity[0]) if np.linalg.norm(reference_velocity)>1e-7 else heading
        rate = 0. if self.previous_reference_heading is None else wrap(reference_heading-self.previous_reference_heading)/dt
        self.yaw_reference += (1.-math.exp(-dt/.3))*(float(np.clip(rate,-1.5,1.5))-self.yaw_reference)
        self.previous_reference_heading = reference_heading
        rate = self.yaw_reference
        speed_rate = 0. if self.previous_target is None else (speed-self.previous_target[0])/dt
        speed_rate = float(np.clip(speed_rate, -.8, .8))
        coefficients = np.asarray(system.dynamics._arx_coefficients)
        u,v,r = x[:3]
        common = [u,v,r,0.,0.,1.,*x[6:]]
        drift = np.sum(coefficients*np.array([[v*r,*common],[u*r,*common],[u*v,*common]]),axis=1)[[0,2]]
        matrix = coefficients[np.ix_([0,2],[4,5])]
        if system.current_control == 'NMPC':
            command = self._nmpc(system, x, point, reference_velocity, preview)
        else:
            candidate_integral = np.clip(self.integral+dt*error, [-.4,-.6],[.4,.6])
            if system.current_control == 'PID':
                derivative = np.zeros(2) if self.previous_error is None else np.array([
                    (error[0]-self.previous_error[0])/dt,
                    wrap(error[1]-self.previous_error[1])/dt])
                acceleration = np.array([1.8*error[0]+.25*candidate_integral[0]+.08*derivative[0],
                    2.5*error[1]+.2*candidate_integral[1]+1.8*(rate-r)])
            elif system.current_control == 'Backstepping':
                virtual_rate = rate+1.8*error[1]
                acceleration = np.array([speed_rate+2.*error[0], 2.5*(virtual_rate-r)+error[1]])
            else:  # ADRC: estimate the acceleration residual after nominal ARX compensation.
                if self.previous_velocity is not None:
                    residual = (x[[0,2]]-self.previous_velocity)/dt-self.previous_acceleration
                    self.disturbance += .2*(np.clip(residual,-2.,2.)-self.disturbance)
                acceleration = np.array([speed_rate+2.*error[0],3.*error[1]+2.2*(rate-r)])-self.disturbance
            acceleration = np.clip(acceleration, [-1.2,-3.], [1.2,3.])
            raw = np.linalg.solve(matrix, acceleration-drift)
            command = np.clip(raw, -self.INPUT_LIMIT, self.INPUT_LIMIT)
            command = self._limit_progress(x,dt,coefficients,point,reference_velocity,command)
            # Conditional integration prevents accumulated error during saturation.
            if np.max(abs(raw-command)) < 1e-8:
                self.integral = candidate_integral
        self.previous_velocity = x[[0,2]].copy()
        self.previous_acceleration = drift+matrix@command
        self.previous_error = error
        self.previous_target = (speed, heading)
        system.Tp, system.Ts = map(float, command)
        system.dynamics.update_state(system.Tp, system.Ts)

    def _limit_progress(self, state, dt, coefficients, point, velocity, command):
        """Predict the next ARX velocity and brake before crossing the reference.

        A two-input bounded projection preserves yaw acceleration where possible.
        The Euler plant's next position uses the OLD velocity, so it is too late
        to brake based solely on the current position after crossing has occurred.
        """
        ref_speed = float(np.linalg.norm(velocity))
        if ref_speed < 1e-7:
            return command
        # Predict the reference tangent over half the next Euler sample instead
        # of comparing a turning boat to a frozen straight-line direction.
        turn = float(np.clip(self.corner_rate,-3.,3.))*dt*.5
        rotation = np.array([[math.cos(turn),-math.sin(turn)],
                             [math.sin(turn),math.cos(turn)]])
        tangent = rotation@(velocity/ref_speed)
        u,v,r = state[:3]
        psi = state[5]
        direction = np.array([math.cos(psi+dt*r),math.sin(psi+dt*r)])
        cross = np.array([-direction[1],direction[0]])
        projection = np.array([direction@tangent,cross@tangent])
        # Never skip braking merely because the BOW is not tangent to the path:
        # the ARX sway velocity can still carry the boat past the reference.
        world_velocity = np.array([u*math.cos(psi)-v*math.sin(psi),
                                   u*math.sin(psi)+v*math.cos(psi)])
        lateral = float((np.asarray(point)-state[3:5])@np.array([-tangent[1],tangent[0]]))
        if abs(lateral) > .1:
            return command  # Recover the path before enforcing a following gap.
        next_gap = float((np.asarray(point)+dt*velocity-state[3:5]-dt*world_velocity)@tangent)
        common = [u,v,r,0.,0.,1.,*state[6:]]
        drift = np.sum(coefficients*np.array([[v*r,*common],[u*r,*common],[u*v,*common]]),axis=1)
        base_progress = float(projection@(state[:2]+dt*drift[:2]))
        a = dt*projection@coefficients[:2,4:6]
        current_progress = float(world_velocity@tangent)
        # Keep a small following margin and cap deceleration to avoid reversals
        # from a single sampled reference jump. No state/position is overwritten.
        limit = max(ref_speed+.5*(next_gap-.02),current_progress-1.2*dt)
        b = limit-base_progress
        if a@command <= b+1e-12:
            return command
        B = coefficients[np.ix_([0,2],[4,5])]
        H = B.T@np.diag([1.,3.])@B+1e-9*np.eye(2)
        direction = np.linalg.solve(H,a)
        candidates = [command-direction*((a@command-b)/(a@direction))]
        bound = self.INPUT_LIMIT
        for axis in range(2):
            other = 1-axis
            for edge in (-bound,bound):
                if abs(a[other])>1e-12:
                    value=np.zeros(2);value[axis]=edge;value[other]=(b-a[axis]*edge)/a[other]
                    candidates.append(value)
        feasible=[value for value in candidates if np.max(abs(value))<=bound+1e-9 and a@value<=b+1e-9]
        if feasible:
            result=min(feasible,key=lambda value:float((value-command)@H@(value-command)))
        else:
            # The bound is unreachable under actuator limits: apply maximal
            # available braking, rather than pretending the constraint was met.
            result=-bound*np.sign(a)
        self.integral[0]=min(self.integral[0],0.)
        return np.clip(result,-bound,bound)

    def _nmpc(self, system, state, point, velocity, preview):
        if self.mpc is None:
            from USVController import MPCController
            self.mpc = MPCController(prediction_horizon=system.mpc.N,dt=system.dynamics.T,
                                     min_output=-self.INPUT_LIMIT,max_output=self.INPUT_LIMIT)
            # Reuse the exact predictor belonging to this plant, including ARX memory.
            self.mpc.f = system.mpc.f
            self.mpc.Q = [3.,.2,1.,300.,300.,2.]
            self.mpc.R = [.002,.002]
            self.mpc.F_low = [3.,.2,1.,300.,300.,2.]
            self.mpc.F_high = [3.,.2,1.,600.,600.,3.]
            self.mpc.lbx = [-self.INPUT_LIMIT]*(2*self.mpc.N)
            self.mpc.ubx = [self.INPUT_LIMIT]*(2*self.mpc.N)
        self.mpc.copy_terminal_settings_from(system.mpc)
        target_heading = state[5]+wrap(system.desired_heading-state[5])
        target_point = np.asarray(point)
        target = [system.desired_speed,0.,self.yaw_reference,*target_point,target_heading]
        if preview is None:
            # Only local straight-line extrapolation is available without a preview.
            refs = np.tile(np.r_[target,np.zeros(3)],(self.mpc.N+1,1))
            refs[:,3:5] = np.asarray(point)+np.arange(self.mpc.N+1)[:,None]*self.mpc.T*velocity
            preview = dict(X=refs,identity='simulation_local_reference',source='local_extrapolation')
        command = self.mpc.update(state,target,self.mpc.T,preview)
        system.mpc.terminal_diagnostics = dict(self.mpc.terminal_diagnostics)
        return np.asarray(command)
