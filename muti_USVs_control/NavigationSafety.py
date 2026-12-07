"""Connect avoidance references and physical guards to the retained controllers.

Guidance, feedback laws, terminal objective and ARX discretization remain owned
by USVController. Unlike the upstream navigation NMPC, this adapter does not
retune heading/yaw weights or add a disturbance term to the prediction model.
An unsafe command is rejected rather than silently changing the control law.
"""
import copy
import numpy as np
from PoolSafety import HULL_RADIUS, NUMERICAL_CLEARANCE, require_inside


def reset_navigation_state(system):
    system.tracking_reference_preview = None
    system.tracking_terminal_heading = None
    system.tracking_position_target = None
    system.tracking_yaw_disturbance = 0.
    system.tracking_heading_alignment = False
    system.tracking_forward_turn = False
    system.tracking_wall_clearance = NUMERICAL_CLEARANCE
    system.tracking_speed_limit_mps = None
    system.traffic_contacts = []
    system.live_tracking = False
    system.live_input_upper = None
    system.live_input_lower = None
    system.live_allow_reverse = False
    system.navigation_checks_enabled = False
    system._planned_reference_active = False


def terminal_preview(preview):
    """Adapt an avoidance (N+1,6) preview to the current nine-state interface."""
    if preview is None or isinstance(preview, dict):
        return preview
    values = np.asarray(preview, dtype=float)
    if values.ndim != 2 or values.shape[1] not in (6, 9) or not np.isfinite(values).all():
        raise ValueError('避障参考必须为有限的(N+1,6)或(N+1,9)状态')
    refs = values if values.shape[1] == 9 else np.c_[values, np.zeros((len(values), 3))]
    from SoftTerminalPanel import reference_curvature
    kappa = reference_curvature(refs[:, 3:5])
    kappa = np.pad(kappa, (1, 1), mode='edge') if len(kappa) else np.zeros(len(refs))
    return dict(X=refs, identity='avoidance_reference', source='avoidance_reference', curvature=kappa)


def _check_sweep(system, before, after, obstacles):
    require_inside(before[3:5], f'{system.usv_id}当前船体')
    require_inside(after[3:5], f'{system.usv_id}下一步船体')
    for contact in system.traffic_contacts:
        start = before[3:5] - np.asarray(contact.position)
        end = after[3:5] - (np.asarray(contact.position) + system.dynamics.T*np.asarray(contact.velocity))
        step = end-start
        q = float(np.clip(-(start@step)/max(step@step, 1e-12), 0, 1))
        if np.linalg.norm(start+q*step) < HULL_RADIUS+contact.radius+NUMERICAL_CLEARANCE:
            raise ValueError(f'{system.usv_id}与{contact.vessel_id}下一步净空不足')
    # Verify the entire swept segment, not just its endpoints.
    from Avoidance import segment_surface_distance
    for obstacle in obstacles or ():
        if segment_surface_distance(before[3:5], after[3:5], obstacle) < HULL_RADIUS+NUMERICAL_CLEARANCE:
            raise ValueError(f'{system.usv_id}下一步障碍物净空不足')


def checked_control(system, usv_id, reference_point, next_reference_point,
                    usv_state, obstacles, reference_preview, reference_curvature):
    if not (system.navigation_checks_enabled or system.live_tracking):
        system._planned_reference_active=False
        return system._control_nominal(usv_id, reference_point, next_reference_point,
                                       usv_state, obstacles, reference_preview, reference_curvature)
    planned = system.tracking_reference_preview
    system._planned_reference_active = planned is not None
    if reference_preview is None and planned is not None:
        reference_preview = terminal_preview(planned)
    else:
        reference_preview = terminal_preview(reference_preview)
    enabled = system.navigation_checks_enabled or system.live_tracking
    before = system.dynamics.get_augmented_state()
    lbx, ubx = system.mpc.lbx, system.mpc.ubx
    try:
        if enabled and usv_state is not None:
            require_inside(np.asarray(usv_state)[3:5], f'{usv_id}当前船体')
        if enabled and system.live_tracking:
            # Intersect actuator limits with the original controller's bounds.
            # Do not enable reverse thrust merely because the planner permits it.
            n = system.mpc.N
            low = np.asarray(lbx).reshape(n, 2)
            high = np.asarray(ubx).reshape(n, 2)
            if system.live_input_lower is not None: low = np.maximum(low, system.live_input_lower)
            if system.live_input_upper is not None: high = np.minimum(high, system.live_input_upper)
            if np.any(low >= high) or not np.isfinite(np.r_[low.ravel(), high.ravel()]).all():
                raise ValueError('实船输入范围与现有控制器不相容')
            system.mpc.lbx, system.mpc.ubx = low.ravel().tolist(), high.ravel().tolist()
        result = system._control_nominal(usv_id, reference_point, next_reference_point,
            usv_state, obstacles, reference_preview, reference_curvature)
        inputs = np.asarray([result['pwml'], result['pwmr']], dtype=float)
        if not np.isfinite(inputs).all():raise ValueError('控制器输出包含非有限值')
        if enabled:
            if system.simulation_enabled:
                start, end = before[:6], system.dynamics.get_state()
            else:
                start = system.dynamics.get_state()
                candidate = copy.deepcopy(system.dynamics)
                candidate.previous_arx_derivatives = system.mpc._prev_derivs
                candidate.update_state(*inputs)
                end = candidate.get_state()
            _check_sweep(system, start, end, obstacles if obstacles is not None else system.obstacles)
            if system.live_tracking:
                if (system.live_input_lower is not None and np.any(inputs < np.asarray(system.live_input_lower)-1e-7)
                    or system.live_input_upper is not None and np.any(inputs > np.asarray(system.live_input_upper)+1e-7)):
                    raise ValueError('控制输出超出实船允许输入范围')
        return result
    except Exception:
        system.dynamics.set_state(before)
        system.Tp = system.Ts = 0.
        raise
    finally:
        system.mpc.lbx, system.mpc.ubx = lbx, ubx
