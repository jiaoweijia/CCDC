"""Tracking, signed input bounds, independent tuning and mode-reset checks."""
import numpy as np
import pytest
from benchmark_simulation_loop import run, USVControlSystem


@pytest.mark.parametrize('law',['PID','NMPC','ADRC','Backstepping'])
@pytest.mark.parametrize('shape,limit',[('ellipse',.3),('clover4',.5)])
def test_full_record_tracking(law,shape,limit):
    metrics=run(law,shape)
    assert metrics['rmse']<limit,metrics
    assert metrics['peak_input']<=60.+1e-6
    ahead_limits={'ellipse':{'PID':.04,'ADRC':.04,'Backstepping':.04,'NMPC':.002},
                  'clover4':{'PID':.15,'ADRC':.09,'Backstepping':.1,'NMPC':.002}}
    assert metrics['ahead_rms']<ahead_limits[shape][law],metrics
    if shape=='clover4' and law!='NMPC':
        corner_limits={'PID':.11,'ADRC':.20,'Backstepping':.11}
        assert metrics['corner_ahead_p95']<corner_limits[law],metrics


def test_ahead_brake_uses_along_track_error_and_keeps_motion_continuous():
    s=USVControlSystem('ahead',control_law='PID',guidance_law='LOS')
    s.reset([.2,0.,0.,.1,0.,0.])
    s.control('ahead',(0.,0.),(.02,0.))
    # Feedforward .2 plus position correction -.1, reduced by 30% for .1m ahead.
    np.testing.assert_allclose(s.desired_speed,.07,atol=1e-12)
    s.reset([.2,0.,0.,0.,-.1,np.arctan2(.1,.2)])
    s.control('ahead',(0.,0.),(.02,0.))
    # Pure lateral error does not trigger the along-track speed reduction.
    np.testing.assert_allclose(s.desired_speed,np.hypot(.2,.1),atol=1e-12)


def test_simulation_tuning_and_reset_do_not_leak_into_live_controller():
    s=USVControlSystem('isolated',control_law='NMPC')
    original=(list(s.mpc.Q),list(s.mpc.R),list(s.mpc.lbx),list(s.mpc.ubx))
    s.reset([.1,0,0,0,0,0])
    s.control('isolated',(.1,0),(.12,0))
    assert s._simulation_loop.mpc is not s.mpc
    assert original==(s.mpc.Q,s.mpc.R,s.mpc.lbx,s.mpc.ubx)
    s.control('isolated',(.1,0),(.12,0),usv_state=np.array([.1,0,0,0,0,0]))
    assert s._simulation_loop is None
    s.reset()
    assert s._simulation_loop is None


@pytest.mark.parametrize('law',['PID','ADRC','Backstepping'])
def test_anticipatory_braking_uses_actual_next_velocity(law):
    s=USVControlSystem('closing',control_law=law,guidance_law='LOS')
    initial=np.array([.4,.03,.1,0.,0.,0.,.1,-.02,.03])
    s.reset(initial)
    out=s.control('closing',(.02,0.),(.04,0.))
    after=s.dynamics.get_augmented_state()
    # .02m current gap closes during the imminent Euler position step. The
    # governor must brake before that step, not wait for a negative position gap.
    progress=after[0]*np.cos(after[5])-after[1]*np.sin(after[5])
    assert progress <= .28+1e-10
    assert s.desired_speed>0.  # This is an input correction, not freezing a marker.
    expected=initial+s.dynamics.T*np.asarray(s.mpc.f(initial,[out['pwml'],out['pwmr']])).ravel()
    np.testing.assert_allclose(after,expected,atol=1e-12)


@pytest.mark.parametrize('mode',['legacy','fixed','adaptive'])
def test_nmpc_simulation_matches_gaifangzhen2(mode):
    import subprocess,types
    baseline=types.ModuleType('previous_simulation_loop')
    exec(compile(subprocess.check_output(['git','show','310f2eb:muti_USVs_control/SimulationLoop.py']),
                 'previous_simulation_loop','exec'),baseline.__dict__)
    systems=[USVControlSystem('unchanged',control_law='NMPC') for _ in range(2)]
    for s in systems:
        s.reset([.1,.01,.02,0.,0.,.1,.01,0.,0.])
        s.mpc.configure_terminal(mode=mode)
    systems[1]._simulation_loop=baseline.SimulationLoop()
    for k in range(8):
        outputs=[s.control('unchanged',(.1+.01*k,.03),(.11+.01*k,.03)) for s in systems]
        np.testing.assert_allclose([outputs[0]['pwml'],outputs[0]['pwmr']],
                                   [outputs[1]['pwml'],outputs[1]['pwmr']],atol=1e-10,rtol=1e-10)
        np.testing.assert_allclose(systems[0].dynamics.get_augmented_state(),
                                   systems[1].dynamics.get_augmented_state(),atol=1e-10,rtol=1e-10)
    for s in systems:
        s.reset()
        assert s._simulation_loop is None


@pytest.mark.parametrize('law',['PID','ADRC','Backstepping'])
def test_turn_speed_cap_stays_active_outside_predictive_corridor(law):
    from SimulationLoop import SimulationLoop
    s=USVControlSystem('turn',control_law=law)
    s.reset([.2,0.,0.,0.,-.3,np.arctan2(.3,.2)])
    s._simulation_loop=SimulationLoop()
    s._simulation_loop.law=law
    s._simulation_loop.previous_reference_heading=-.1
    s.control('turn',(0.,0.),(.02,0.))
    # A 1rad/s reference turn plus .3m cross-track error used to demand .36m/s
    # while the governor was bypassed. Reference speed is only .2m/s.
    np.testing.assert_allclose(s.desired_speed,.2,atol=1e-12)


def test_sway_motion_is_braked_even_with_bow_away_from_tangent():
    from SimulationLoop import SimulationLoop
    s=USVControlSystem('sway')
    state=np.array([.2,-.35,0.,0.,0.,1.3,0.,0.,0.])
    c=np.asarray(s.dynamics._arx_coefficients)
    loop=SimulationLoop()
    command=loop._limit_progress(state,.1,c,(.02,0.),np.array([.2,0.]),np.array([10.,10.]))
    predicted=state+.1*np.asarray(s.mpc.f(state,command)).ravel()
    progress=predicted[0]*np.cos(predicted[5])-predicted[1]*np.sin(predicted[5])
    current=state[0]*np.cos(state[5])-state[1]*np.sin(state[5])
    assert np.cos(state[5])<.3  # Previously bypassed the brake altogether.
    assert progress<=current-.12+1e-10
    assert np.max(abs(command))<=60.+1e-10
