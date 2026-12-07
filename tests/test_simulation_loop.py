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
    ahead_limits={'ellipse':{'PID':.075,'ADRC':.07,'Backstepping':.13,'NMPC':.002},
                  'clover4':{'PID':.15,'ADRC':.09,'Backstepping':.1,'NMPC':.002}}
    assert metrics['ahead_rms']<ahead_limits[shape][law],metrics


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
