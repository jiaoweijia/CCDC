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
