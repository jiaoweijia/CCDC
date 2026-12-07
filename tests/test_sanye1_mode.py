"""Live outputs must match the version before simulation-only tuning."""
import json,sys,subprocess,types
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'muti_USVs_control'))
from USVController import USVControlSystem

REFERENCE=json.loads((Path(__file__).parent/'fixtures/sanye1_control_reference.json').read_text(encoding='utf-8'))

BASELINE=types.ModuleType('before_simulation_tuning')
exec(compile(subprocess.check_output(['git','show','7409493:muti_USVs_control/USVController.py']),
             'before_simulation_tuning','exec'),BASELINE.__dict__)

@pytest.mark.parametrize('case',REFERENCE['cases'],ids=lambda c:c['law']+'-'+str(c['mode']))
@pytest.mark.parametrize('guidance',['LOS','PP'])
def test_real_outputs_match_before_simulation_tuning(case,guidance):
    system=USVControlSystem('reference',guidance_law=guidance,control_law=case['law'])
    original=BASELINE.USVControlSystem('reference',guidance_law=guidance,control_law=case['law'])
    for controller in (system,original):
        if case['mode']:controller.mpc.configure_terminal(mode=case['mode'])
        controller.reset(case['initial'])
    assert not system.navigation_checks_enabled
    measured=np.asarray(case['initial'])[:6]
    for step in case['steps']:
        result=system.control('reference',step['point'],step['following'],usv_state=measured)
        expected=original.control('reference',step['point'],step['following'],usv_state=measured)
        for key in ('pwml','pwmr','desired_speed','desired_heading'):
            np.testing.assert_allclose(result[key],expected[key],rtol=1e-10,atol=1e-10)
        np.testing.assert_array_equal(system.dynamics.get_augmented_state(),original.dynamics.get_augmented_state())
        measured=np.asarray(step['state'])[:6]
