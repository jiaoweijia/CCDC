"""Off-mode numerical regression against a trace generated from the sanye1 tag."""
import json,sys
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'muti_USVs_control'))
from USVController import USVControlSystem

REFERENCE=json.loads((Path(__file__).parent/'fixtures/sanye1_control_reference.json').read_text(encoding='utf-8'))

# PID previously used a separate simplified plant; its new ARX trajectory is
# checked against the independent predictor in test_arx_simulation.py.
@pytest.mark.parametrize('case',[c for c in REFERENCE['cases'] if c['law'] != 'PID'],ids=lambda c:c['law']+'-'+str(c['mode']))
def test_disabled_mode_matches_sanye1_control_and_plant(case):
    system=USVControlSystem('reference',guidance_law='LOS',control_law=case['law'],mode='simulation')
    if case['mode']:system.mpc.configure_terminal(mode=case['mode'])
    system.reset(case['initial'])
    assert not system.navigation_checks_enabled
    for step in case['steps']:
        result=system.control('reference',step['point'],step['following'])
        np.testing.assert_allclose(system.dynamics.get_augmented_state(),step['state'],rtol=1e-7,atol=1e-8)
        np.testing.assert_allclose([result['pwml'],result['pwmr']],step['outputs'],rtol=1e-7,atol=1e-6)
        np.testing.assert_allclose([result['desired_speed'],result['desired_heading']],step['guidance'],rtol=1e-7,atol=1e-8)
