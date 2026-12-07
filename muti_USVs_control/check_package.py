"""Import and ARX interface check only. Does not start a GUI or send hardware commands."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
import ModelIdentification as identification
from USVController import MPCController, evaluate_arx
from Avoidance import AvoidancePlanner, OnlineAPF, OnlineDWA, OnlineLCCO
import MainWindow
coefficients = np.asarray(MPCController._parse_arx_equations(MPCController.ARX_EQUATIONS))
assert coefficients.shape == (3, 10) and np.isfinite(coefficients).all()
velocity = (.2, .01, .05)
previous = (.01, -.02, .03)
Tp, Ts = 10., 15.
expected = evaluate_arx(coefficients, velocity, previous, (Tp, Ts))
# Identification API takes Ts first, Tp second: intentionally reverse these arguments.
actual = identification.arx_derivs(coefficients.ravel(), *velocity, *previous, Ts, Tp)
np.testing.assert_allclose(actual, expected, rtol=0., atol=1e-12)
roundtrip = MPCController._parse_arx_equations('\n'.join(identification.format_equations(coefficients.ravel())))
np.testing.assert_allclose(roundtrip, coefficients, rtol=0., atol=5.1e-7)
print('PACKAGE_CHECK_PASS: imports, ARX channel order and equation round-trip; no hardware connection.')
