"""Compare the simulation plant directly against NMPC's independent CasADi predictor."""
import sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'muti_USVs_control'))
from USVController import MPCController,USVDynamics,USVControlSystem

class ARXSimulationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mpc=MPCController()

    def plant(self):
        plant=USVDynamics();plant.configure_arx(self.mpc);return plant

    def test_one_step_matches_all_nine_prediction_states(self):
        rng=np.random.default_rng(31)
        for _ in range(30):
            state=rng.uniform(-.4,.4,9);control=rng.uniform(-10.,10.,2)
            plant=self.plant();plant.set_state(state)
            expected=state+plant.T*np.asarray(self.mpc.f(state,control)).ravel()
            plant.update_state(*control)
            np.testing.assert_allclose(plant.get_augmented_state(),expected,atol=1e-13,rtol=1e-13)

    def test_multistep_memory_matches_predictor(self):
        plant=self.plant();state=np.array([.2,.01,.04,.3,-.2,3.12,.1,-.1,.2]);plant.set_state(state)
        for k in range(200):
            control=np.array([3.+2*np.sin(k*.1),4.+2*np.cos(k*.13)])
            state=state+plant.T*np.asarray(self.mpc.f(state,control)).ravel()
            plant.update_state(*control)
            np.testing.assert_allclose(plant.get_augmented_state(),state,atol=1e-11,rtol=1e-11)
            self.assertEqual(plant.get_state().shape,(6,))
            self.assertLessEqual(abs(plant.get_heading()),np.pi)

    def test_memory_affects_acceleration_and_reset_clears_it(self):
        a=self.plant();b=self.plant();state=np.zeros(9);state[6:]=[.3,.2,-.4]
        a.set_state(state);a.update_state(1.,2.);b.update_state(1.,2.)
        self.assertGreater(np.linalg.norm(a.get_augmented_state()[:3]-b.get_augmented_state()[:3]),1e-3)
        a.reset_state(np.ones(6)*.1);np.testing.assert_array_equal(a.get_augmented_state()[6:],np.zeros(3))
        a.reset_state();np.testing.assert_array_equal(a.get_augmented_state(),np.zeros(9))
        a.set_state(state);a.set_state(np.zeros(6));np.testing.assert_array_equal(a.get_augmented_state()[6:],np.zeros(3))

    def test_state_validation_and_copy(self):
        a=self.plant()
        for state in (np.zeros(7),np.full(9,np.nan),np.zeros((9,1))):
            with self.assertRaises(ValueError):a.set_state(state)
        value=a.get_augmented_state();value[0]=100.;self.assertEqual(a.get_augmented_state()[0],0.)
        before=a.get_augmented_state()
        with self.assertRaises(ValueError):a.update_state(np.inf,0.)
        np.testing.assert_array_equal(a.get_augmented_state(),before)

    def test_six_state_interface_in_control_loop_and_clone(self):
        system=USVControlSystem('test',guidance_law='LOS',control_law='NMPC',mode='simulation')
        system.mpc.configure_terminal(mode='legacy')
        system.reset([.1,0.,0.,.1,.1,0.])
        before=system.dynamics.get_augmented_state()
        result=system.control('test',(.2,.1),(.21,.1))
        expected=before+system.mpc.T*np.asarray(system.mpc.f(before,[result['pwml'],result['pwmr']])).ravel()
        np.testing.assert_allclose(system.dynamics.get_augmented_state(),expected,atol=1e-12)
        self.assertEqual(system.get_state().shape,(6,))
        clone=system.clone_for_simulation()
        self.assertEqual(clone.dynamics.get_augmented_state().shape,(9,))
        self.assertEqual(clone.dynamics._arx_coefficients,system.dynamics._arx_coefficients)

    def test_legacy_solver_receives_true_simulated_memory_without_clipping(self):
        import casadi as ca
        system=USVControlSystem('memory',control_law='NMPC',mode='simulation')
        system.mpc.configure_terminal(mode='legacy')
        initial=np.array([.1,0.,0.,.1,.1,0.,6.,.1,-.1])
        system.reset(initial)
        # The simulation owns an isolated NMPC instance; instrument that solver.
        system.control('memory',(.2,.1),(.21,.1))
        system.dynamics.set_state(initial)
        captured=[]
        class Solver:
            def __call__(self,**kwargs):
                captured.append(np.asarray(kwargs['p']))
                return {'x':ca.DM.zeros(2*system.mpc.N)}
        system._simulation_loop.mpc.solver=Solver()
        system.control('memory',(.2,.1),(.21,.1))
        np.testing.assert_array_equal(captured[0][:9],initial)
        # Heuristic simulation no longer deliberately advances the position target.
        np.testing.assert_allclose(captured[0][12:14],[.2,.1],atol=1e-12)
        expected=initial+system.mpc.T*np.asarray(system.mpc.f(initial,[0.,0.])).ravel()
        np.testing.assert_allclose(system.dynamics.get_augmented_state(),expected,atol=1e-12)

    def test_adaptive_soft_loop_accepts_nine_state_simulation(self):
        system=USVControlSystem('soft',guidance_law='LOS',control_law='NMPC',mode='simulation')
        system.reset([.1,0.,0.,.1,.1,0.])
        for _ in range(5):
            before=system.dynamics.get_augmented_state()
            result=system.control('soft',(.2,.1),(.21,.1))
            expected=before+system.mpc.T*np.asarray(system.mpc.f(before,[result['pwml'],result['pwmr']])).ravel()
            np.testing.assert_allclose(system.dynamics.get_augmented_state(),expected,atol=1e-12)
            self.assertTrue(result['terminal']['soft_constraint_checked'])

    def test_legacy_model_entries_match_nine_state_predictor(self):
        initial=np.array([.2,.03,-.04,.1,-.2,.8,.3,-.1,.2])
        for entry,arguments,thrust in (
            ('update_state_physics',(1.,2.),(1.,2.)),
            ('update_state_stupid',(3.,1.),(1.,2.)),
        ):
            with self.subTest(entry=entry):
                plant=self.plant();plant.set_state(initial)
                getattr(plant,entry)(*arguments)
                expected=initial+plant.T*np.asarray(self.mpc.f(initial,thrust)).ravel()
                np.testing.assert_allclose(plant.get_augmented_state(),expected,atol=1e-13)

    def test_all_control_laws_advance_the_same_nine_state_plant(self):
        for law in ('PID','Backstepping','ADRC','NMPC'):
            with self.subTest(law=law):
                system=USVControlSystem('shared',guidance_law='LOS',control_law=law,mode='simulation')
                system.mpc.configure_terminal(mode='legacy')
                system.reset([.1,.01,.02,.1,.1,.2,.03,-.02,.04])
                for k in range(10):
                    before=system.dynamics.get_augmented_state()
                    result=system.control('shared',(.2+.001*k,.1),(.21+.001*k,.1))
                    inputs=[result['pwml'],result['pwmr']]
                    expected=before+system.mpc.T*np.asarray(system.mpc.f(before,inputs)).ravel()
                    np.testing.assert_allclose(system.dynamics.get_augmented_state(),expected,atol=1e-12)

    def test_real_mode_does_not_advance_simulation(self):
        measured=np.array([.1,.01,.02,.1,.1,.2])
        for law in ('PID','Backstepping','ADRC','NMPC'):
            with self.subTest(law=law):
                system=USVControlSystem('real',guidance_law='LOS',control_law=law)
                system.mpc.configure_terminal(mode='legacy')
                def unexpected_step(*args):
                    self.fail('real mode advanced simulation')
                system.dynamics.update_state=unexpected_step
                system.control('real',(.2,.1),(.21,.1),usv_state=measured)
                np.testing.assert_allclose(system.dynamics.get_state(),measured,atol=1e-14)

if __name__=='__main__':unittest.main(verbosity=2)
