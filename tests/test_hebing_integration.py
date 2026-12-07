"""Offline merge checks: no socket, motion-capture DLL or propulsion access."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import sys
import time
from pathlib import Path
from unittest.mock import patch
import numpy as np
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'muti_USVs_control'))
from PySide6.QtWidgets import QApplication
from NavigationSafety import terminal_preview, _check_sweep
from USVController import USVControlSystem
from CommandManager import CommandManager
from MotionCapture import MotionCapture
from Avoidance import CircleObstacle, AvoidancePlanner
from DynamicScenarios import load_specs, ENCOUNTERS, SCENES


@pytest.fixture(scope='module')
def app():
    from PySide6.QtGui import QFontDatabase, QFont
    instance=QApplication.instance() or QApplication([])
    font=Path('C:/Windows/Fonts/msyh.ttc')
    if font.exists():
        QFontDatabase.addApplicationFont(str(font))
        instance.setFont(QFont('Microsoft YaHei',9))
    return instance


def test_all_dynamic_profiles_are_packaged():
    for encounter in ENCOUNTERS:
        for curve in SCENES:
            specs=load_specs(encounter,curve)
            assert specs and all(s['radius_m']>0 and s['speed_mps']>=0 for s in specs)


def test_actual_avoidance_reference_is_adapted_without_changing_physical_states():
    refs=np.zeros((11,6));a=np.arange(11)*.04
    refs[:,3:5]=np.c_[np.cos(a),np.sin(a)]
    result=terminal_preview(refs)
    np.testing.assert_array_equal(result['X'][:,:6],refs)
    assert result['X'].shape==(11,9)
    np.testing.assert_allclose(result['curvature'],1.,atol=1e-10)
    with pytest.raises(ValueError):terminal_preview(np.full((11,6),np.nan))


def test_swept_obstacle_is_checked_between_endpoints():
    system=type('System',(),dict(usv_id='test',traffic_contacts=[]))()
    before=np.array([0.,0.,0.,-.4,0.,0.]);after=before.copy();after[3]=.4
    obstacle=CircleObstacle('bottle',radius=.04,position=(0.,0.))
    with pytest.raises(ValueError,match='障碍物'):_check_sweep(system,before,after,[obstacle])
    before[4]=after[4]=.4
    _check_sweep(system,before,after,[obstacle])


def test_guard_rejects_step_without_advancing_plant():
    control=USVControlSystem('test',control_law='ADRC')
    control.navigation_checks_enabled=True
    initial=np.array([0.,0.,0.,1.99,0.,0.,0.,0.,0.])
    control.dynamics.set_state(initial)
    with pytest.raises(ValueError):control.control('test',(1.9,0.),(1.8,0.))
    np.testing.assert_array_equal(control.dynamics.get_augmented_state(),initial)
    assert control.Tp==control.Ts==0


@pytest.mark.parametrize('algorithm',['apf','dwa','lcco'])
@pytest.mark.parametrize('law',['ADRC','NMPC'])
def test_planner_preview_reaches_retained_controller(app,algorithm,law):
    phases=np.linspace(0,2*np.pi,161)
    points=np.c_[.7*np.sin(phases),.3*np.cos(phases)]
    planner=AvoidancePlanner.create(algorithm,phases,points,kind='椭圆')
    control=USVControlSystem('test',guidance_law='LOS',control_law=law)
    initial=np.array([0.,0.,0.,*points[0],0.])
    control.reset(initial);control.navigation_checks_enabled=True
    try:
        preview=planner.preview(initial,[],control.mpc.N,.1,.1)
        assert np.asarray(preview).shape==(control.mpc.N+1,6)
        control.tracking_reference_preview=preview
        result=control.control('test',tuple(preview[0,3:5]),tuple(preview[1,3:5]))
        assert np.isfinite([result['pwml'],result['pwmr'],result['x'],result['y']]).all()
    finally:
        if hasattr(planner,'close'):planner.close()


def test_watchdog_and_pwm_range_request_neutral(app):
    sends=[]
    class Transport:
        def send_message(self,message,ip,port):sends.append(message);return True
    class Manager:
        def get_usv_info(self,key):return dict(ip='127.0.0.1',port=7021)
    command=CommandManager(Transport(),Manager())
    command.set_avoidance_enabled(True)
    assert command.send_control_command('test',2500,1500) is False
    assert sends[-1]=='1500,1500'
    command.arm_live(['test'])
    try:
        command._live_deadline=time.monotonic()-1.
        limit=time.monotonic()+1.
        while command.live_fault is None and time.monotonic()<limit:time.sleep(.01)
        assert command.live_fault is not None
        assert sends[-1]=='1500,1500'
    finally:command.disarm_live()


def test_mocap_rejects_stale_samples(app):
    capture=MotionCapture();capture.avoidance_enabled=True;now=time.time()
    for stamp,x in [(now-.1,0.),(now,.01)]:
        capture.store_pose('test',dict(x=x,y=0.,z=0.,heading=0.,timestamp=stamp))
    sample=capture.get_live_sample('test',.3)
    assert len(sample['state'])==6
    with patch('MotionCapture.time.time',return_value=now+1.):
        with pytest.raises(ValueError):capture.get_live_sample('test',.3)


def test_package_command_checks_and_watchdog_are_inactive_when_off(app):
    sends=[]
    class Transport:
        def send_message(self,message,ip,port):sends.append(message);return True
    class Manager:
        def get_usv_info(self,key):return dict(ip='127.0.0.1',port=7021)
    command=CommandManager(Transport(),Manager())
    # Fake transport only: verify the pre-merge formatting, without clipping or rounding.
    assert command.send_control_command('test',2001.25,1499.75)
    assert sends==['2001.25,1499.75']
    with patch('CommandManager.threading.Thread') as thread:
        command.arm_live(['test'])
        thread.assert_not_called()
    command.disarm_live()
    assert len(sends)==1


def test_off_mode_uses_original_pose_without_package_age_or_ready_checks(app):
    capture=MotionCapture();stamp=time.time()-100.
    capture.latest_pose_data['USV1']=dict(x=.1,y=.2,z=0.,heading=.3,timestamp=stamp)
    capture.velocity_data['USV1']=dict(u=.4,v=.5,V=.64,r=.6,ready=False)
    sample=capture.get_live_sample('USV1',.001)
    np.testing.assert_allclose(sample['state'],[.4,.5,.6,.1,.2,.3])
    with patch.object(capture,'get_body_pose',side_effect=AssertionError('unexpected obstacle capture')):
        capture.capture_obstacles(0)
    capture.avoidance_enabled=True
    with pytest.raises(ValueError):capture.get_live_sample('USV1',.001)


def test_geometry_is_original_until_avoidance_is_enabled(app):
    from TrajectoryPlotWidget import TrajectoryPlotWidget
    plot=TrajectoryPlotWidget()
    try:
        plot.traj_type='SIN';plot.x_coeff=1.4;plot.y_coeff=1.2
        plot.x_offset=.1;plot.y_offset=.05
        np.testing.assert_allclose(plot.calculate_point(0.),[-1.45,.1])
        plot.set_avoidance_enabled(True)
        np.testing.assert_allclose(plot.calculate_point(0.),[-1.4,.05])
        plot.set_avoidance_enabled(False)
        np.testing.assert_allclose(plot.calculate_point(0.),[-1.45,.1])
    finally:plot.close()


@pytest.mark.parametrize('law',['PID','Backstepping','ADRC','NMPC'])
def test_avoidance_is_explicit_and_independent_of_control_law(app,law):
    from USVManager import USVManager
    from TrajectoryPlotWidget import TrajectoryPlotWidget
    manager=USVManager();manager.set_law('LOS',law)
    assert manager.register_usv('USV1','127.0.0.1')
    plot=TrajectoryPlotWidget(usv_manager=manager)
    try:
        plot.set_usvs({'USV1':(0.,0.,0.)})
        plot.set_single_vessel_mode(True)
        plot.set_control_law(law)
        plot.enable_dynamics(True)
        plot.traj_type='椭圆'
        assert not plot.avoidance_enabled
        assert not plot._online_reference_enabled()
        system=manager.get_control_system('USV1')
        # Intentionally outside the pool, with a displayed obstacle at the boat.
        # Plain tracking must not execute either of the avoidance guards.
        system.dynamics.set_state([0.,0.,0.,3.,0.,0.])
        obstacle=CircleObstacle('visible',radius=.05,position=(3.,0.))
        result=plot._control_with_terminal('USV1',(3.01,0.),(3.02,0.),obstacles=[obstacle])
        assert np.isfinite([result['pwml'],result['pwmr']]).all()
        assert not system.navigation_checks_enabled
        with patch.object(plot,'_prepare_tracking_plan',side_effect=AssertionError('unexpected avoidance planning')):
            plot.start_drawing()
            plot.animation_timer.stop()
            plot._update_animation_checked()
        assert plot.is_drawing
        plot.stop_drawing()
        plot.set_avoidance_enabled(True)
        assert system.current_control==law
        assert plot._online_reference_enabled()
        with pytest.raises(ValueError,match='边界'):
            plot._control_with_terminal('USV1',(3.01,0.),(3.02,0.))
        plot.set_avoidance_enabled(False)
        assert not system.navigation_checks_enabled
        assert system.tracking_reference_preview is None
    finally:
        plot.animation_timer.stop();plot.close()


def test_main_window_keeps_controls_and_exposes_avoidance(app,tmp_path):
    import MainWindow as module
    # Patch hardware entry points before construction; never launch the network.
    with patch.object(module.MainWindow,'start_udp_server'), \
         patch.object(module.MainWindow,'start_motion_capture'), \
         patch.object(module.MainWindow,'load_config'), \
         patch.object(module,'time') as clock:
        clock.time.side_effect=time.time
        window=module.MainWindow()
    window.config_file=tmp_path/'config.ini'
    try:
        for name in ('PID','NMPC','Backstepping','ADRC'):
            assert window.ui.ControlLaw_Sel.findText(name)>=0
        for name in ('三叶草','四叶草'):
            assert window.ui.cb_Trajectory_type.findText(name)>=0
        assert window.static_algorithm_combo.count()>=3
        assert hasattr(window,'dynamic_mode_checkbox')
        assert hasattr(window,'mocap_obstacle_checkbox')
        assert window.trajectory_plot.terminal_mode_selector.count()==3
        assert window.standard_encounter_panel is not None
        assert not window.avoidance_checkbox.isChecked()
        assert not window.static_algorithm_combo.isEnabled()
        assert not window.command_manager.avoidance_enabled
        assert not window.motion_capture.avoidance_enabled
        assert not window.usv_manager.avoidance_enabled
        assert not window.passive_pose_timer.isActive()
        assert not window.single_vessel_group.exclusive()
        assert not window.live_pulse_button.isEnabled()
        with patch.object(window.motion_capture,'get_live_sample',side_effect=AssertionError('unexpected package monitoring')):
            window.refresh_passive_pose_display()
        selected=window.ui.ControlLaw_Sel.currentText()
        window.avoidance_checkbox.setChecked(True)
        assert window.static_algorithm_combo.isEnabled()
        assert window.trajectory_plot.avoidance_enabled
        assert window.command_manager.avoidance_enabled
        assert window.motion_capture.avoidance_enabled
        assert window.passive_pose_timer.isActive()
        assert window.ui.ControlLaw_Sel.currentText()==selected
        encounter=window.standard_encounter_panel
        encounter.encounter.setCurrentIndex(encounter.encounter.findData('head_on'))
        encounter.load()
        assert encounter.active
        window.avoidance_checkbox.setChecked(False)
        assert not window.static_algorithm_combo.isEnabled()
        assert not encounter.active
        assert not window.trajectory_plot.dynamic_avoidance_enabled
        assert not window.command_manager.avoidance_enabled
        assert not window.motion_capture.avoidance_enabled
        assert not window.passive_pose_timer.isActive()
        assert not window.single_vessel_group.exclusive()
        assert window.ui.ControlLaw_Sel.currentText()==selected
        window.trajectory_plot.trajectory_started.emit('started')
        assert window.ui.cb_USV_1.isEnabled()
        window.trajectory_plot.trajectory_started.emit('stopped')
        assert len(window.adrc_controls)==5
        assert window.usv_manager.register_usv('USV5','127.0.0.1')
        spin=window.adrc_controls['USV5']['SPEED_BANDWIDTH']
        spin.setValue(1.3)
        system=window.usv_manager.get_control_system('USV5')
        assert system.adrc.SPEED_BANDWIDTH==1.3
        assert system.clone_for_simulation().adrc.SPEED_BANDWIDTH==1.3
        window.resize(1707,950);window.show();app.processEvents()
        output=Path(__file__).resolve().parents[1]/'outputs/hebing_backup/merged_ui.png'
        output.parent.mkdir(parents=True,exist_ok=True)
        assert window.grab().save(str(output))
    finally:
        window.close();app.processEvents()
