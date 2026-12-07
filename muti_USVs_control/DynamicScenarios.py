"""Deterministic local encounter demos; these are not upstream validated batch fixtures."""
import json
from pathlib import Path
import numpy as np
from Avoidance import MovingContact
from PoolSafety import POOL_BOUNDS

ROOT=Path(__file__).resolve().parent
SCENES={
    'ellipse':dict(type='椭圆',parameters=[1.2,.8,.1,.05,.01],speed=.5),
    'eight':dict(type='8字形',parameters=[1.2,.8,.1,.05,.01],speed=.5),
}
CONTROLLER=dict(N=10,Q=[1.,.01,.01,1000.,1000.,1.],R=[.002,.002],kT=8000,a=.4,motor_power=500)
ENCOUNTERS={'head_on':'对遇','crossing':'交叉','overtaking':'追越'}


def load_specs(encounter,curve):
    if encounter not in ENCOUNTERS or curve not in SCENES:raise ValueError('未知会遇或轨迹类型')
    name='colregs_head_on.json' if encounter=='head_on' else f'colregs_{encounter}_{curve}.json'
    return json.loads((ROOT/'tests/fixtures'/name).read_text(encoding='utf8'))


def curve_frame(plot):
    end=plot.reference_parameter_end()
    phases=np.linspace(0.,end,721)
    points=np.array([plot._nominal_point(t,(0.,0.,0.)) for t in phases])
    arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))]
    tangent=np.gradient(points,axis=0)
    tangent/=np.maximum(np.linalg.norm(tangent,axis=1,keepdims=True),1e-12)
    normal=np.stack((-tangent[:,1],tangent[:,0]),axis=1)
    return end,points,arc,tangent,normal


def make_contacts(plot,specs):
    """721-station interpolation; deterministic local demonstration presets."""
    end,points,arc,tangent,normal=curve_frame(plot)
    length=float(arc[-1]);xmin,xmax,ymin,ymax=POOL_BOUNDS
    contacts=[]
    for index,spec in enumerate(specs):
        station=float(spec['ahead_m'])%length
        base=np.array([np.interp(station,arc,points[:,0]),np.interp(station,arc,points[:,1])])
        t=np.array([np.interp(station,arc,tangent[:,0]),np.interp(station,arc,tangent[:,1])])
        n=np.array([np.interp(station,arc,normal[:,0]),np.interp(station,arc,normal[:,1])])
        radius=float(spec.get('radius_m',.06));position=base+float(spec.get('lateral_m',0.))*n
        if not (xmin+radius<position[0]<xmax-radius and ymin+radius<position[1]<ymax-radius):
            raise ValueError('标准场景的障碍物超出池界')
        heading=np.arctan2(t[1],t[0])+np.deg2rad(spec.get('heading_deg',0.))
        contacts.append(MovingContact(f'moving{index+1}',tuple(float(x) for x in position),radius,
            float(spec.get('speed_mps',.06)),float(heading)))
    return contacts


def configure_window(window,encounter,curve,on_controller_ready=None):
    """Load the local demo profile; the owning UI handles restoration/persistence."""
    plot=window.trajectory_plot
    if not plot.avoidance_enabled:
        raise ValueError('请先勾选“启用避障”，再加载会遇场景')
    if plot.is_drawing:raise ValueError('请先停止实验，再加载另一个场景')
    specs=load_specs(encounter,curve);scene=SCENES[curve]
    window.ui.rb_Simulated_ship.setChecked(True)
    window.ui.ControlLaw_Sel.setCurrentText('NMPC')
    window.ui.GuidenceLaw_Sel.setCurrentText('LOS')
    window.ui.TestProject_Sel.setCurrentText('TTracking')
    window.ui.rb_Infinite_loop.setChecked(True)
    window.mocap_obstacle_checkbox.setChecked(False)
    window.single_vessel_mode_checkbox.setChecked(True)
    window.ui.cb_USV_3.setChecked(True)
    widgets=[window.ui.cb_Trajectory_type]+[getattr(window.ui,f'sb_param_{k}') for k in ('a','b','c','d','w','speed')]
    blocked=[w.blockSignals(True) for w in widgets]
    try:
        widgets[0].setCurrentText(scene['type'])
        for widget,value in zip(widgets[1:],scene['parameters']+[scene['speed']]):widget.setValue(value)
    finally:
        for widget,old in zip(widgets,blocked):widget.blockSignals(old)
    window.update_trajectory_params()
    plot.clear_obstacles();plot.clear_trajectory();plot.enable_dynamics(True)
    plot.animation_interval=100
    control=window.usv_manager.get_control_system('USV3');p=CONTROLLER
    if on_controller_ready is not None:on_controller_ready(control)
    for name,value in (('MpcQ',p['Q'][3]/control.mpc.baseQ[3]),('MpcR',p['R'][0]/control.mpc.baseR[0]),
                       ('MpcT',p['kT']),('Mpca',p['a'])):
        getattr(window.ui,f'ql_{name}_Data_3').setText(str(value))
    control.mpc.N=p['N'];control.mpc.motor_power=p['motor_power']
    contacts=make_contacts(plot,specs)
    window.ui.cb_obs_shape.setCurrentText('圆形')
    window.ui.sb_obs_radius.setValue(contacts[0].radius)
    plot.configure_dynamic_obstacles(contacts=contacts)
    window.dynamic_mode_checkbox.setChecked(True)
    plot.set_dynamic_avoidance(True)
    plot.obstacles_changed.emit(plot.get_obstacle_count())
    return contacts
