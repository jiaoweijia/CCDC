"""Rose geometry, pool envelope, formation and terminal-preview checks; no hardware."""
import os,sys,unittest
from pathlib import Path
from types import SimpleNamespace
os.environ['QT_QPA_PLATFORM']='offscreen'
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'muti_USVs_control'))
import numpy as np
from PySide6.QtWidgets import QApplication
from TrajectoryPlotWidget import TrajectoryPlotWidget
APP=QApplication.instance() or QApplication([])

class CloverTests(unittest.TestCase):
    def widget(self,kind):
        w=TrajectoryPlotWidget();self.addCleanup(w.close);self.addCleanup(w.animation_timer.stop)
        w.traj_type=kind;w.x_coeff=1.4;w.y_coeff=1.2;w.omega_val=.5
        return w

    def inside(self,w,points):
        a=np.asarray(points);xmin,xmax,ymin,ymax=w.POOL_BOUNDS;m=w.CLOVER_MARGIN
        self.assertTrue(np.all(np.isfinite(a)))
        self.assertTrue(np.all(a[:,0]>=xmin+m-1e-10));self.assertTrue(np.all(a[:,0]<=xmax-m+1e-10))
        self.assertTrue(np.all(a[:,1]>=ymin+m-1e-10));self.assertTrue(np.all(a[:,1]<=ymax-m+1e-10))

    def test_shape_leaf_count_and_single_closed_period(self):
        for kind,expected in [('三叶草',3),('四叶草',4)]:
            w=self.widget(kind);a,b,cx,cy,_=w.clover_geometry()
            phase=np.linspace(0,2*np.pi,2400,endpoint=False)
            points=np.array([w.calculate_point(t/w.omega_val) for t in phase])
            radius=np.linalg.norm((points-[cx,cy])/[a,b],axis=1)
            peaks=(radius>np.roll(radius,1))&(radius>np.roll(radius,-1))
            self.assertEqual(int(peaks.sum()),expected)
            np.testing.assert_allclose(w.calculate_point(0),w.calculate_point(2*np.pi/w.omega_val),atol=1e-12)
            self.inside(w,points)

    def test_large_parameters_and_rotating_formations_stay_inside(self):
        for kind in ('三叶草','四叶草'):
            w=self.widget(kind);w.x_coeff=100.;w.y_coeff=80.;w.x_offset=100.;w.y_offset=-100.
            w.usv_offsets={'USV1':(10.,20.,0.),'USV2':(-5.,4.,50.)}
            w.exchange_control_enabled=True;w.exchange_biases={'USV1':(-30.,10.)};w.exchange_biases_from={'USV1':(10.,20.)}
            points=[]
            for t in np.linspace(-20,40,600):
                x,y=w.calculate_point(t);heading=w.calculate_leader_direction(t)
                for xb,yb in [(10,20),(-5,4),(-30,10)]:
                    bx,by=w.trajectory_bias(xb,yb)
                    dx=bx*np.cos(heading)-by*np.sin(heading);dy=bx*np.sin(heading)+by*np.cos(heading)
                    points.append((x+dx,y+dy))
                    # Initialization uses explicit unscaled formation offsets.
                    rawx=xb*np.cos(heading)-yb*np.sin(heading);rawy=xb*np.sin(heading)+yb*np.cos(heading)
                    np.testing.assert_allclose((x+dx,y+dy),w.calculate_point(t,x_offset=w.x_offset+rawx,y_offset=w.y_offset+rawy),atol=1e-12)
            self.inside(w,points)

    def test_preview_and_drawing_share_bounded_geometry(self):
        for kind in ('三叶草','四叶草'):
            w=self.widget(kind);w.usv_offsets={'USV1':(.4,.2,30.)};w.x_offset=3.;w.y_offset=-2.
            w.exchange_control_enabled=True;w.exchange_time=1.;w.exchange_time_threshold=1.;w.exchange_duration_threshold=2.
            w.exchange_biases={'USV1':(-.3,.1)};w.exchange_biases_from={'USV1':(.4,.2)}
            system=SimpleNamespace(mpc=SimpleNamespace(N=10,T=.1))
            for t in np.linspace(0,14,70):
                w.current_t=t
                preview=w._ellipse_preview('USV1',system)
                self.inside(w,preview['X'][:,3:5])
            w.draw_static_trajectory();x,y=w.static_curve.getData();self.inside(w,np.column_stack([x,y]))

    def test_existing_ellipse_is_unchanged(self):
        w=self.widget('椭圆');w.x_offset=.1;w.y_offset=.05
        for t in (0,.2,3.):
            np.testing.assert_allclose(w.calculate_point(t),(1.4*np.sin(.5*t)+.1,.6*np.cos(.5*t)+.05))
            self.assertEqual(w.trajectory_bias(.2,-.3),(.2,-.3))

    def test_designer_lists_both_new_options(self):
        import xml.etree.ElementTree as ET
        form=ET.parse(Path(__file__).resolve().parent.parent/'muti_USVs_control/form.ui')
        combo=form.find(".//widget[@name='cb_Trajectory_type']")
        values=[s.text for s in combo.findall('./item/property/string')]
        self.assertIn('三叶草',values);self.assertIn('四叶草',values)

if __name__=='__main__':unittest.main(verbosity=2)
