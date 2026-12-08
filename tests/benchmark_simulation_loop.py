"""Offline tracking benchmark; no GUI, socket, or physical propulsion."""
import json, sys, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'muti_USVs_control'))
from USVController import USVControlSystem

def point(t, shape):
    a=.22*t
    if shape=='ellipse': return np.array([1.4*np.sin(a),.6*np.cos(a)])
    r=np.cos(2*a)
    return np.array([1.4*r*np.cos(a),.65*r*np.sin(a)])

def run(law, shape, frames=600):
    system=USVControlSystem('benchmark',guidance_law='LOS',control_law=law,mode='simulation')
    p=point(0,shape); v=(point(.1,shape)-p)/.1
    system.reset([0.,0.,0.,p[0]-.15,p[1]-.1,np.arctan2(v[1],v[0])])
    error=[]; ahead=[]; corner_ahead=[]; previous_angle=None; peak=0.; start=time.perf_counter()
    for k in range(frames):
        ref=point(k*.1,shape); following=point((k+1)*.1,shape)
        out=system.control('benchmark',ref,following)
        state=system.get_state()
        if not np.isfinite(state).all():raise ValueError('nonfinite state')
        error.append(float(np.linalg.norm(state[3:5]-following)))
        tangent=following-ref
        tangent=tangent/max(np.linalg.norm(tangent),1e-12)
        ahead.append(max(0.,float((state[3:5]-following)@tangent)))
        angle=np.arctan2(tangent[1],tangent[0])
        if previous_angle is not None:
            rate=np.arctan2(np.sin(angle-previous_angle),np.cos(angle-previous_angle))/.1
            if abs(rate)>.35:corner_ahead.append(ahead[-1])
        previous_angle=angle
        peak=max(peak,abs(out['pwml']),abs(out['pwmr']))
    return dict(rmse=float(np.sqrt(np.mean(np.square(error)))),p95=float(np.percentile(error,95)),
                max_error=max(error),ahead_rms=float(np.sqrt(np.mean(np.square(ahead)))),
                ahead_p95=float(np.percentile(ahead,95)),
                corner_ahead_p95=float(np.percentile(corner_ahead,95)) if corner_ahead else 0.,
                peak_input=peak,seconds=time.perf_counter()-start)

if __name__=='__main__':
    result={}
    for shape in ('ellipse','clover4'):
        result[shape]={}
        for law in ('PID','NMPC','ADRC','Backstepping'):
            try: value=run(law,shape)
            except Exception as exc:value={'failure':str(exc)}
            result[shape][law]=value
            print(shape,law,value,flush=True)
    if len(sys.argv)>1:
        Path(sys.argv[1]).parent.mkdir(parents=True,exist_ok=True)
        Path(sys.argv[1]).write_text(json.dumps(result,indent=2),encoding='utf-8')
