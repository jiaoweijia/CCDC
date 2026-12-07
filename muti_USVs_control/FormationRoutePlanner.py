"""[USV2启动几何修复 2026-10-27] Local rigid rotation around a verified leader path.

Keep the original leader curve and member offsets as nominal references.
When independent detours would intersect, rotate the whole nominal formation
near obstacles; rotation preserves every simultaneous pair distance exactly.
Only references are planned here; actual vessel state is never projected.
"""
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import minimize
from PoolSafety import HULL_RADIUS,hull_wall_clearance


def surface_distance(points,obstacle):
    q=np.asarray(points)-obstacle.position
    if hasattr(obstacle,'radius'):return np.linalg.norm(q,axis=-1)-obstacle.radius
    a=getattr(obstacle,'angle',0.);c,s=np.cos(a),np.sin(a)
    local=np.stack((q[...,0]*c+q[...,1]*s,-q[...,0]*s+q[...,1]*c),axis=-1)
    return np.linalg.norm(np.maximum(abs(local)-[obstacle.width/2,obstacle.height/2],0),axis=-1)


class FormationRoute:
    def __init__(self,phases,leader,nominal,obstacles,closed=True,angle_step_deg=2.):
        self.start,self.end=float(phases[0]),float(phases[-1]);self.closed=closed
        # [三船六类轨迹验证 2026-10-30] 先用原2°网格；三船窄角通道可重试0.5°。
        # 角度范围和每站最大6°变化保持不变，不靠缩小原圆弥补离散搜索误拒。
        grid=np.deg2rad(np.arange(-100.,100.1,angle_step_deg));zero=len(grid)//2
        span=max(1,int(round(6./angle_step_deg)))
        self.rotation_grid_step_deg=float(angle_step_deg)
        relative=nominal-nominal[:,:1,:]
        c,s=np.cos(grid),np.sin(grid)
        x=relative[:,None,:,0]*c[None,:,None]-relative[:,None,:,1]*s[None,:,None]
        y=relative[:,None,:,0]*s[None,:,None]+relative[:,None,:,1]*c[None,:,None]
        trial=leader[:,None,None,:]+np.stack((x,y),axis=-1)
        # [圆形编队池界修复 2026-10-28] 起点保持实有摆船位置；从实有裕度C2接到常规2.5cm。
        # 固定端点不能跳变到更大的裕度，仍保留5mm物理底线和后续密集验证。
        station=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(leader,axis=0),axis=1))]
        join=np.minimum(station,station[-1]-station) if closed else station
        q=np.clip(join/.40,0.,1.);blend=10*q**3-15*q**4+6*q**5
        start_margin=max(.005,min(.025,float(hull_wall_clearance(trial[0,zero]).min())))
        margins=start_margin+(.025-start_margin)*blend
        self.wall_margin=CubicSpline(phases,margins,bc_type='periodic' if closed else 'natural')
        feasible=np.all(hull_wall_clearance(trial)>=margins[:,None,None]-1e-10,axis=-1)
        for obstacle in obstacles:feasible&=np.all(surface_distance(trial,obstacle)>=HULL_RADIUS+.04,axis=-1)
        ds=float(np.linalg.norm(np.diff(leader,axis=0),axis=1).mean())
        active=~feasible[:,zero]
        # Leave room for a C2 rotation in/out, but lock the distant original formation.
        radius=min(len(phases)-1,max(1,int(np.ceil(.40/max(ds,1e-6)))))
        padded=np.r_[active[-radius:],active,active[:radius]] if closed else np.pad(active,(radius,radius))
        active=np.convolve(padded,np.ones(2*radius+1),'same')[radius:-radius]>0
        feasible[~active,:]=False
        feasible[~active,zero]=True
        feasible[0,:]=False;feasible[0,zero]=True
        # [全轨迹统一规划 2026-10-28] 可行的开放终点恢复原编队朝向，避免停在绕行偏移上。
        restore_endpoint=closed or bool(feasible[-1,zero])
        if restore_endpoint:feasible[-1,:]=False;feasible[-1,zero]=True
        # Startup still has to pass the actual hull tests, never force an unsafe endpoint.
        if hull_wall_clearance(trial[0,zero]).min()<.005 or any(surface_distance(trial[0,zero],o).min()<HULL_RADIUS+.01 for o in obstacles):
            raise ValueError('编队共同绕行起点没有足够净空')
        previous=np.full(feasible.shape,-1,dtype=np.int16);cost=np.full(len(grid),np.inf);cost[zero]=0.
        idx=np.arange(len(grid));step=float(grid[1]-grid[0])
        for i in range(1,len(phases)):
            options=[]
            for delta in range(-span,span+1):
                source=idx-delta;valid=(source>=0)&(source<len(grid));v=np.full(len(grid),np.inf)
                v[valid]=cost[source[valid]]+.02*(delta*step/max(ds,1e-6))**2
                options.append(v)
            options=np.asarray(options);which=np.argmin(options,axis=0)
            previous[i]=idx-(which-span);cost=options[which,idx]+grid**2;cost[~feasible[i]]=np.inf
            if not np.isfinite(cost).any():raise ValueError(f'编队在原轨迹进度{i/(len(phases)-1):.1%}没有连续旋转通道')
        j=zero if restore_endpoint else int(np.argmin(cost));selected=np.zeros(len(phases),dtype=int);selected[-1]=j
        if not np.isfinite(cost[j]):raise ValueError('编队绕行无法接回原朝向')
        for i in range(len(phases)-1,0,-1):selected[i-1]=previous[i,selected[i]]
        bounds=[]
        for row,j in zip(feasible,selected):
            lo=hi=int(j)
            while lo>0 and row[lo-1]:lo-=1
            while hi<len(grid)-1 and row[hi+1]:hi+=1
            bounds.append((float(grid[lo]),float(grid[hi])))
        w1=.02/max(ds,1e-6)**2;w2=.003/max(ds,1e-6)**4
        def objective(a):
            d1=np.diff(a);d2=np.diff(a,n=2)
            value=float(a@a+w1*(d1@d1)+w2*(d2@d2));gradient=2*a.copy()
            gradient[:-1]-=2*w1*d1;gradient[1:]+=2*w1*d1
            gradient[:-2]+=2*w2*d2;gradient[1:-1]-=4*w2*d2;gradient[2:]+=2*w2*d2
            return value,gradient
        solution=minimize(objective,grid[selected],jac=True,bounds=bounds,method='L-BFGS-B',
                          options={'maxiter':2500,'ftol':1e-12,'gtol':1e-6,'maxcor':30})
        self.rotation=CubicSpline(phases,solution.x,bc_type='periodic' if closed else 'natural')
        self.leader_delta=CubicSpline(phases,leader-nominal[:,0,:],axis=0,bc_type='periodic' if closed else 'natural')
        self.max_rotation_deg=float(np.rad2deg(abs(solution.x).max()))
        self.optimization_success=bool(solution.success)

    def point(self,phase,nominal,leader_nominal):
        p=self.start+(phase-self.start)%(self.end-self.start) if self.closed else float(np.clip(phase,self.start,self.end))
        a=float(self.rotation(p));c,s=np.cos(a),np.sin(a);q=np.asarray(nominal)-leader_nominal
        return np.asarray(leader_nominal)+self.leader_delta(p)+[q[0]*c-q[1]*s,q[0]*s+q[1]*c]
