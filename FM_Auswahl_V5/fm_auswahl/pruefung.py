"""Geometry in metres, angles in radians. No ROS dependencies."""
import numpy as np
from dataclasses import dataclass

@dataclass(frozen=True)
class Config:
    radius: float = .472  # provisional effective radius, including prior allowance
    margin: float = 0.
    stop: float = .15
    gap: float = .35
    def __post_init__(self):
        if not np.isfinite([self.radius,self.margin,self.stop,self.gap]).all() or min(self.radius,self.stop,self.gap)<=0 or self.margin<0:
            raise ValueError("Invalid configuration")
    @property
    def limit(self):
        return self.radius+self.margin

def norm(x):
    return np.sqrt(np.sum(x*x,axis=-1))

def clean(path):
    p=np.asarray(path,float)
    if p.ndim!=2 or p.shape[1]!=2 or not len(p) or not np.isfinite(p).all():
        raise ValueError("invalid XY")
    return p[np.r_[True,norm(np.diff(p,axis=0))>1e-8]]

def metrics(p):
    d=np.diff(p,axis=0)
    lengths=norm(d)
    if not len(d) or np.any(lengths<=0):
        raise ValueError("degenerate path")
    yaw=np.unwrap(np.arctan2(d[:,1],d[:,0]))
    turns=np.diff(yaw)
    energy=np.sum(turns**2/((lengths[1:]+lengths[:-1])/2))
    return dict(length=float(lengths.sum()),heading=float(abs(yaw[0])),
                max_turn=float(np.max(abs(turns),initial=0)),energy=float(energy))

def points_distance(p,cloud):
    """Minimum over all closed segments, including the first one."""
    best=np.inf
    a=p[:-1,None,:]
    d=np.diff(p,axis=0)[:,None,:]
    for i in range(0,len(cloud),512):
        q=cloud[None,i:i+512,:]-a
        t=np.clip(np.einsum('ijk,ijk->ij',q,d)/np.sum(d*d,axis=2),0,1)
        r=q-t[:,:,None]*d
        best=min(best,np.einsum('ijk,ijk->ij',r,r).min())
    return float(np.sqrt(best))

def rect_distance(p,boxes):
    """Oriented boxes (cx,cy,yaw,length,width). Slabs and vertex-edge distances."""
    b=np.asarray(boxes,float)
    if b.ndim!=2 or b.shape[1]!=5 or not len(b) or not np.isfinite(b).all() or np.any(b[:,3:]<=0):
        raise ValueError("invalid scene")
    c,s=np.cos(b[:,2]),np.sin(b[:,2])
    x,y=(p[:,None,:]-b[:,:2]).transpose(2,0,1)
    q=np.stack([x*c+y*s,y*c-x*s],axis=-1)
    h=b[:,3:]/2
    a,d=q[:-1],np.diff(q,axis=0)
    denom=np.where(d==0,1,d)
    u,v=(-h-a)/denom,(h-a)/denom
    low=np.where(d==0,-np.inf,np.minimum(u,v))
    high=np.where(d==0,np.inf,np.maximum(u,v))
    parallel_out=np.any((d==0)&(abs(a)>h),axis=-1)
    if np.any((np.maximum(0,low.max(-1))<=np.minimum(1,high.min(-1)))&~parallel_out):
        return 0.
    best=norm(np.maximum(abs(q)-h,0)).min()
    if len(p)==1: return float(best)
    for signs in [(1,1),(1,-1),(-1,1),(-1,-1)]:
        r=h*signs-a
        t=np.clip((r*d).sum(-1)/(d*d).sum(-1),0,1)
        best=min(best,norm(r-t[:,:,None]*d).min())
    return float(best)

def scan_cloud(ranges,start,step,rmin,rmax,pose):
    """Require a full scan. Mark gaps via angular bins in sensor coordinates."""
    r=np.asarray(ranges,float)
    if r.ndim!=1 or not np.isfinite([start,step,rmin,rmax,*pose]).all() or not 0<=rmin<rmax or not 6.1<abs(step)*len(r)<6.5:
        raise ValueError("SCAN_GEOMETRIE")
    hit=np.isfinite(r)&(r>=rmin)&(r<=rmax)&(r>0)
    if hit.mean()<.3:
        raise ValueError("SCAN_LUECKEN")
    x,y,yaw=pose
    theta=(start+step*np.where(hit)[0]+yaw)%(2*np.pi)
    xy=np.column_stack([np.cos(theta),np.sin(theta)])*r[hit,None]+[x,y]
    # Nearest range in each 3 degree sector, missing sectors stay unknown.
    bins=np.full(120,np.inf)
    np.minimum.at(bins,(theta*120/(2*np.pi)).astype(int)%120,r[hit])
    return xy,(np.array([x,y]),bins)

def visible(p,view,radius):
    # Probe the swept disk beyond the initial footprint. Heuristic, no free-space guarantee.
    origin,bins=view
    a=np.linspace(0,2*np.pi,32,endpoint=False)
    ring=radius*np.column_stack([np.cos(a),np.sin(a)])
    q=(p[:,None,:]+ring).reshape(-1,2)
    q=q[norm(q)>radius+1e-6]-origin
    idx=np.floor(np.arctan2(q[:,1],q[:,0])*120/(2*np.pi)).astype(int)%120
    return bool(np.all(np.isfinite(bins[idx])&(bins[idx]>=norm(q))))

def select(paths,goal,cloud,cfg=Config(),view=None):
    """Single batch from one scan, same goal. Return index or None and diagnostics."""
    goal=np.asarray(goal,float)
    cloud=np.asarray(cloud,float)
    if goal.shape!=(2,) or not np.isfinite(goal).all() or cloud.ndim!=2 or cloud.shape[1]!=2 or not len(cloud) or not np.isfinite(cloud).all():
        raise ValueError("invalid goal or cloud")
    rows=[]
    for raw in paths:
        row={'status':'INVALID'}
        rows.append(row)
        try:
            p=clean(raw)
        except (ValueError,TypeError):
            continue
        p=clean(np.vstack(([0.,0.],p)))
        row['path']=p
        if norm(goal)<=cfg.stop or norm(p).max()<=cfg.stop:
            row['status']='STOP'
            continue
        if norm(np.diff(p,axis=0)).max()>cfg.gap:
            row['status']='GAP'
            continue
        # Endpoint jitter should not dominate the turn score. Check the full path below.
        end=len(p)-1
        while end>1 and norm(p[end-1]-p[-1])<.04:
            end-=1
        row.update(metrics(p[:end+1]))
        row["length"]=float(norm(np.diff(p,axis=0)).sum())
        # Returns outside a bounding box cannot affect capped clearance cost.
        pad=cfg.limit+.5
        local=cloud[np.all((cloud>=p.min(0)-pad)&(cloud<=p.max(0)+pad),axis=1)]
        dist=points_distance(p,local)
        row['clearance_capped']=min(.5,dist-cfg.limit)
        if dist<=cfg.limit+1e-9:
            row['status']='COLLISION'
            continue
        if view is not None and not visible(p,view,cfg.limit):
            row['status']='UNKNOWN'
            continue
        progress=float(norm(goal)-norm(goal-p[-1]))
        costs=[np.clip(.5-progress/4,0,1),1-row['clearance_capped']/.5,
               row['energy']/(row['energy']+5),row['heading']/np.pi]
        row.update(status='OK',progress=progress,score=float(np.dot(costs,[.45,.30,.15,.10])))
    # Conservative demo policy: a stop candidate vetoes motion.
    if any(r['status']=='STOP' for r in rows):
        return None,rows
    return min((i for i,r in enumerate(rows) if r['status']=='OK'),key=lambda i:rows[i]['score'],default=None),rows
