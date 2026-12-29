"""Longitudinal feedback for a straight, surveyed stair approach."""
import math
import numpy as np
from .tristar import R,TIRE,CORNERS
from .sensor_extrinsics import load_sensor_extrinsics


def depth_range(depth_m, intrinsics, mount, section):
    """Fit visible vertical risers from the central optical strip, in metres."""
    fx,fy,cx,cy=intrinsics
    height,width=depth_m.shape
    u=np.arange(width)-cx
    v=np.arange(height)-cy
    x=depth_m+mount[0]
    y=mount[1]-depth_m*(u/fx)
    z=mount[2]-depth_m*(v[:,None]/fy)
    # On the entry flight the first face is below the D455 field of view.
    # Check both following faces against the surveyed 300 mm tread pitch.
    bands=[(.055,.150,.30),(.20,.29,.60)] if section=='entry' else [(.055,.150,0.)]
    ranges=[]
    for lo,hi,offset in bands:
        mask=np.isfinite(x)&(depth_m>.05)&(abs(y)<.18)&(z>lo)&(z<hi)
        if mask.sum()<32:
            return None
        xx,yy=x[mask],y[mask]
        median=np.median(xx)
        ok=abs(xx-median)<.009
        if ok.mean()<.8 or np.ptp(yy[ok])<.20:
            return None
        # Reject skewed or non-planar faces.
        if abs(np.polyfit(yy[ok],xx[ok],1)[0])>.035:
            return None
        ranges.append(float(median-offset))
    if np.ptp(ranges)>.008:
        return None
    return float(np.mean(ranges))


def simulate_depth(m,d):
    """Sample every eighth ray of the configured D455 in the physics scene."""
    import mujoco as mj
    cfg=load_sensor_extrinsics()
    cam=cfg['cameras']['d455_848x480']
    p=np.array(cfg['frames']['d455_optical_link']['xyz_m'])
    fx,fy,cx,cy=K=np.array([cam[k] for k in ('fx','fy','cx','cy')])/8
    v,u=np.indices((60,106))
    rays=np.stack((np.ones_like(u),-(u-cx)/fx,-(v-cy)/fy),axis=-1).reshape(-1,3)
    norm=np.linalg.norm(rays,axis=1)
    b=d.body('base_link')
    rot=b.xmat.reshape(3,3)
    direction=(rays/norm[:,None])@rot.T
    dist=np.empty(len(norm))
    mj.mj_multiRay(m,d,b.xpos+rot@p,direction.ravel(),np.ones(6,np.uint8),1,-1,
                   np.empty(len(norm),np.int32),dist,None,len(norm),cam['far_m'])
    depth=(dist/norm).reshape(v.shape)
    depth[depth<cam['near_m']]=np.nan
    return np.round(depth,3),K,p


class WheelFeedback:
    """Integrate loaded tire travel minus wheel-centre motion relative to the body."""
    def __init__(self,m):
        names=['wheel_'+n for n in ('front_left','front_right','rear_left','rear_right')]
        names+=[f'tri_{c}_wheel_{j}' for c in CORNERS for j in range(3)]
        names+=['star_'+c for c in CORNERS]+['bank_'+c for c in CORNERS]
        self.idx=[m.joint(n+'_joint').qposadr[0] for n in names]
        self.x=self.pitch=0.
        self.previous=None
        self.velocity=0.
        self.z=float(m.site("br_imu").pos[2])

    def update(self,q,gyro_y,loads,dt,accel):
        # Rotate the specific force to horizontal and remove IMU lever-arm motion.
        self.velocity+=(math.cos(self.pitch)*accel[0]-math.sin(self.pitch)*accel[2])*dt
        self.pitch-=gyro_y*dt
        p=self.pitch
        main,tires,star,bank=q[:4],q[4:16],q[16:20],q[20:24]
        side=np.array([1,1,-1,-1])
        a=star[:,None]-np.arange(3)*(math.tau/3)-p
        hub=.30*side*math.cos(p)-(.15-bank)*math.sin(p)
        travel=np.empty(16)
        travel[:4]=.054*(main-p)-(.21*side*math.cos(p)+.067*math.sin(p))
        travel[4:]=TIRE*(tires+np.repeat(star-p,3))-(hub[:,None]-R*np.sin(a)).ravel()
        if self.previous is not None:
            weights=np.where(loads>5.,loads,0.)
            if weights.sum()>0:
                wheel_v=float((travel-self.previous)@weights/weights.sum())/dt
                lever=self.z*math.cos(p)*gyro_y
                self.velocity+=min(1.,dt*.15)*(wheel_v+lever-self.velocity)
                self.x+=(self.velocity-lever)*dt
        self.previous=travel
