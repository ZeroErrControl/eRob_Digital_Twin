"""Analytic pen-axis inverse kinematics for the 6R arm in CAD frames (metres, radians)."""
import numpy as np


class IKConvergenceError(ValueError):
    """The chosen kinematic branch cannot reach this target."""


def _unwrap_near(angles,seed):
    continuous=np.unwrap(angles)
    return continuous+2*np.pi*np.rint((seed-continuous[0])/(2*np.pi))


def _bounded_cosine(values,label):
    if np.any(abs(values)>1.+1e-12):
        raise IKConvergenceError(f'Writing path leaves the {label} reach on its continuous branch')
    return np.clip(values,-1.,1.)


def solve_axis_path(points,direction,seed,offset,tool):
    """Return URDF angles. The seed supplies shoulder, elbow and wrist branches."""
    wrist=points-offset[0]-(offset[5,0]+tool[0])*direction
    azimuth=np.arctan2(wrist[:,1],wrist[:,0])
    radius=np.hypot(wrist[:,0],wrist[:,1])
    dx=offset[1:5,0].sum()
    if np.any(radius<1e-12):raise IKConvergenceError('Base yaw is undetermined on this path')
    sign_yaw=np.sign(np.sin(seed[0]-azimuth[0]))
    sign_elbow=np.sign(np.sin(seed[2]))
    sign_wrist=np.sign(np.sin(seed[4]))
    if min(abs(sign_yaw),abs(sign_elbow),abs(sign_wrist))==0.:
        raise IKConvergenceError('Initial configuration requires singular branch selection')
    yaw=_unwrap_near(azimuth+sign_yaw*np.arccos(_bounded_cosine(dx/radius,'base')),seed[0])
    cy,sy=np.cos(yaw),np.sin(yaw)
    direction=np.asarray(direction)
    nx=cy*direction[...,0]+sy*direction[...,1]
    ny=-sy*direction[...,0]+cy*direction[...,1]
    nz=direction[...,2]
    sw=np.hypot(ny,nz)
    if np.any(sw<1e-8):raise IKConvergenceError('The wrist branch crosses an undetermined pen-axis rotation')
    wrist_angle=_unwrap_near(np.arctan2(sign_wrist*sw,nx),seed[4])
    pitch=_unwrap_near(np.arctan2(sign_wrist*nz,sign_wrist*ny),sum(seed[1:4]))
    dz=offset[4,2]+offset[5,2]
    planar_y=-sy*wrist[:,0]+cy*wrist[:,1]-offset[1,1]+dz*np.sin(pitch)
    planar_z=wrist[:,2]-offset[1,2]-dz*np.cos(pitch)
    length1,length2=offset[2,2],offset[3,2]
    cosine=(planar_y**2+planar_z**2-length1**2-length2**2)/(2*length1*length2)
    elbow=_unwrap_near(sign_elbow*np.arccos(_bounded_cosine(cosine,'elbow')),seed[2])
    shoulder=_unwrap_near(np.arctan2(-planar_y,planar_z)-
        np.arctan2(length2*np.sin(elbow),length1+length2*np.cos(elbow)),seed[1])
    forearm=_unwrap_near(pitch-shoulder-elbow,seed[3])
    return np.column_stack((yaw,shoulder,elbow,forearm,wrist_angle,np.full_like(yaw,seed[5])))
