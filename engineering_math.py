"""Independent standard DH model, geometric Jacobian, pose IK and quintic profiles.
All internal angles radians; linear dimensions metres. No MuJoCo dependency.
"""
import numpy as np
from scipy.spatial.transform import Rotation

ALPHA = np.array([np.pi/2,0,0,np.pi/2,-np.pi/2,0])
# columns a, d, alpha. Menagerie dimensions derived from upstream ur5e.xml.
NOMINAL = np.column_stack(([0,-.425,-.3922,0,0,0],[.1625,0,0,.1333,.0997,.0996],ALPHA))
MENAGERIE = np.column_stack(([0,-.425,-.392,0,0,0],[.163,0,0,.134,.1,.1],ALPHA))

def dh(theta,a,d,alpha):
    c,s,ca,sa=np.cos(theta),np.sin(theta),np.cos(alpha),np.sin(alpha)
    return np.array([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],[0,sa,ca,d],[0,0,0,1.]])

def frames(q, table=MENAGERIE):
    result=[np.eye(4)]
    for qi, (a,d,alpha) in zip(np.asarray(q).reshape(6),table):
        result.append(result[-1]@dh(qi,a,d,alpha))
    return result

def fk(q,table=MENAGERIE):
    return frames(q,table)[-1]

def jacobian(q,table=MENAGERIE):
    T=frames(q,table); p=T[-1][:3,3]
    return np.column_stack([np.r_[np.cross(t[:3,2],p-t[:3,3]),t[:3,2]] for t in T[:-1]])

def error(T,target):
    return np.r_[target[:3,3]-T[:3,3],Rotation.from_matrix(target[:3,:3]@T[:3,:3].T).as_rotvec()]

def ik(target,seed,limits,table=MENAGERIE,iterations=250):
    q=np.clip(np.array(seed,dtype=float),limits[:,0],limits[:,1]); W=np.diag([1,1,1,.25,.25,.25])
    for i in range(iterations):
        e=error(fk(q,table),target)
        if np.linalg.norm(e[:3])<1e-5 and np.linalg.norm(e[3:])<1e-4: return q,True,i
        J=W@jacobian(q,table); ew=W@e
        delta=J.T@np.linalg.solve(J@J.T+.008**2*np.eye(6),ew)
        delta*=min(1,.15/max(np.max(np.abs(delta)),1e-15))
        # Backtrack to reduce weighted residual and respect joint limits.
        cost=np.linalg.norm(ew)
        for scale in [1,.5,.25,.125,.0625]:
            candidate=np.clip(q+scale*delta,limits[:,0],limits[:,1])
            if np.linalg.norm(W@error(fk(candidate,table),target))<cost:
                q=candidate; break
        else: return q,False,i+1
    return q,False,iterations

def quintic(q0,q1,t,T):
    if T<=0: raise ValueError('Duration must be positive')
    s=np.clip(t/T,0,1); d=np.asarray(q1)-q0
    return (q0+d*(10*s**3-15*s**4+6*s**5),d*(30*s**2-60*s**3+30*s**4)/T,d*(60*s-180*s**2+120*s**3)/T**2)

def self_test():
    rng=np.random.default_rng(42); limits=np.tile([-3.,3.],(6,1)); maximum=0
    for _ in range(25):
        q=rng.uniform(-2,2,6); J=jacobian(q); fd=np.zeros((6,6)); eps=1e-6
        for i in range(6):
            delta=np.eye(6)[i]*eps; a,b=fk(q-delta),fk(q+delta)
            fd[:,i]=error(a,b)/(2*eps)
        maximum=max(maximum,np.max(np.abs(J-fd)))
        assert np.allclose(J,fd,atol=1e-7)
        assert np.allclose(fk(q)[:3,:3].T@fk(q)[:3,:3],np.eye(3))
        sol,ok,_=ik(fk(q),q+rng.normal(0,.02,6),limits)
        assert ok, 'Local pose IK failed'
    for t,expected in [(0,np.zeros(6)),(3,np.ones(6))]:
        q,v,a=quintic(np.zeros(6),np.ones(6),t,3)
        assert np.allclose(q,expected) and np.allclose(v,0) and np.allclose(a,0)
    print('PASS: independent FK rotations, 25 Jacobian checks, 25 local IK checks, quintic endpoints.')
    print('Maximum Jacobian finite-difference error:',maximum)
    print('Nominal zero-pose T:\n',fk(np.zeros(6),NOMINAL))
    print('Menagerie zero-pose T:\n',fk(np.zeros(6)))

if __name__=='__main__': self_test()
