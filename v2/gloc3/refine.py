"""Common *diagnostic* local refinement/gate. No evaluator witness or GT.
Never refine a native-rejected candidate; no search seed supplied externally.
"""
import time
import numpy as np
from scipy.spatial import cKDTree
from geometry import voxel,rigid,transform
class Refiner:
    def __init__(self,m):
        self.m=voxel(m,.15);self.tree=cKDTree(self.m)
    def refine(self,q,T):
        t=time.perf_counter();q=voxel(q,.20,10000);T=np.array(T,dtype=float,copy=True)
        if len(q)<100 or not rigid(T):return {'geometry_gate':False,'reason':'insufficient_or_invalid_native_pose','seconds':time.perf_counter()-t}
        before=T.copy()
        for limit,num in [(1.5,12),(.60,8)]:
            for _ in range(num):
                x=transform(T,q);d,i=self.tree.query(x,k=1,workers=1);keep=np.where(d<=limit)[0]
                if len(keep)<50:break
                keep=keep[np.argsort(d[keep])[:max(50,int(.85*len(keep)))]]
                a=x[keep];b=self.m[i[keep]];ac=a.mean(0);bc=b.mean(0)
                u,s,vt=np.linalg.svd((a-ac).T@(b-bc));R=vt.T@u.T
                if np.linalg.det(R)<0:vt[-1]*=-1;R=vt.T@u.T
                D=np.eye(4);D[:3,:3]=R;D[:3,3]=bc-R@ac;T=D@T
                if not rigid(T):return {'geometry_gate':False,'reason':'invalid_refinement','seconds':time.perf_counter()-t}
                if np.linalg.norm(D[:3,3])<.005 and np.linalg.norm(R-np.eye(3))<.005:break
        d,_=self.tree.query(transform(T,q),k=1,workers=1);n=int(np.sum(d<=.5));support=float(n/len(d));med=float(np.median(d))
        delta=float(np.linalg.norm(T[:3,3]-before[:3,3]))
        # Fixed engineering screening, not calibrated to guarantee correct location.
        ok=bool(n>=100 and support>=.5 and med<=.5 and delta<=3.)
        return {'T_map_level':T.tolist(),'support_0.5m':support,'median_m':med,'points':len(d),'inliers_0.5m':n,'refine_translation_delta_m':delta,'geometry_gate':ok,'seconds':time.perf_counter()-t,'reason':'pass_diagnostic' if ok else 'support_or_locality_gate'}
