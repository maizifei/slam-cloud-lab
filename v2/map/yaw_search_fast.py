"""Exact clipped-distance acceleration of the locked full-circle search.
Distances beyond 1.5 m cannot affect either support or the clipped mean.
Use the same rotation, target tree, xy/z/yaw grid, ranking and guard.
"""
import numpy as np
from scipy.spatial.transform import Rotation
from search_seed import evaluate as original_evaluate
import yaw_search

def evaluator():
    rotations={}
    def score(tree,xyz,prior,local_yaw,offset):
        # One instance per solve: immutable tree/cloud/prior, only yaw and shift vary.
        angle=prior[5]+offset[3]-local_yaw
        if angle not in rotations:
            rotations[angle]=Rotation.from_euler('z',angle,degrees=True).apply(xyz)
        x=rotations[angle]+np.asarray(prior[:3])+offset[:3]
        d=tree.query(x,k=1,workers=1,distance_upper_bound=np.nextafter(1.5,np.inf))[0]
        return tuple(float(v) for v in (np.mean(d<=.5),np.mean(d<=.25),np.mean(np.minimum(d,1.5))))
    return score

def self_test():
    from scipy.spatial import cKDTree
    rng=np.random.default_rng(82)
    xyz=rng.normal(0,3,(173,3));tree=cKDTree(rng.normal(0,3,(257,3)))
    prior=[1,2,-.5,0,0,23.7];local_yaw=9.2;f=evaluator()
    for i in range(200):
        offset=tuple(rng.choice([-2.,-1.,0.,1.,2.],3))+((i%24)*15-180,)
        a=original_evaluate(tree,xyz,prior,local_yaw,offset);b=f(tree,xyz,prior,local_yaw,offset)
        assert a==b,(offset,a,b)
    # Threshold inclusivity at 0.25, 0.5, 1.5 and distances beyond the cap.
    xyz=np.array([[.25,0,0],[.5,0,0],[1.5,0,0],[10.,0,0]])
    tree=cKDTree([[0.,0,0]])
    prior=[0.,0,0,0,0,0];offset=(0,0,0,0)
    assert original_evaluate(tree,xyz,prior,0,offset)==evaluator()(tree,xyz,prior,0,offset)
    print('exact clipped-score self-test passed (200 offsets + boundary cases)')

if __name__=='__main__':
    import sys
    if sys.argv[1:]==['--self-test']:self_test()
    else:
        yaw_search.evaluate=evaluator()
        yaw_search.main()
