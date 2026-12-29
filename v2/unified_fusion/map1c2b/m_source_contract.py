"""B3-M offline reference for causal map binding / timing, NOT a ROS adapter.
Actual data are checked without running HF or accessing query truth.
A same-run HF bootstrap witness is required for any future real binding.
"""
import sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from recorded_input import preflight
from audit_construction import LOCK,fetch,read,write,sha

def se3(T):
    T=np.asarray(T,dtype=float)
    assert T.shape==(4,4) and np.isfinite(T).all()
    assert np.max(abs(T[3]-[0,0,0,1]))<1e-10
    assert np.max(abs(T[:3,:3].T@T[:3,:3]-np.eye(3)))<1e-9
    assert abs(np.linalg.det(T[:3,:3])-1)<1e-9
    return T.copy()

def pose(v):
    v=np.asarray(v,dtype=float)
    assert v.shape==(7,) and np.isfinite(v).all() and abs(np.linalg.norm(v[3:])-1)<.002
    T=np.eye(4);T[:3,3]=v[:3];T[:3,:3]=Rotation.from_quat(v[3:]).as_matrix()
    return se3(T)

class BindingReference:
    """Mathematical reference only: a caller must supply an exact source-epoch
    T_W_I witness produced by the same run (e.g. supported interpolation);
    this class does not certify HF state identity, observability or validity.
    """
    def __init__(self,run_id,boot_ns,approval_ns,T_M_I):
        assert run_id and boot_ns<approval_ns
        self.run_id=run_id;self.boot_ns=boot_ns;self.approval_ns=approval_ns
        self.T_M_I=se3(T_M_I);self._w=None;self._anchor=None

    def capture(self,run_id,stamp_ns,T_W_I):
        assert run_id==self.run_id and stamp_ns==self.boot_ns and self._w is None and self._anchor is None
        self._w=se3(T_W_I)

    def approve(self,run_id,now_ns):
        assert run_id==self.run_id and self._w is not None and self._anchor is None and now_ns>=self.approval_ns
        self._anchor=se3(self.T_M_I@np.linalg.inv(self._w))
        assert np.max(abs(self._anchor@self._w-self.T_M_I))<1e-9
        return self._anchor.copy()

    def measurement(self,run_id,source_ns,delivery_ns,T_M_I):
        assert run_id==self.run_id and self._anchor is not None
        assert self.approval_ns<=source_ns<=delivery_ns
        return se3(np.linalg.inv(self._anchor)@se3(T_M_I))

def checks(T,boot,approval,first):
    b=BindingReference('test-only-run',boot,approval,T)
    # Artificial HF transform ONLY exercises rigid frame algebra; never exported as a real witness.
    W=pose([.3,-.7,1.2,.2,.1,.3,np.sqrt(.86)])
    def reject(fn):
        try:fn()
        except AssertionError:return
        raise AssertionError('wrong epoch, run identity or binding lifecycle accepted')
    reject(lambda:b.approve('test-only-run',approval))
    reject(lambda:b.capture('different-run',boot,W))
    reject(lambda:b.capture('test-only-run',approval,W))
    b.capture('test-only-run',boot,W)
    reject(lambda:b.capture('test-only-run',boot,W))
    reject(lambda:b.approve('test-only-run',approval-1))
    A=b.approve('test-only-run',approval)
    reject(lambda:b.approve('test-only-run',approval+1))
    reject(lambda:b.measurement('other-run',*first[:2],first[2]))
    reject(lambda:b.measurement('test-only-run',boot,approval,T))
    P=b.measurement('test-only-run',*first[:2],first[2])
    assert np.max(abs(A@P-first[2]))<1e-9 and np.max(abs(A@W-T))<1e-9
    A[:]=0 # defensive copy: caller cannot overwrite anchored value through the returned handle.
    assert np.max(abs(b.measurement('test-only-run',*first[:2],first[2])-P))<1e-12
    return True

def main(root,anchor,out):
    fixed=fetch('fixed',root);i,_,l,lv,boot,_,_,_=preflight(fixed)
    a=read(anchor);tape=read(fixed/'map-replay.json');maps=tape['maps'];reg=tape['registration']
    assert a['reference_free_geometry_gate_pass'] and a['map_sha256']==LOCK['map_sha256']
    assert a['historical_epoch_closure'] and a['disjoint_scan_ids'] and not a['current_hf_world_binding_qualified']
    approval=int(reg['source_ns'])
    assert boot==int(a['bootstrap_pose_stamp_ns']) and approval==int(a['historical_delivery_stamp_ns'])
    assert max(int(x['stamp_ns']) for x in a['validation'])<int(reg['actual_available_source_ns'])<=approval
    assert len(maps)==547 and tape['approval']['approved']
    T_M_I=se3(se3(a['T_map_recorded_lio'])@pose(lv[l.index(boot)]))
    delays=[];rows=[];L=set(l);I=set(i);ids=set();last_s=last_d=approval
    for j in maps:
        s=int(j['source_ns']);d=int(j['delivery_ns']);r=j['record']
        assert last_s<s and last_d<d and s in L and d in I and s<=int(j['latest_lio_ns'])<=d
        assert s==int(r['stamp_ns']) and r['map_sha256']==LOCK['map_sha256']
        assert r['parent_frame']=='prior_map' and r['child_frame']=='imu' and r['clock_domain']=='dataset_local_lio_state_stamp'
        assert r['source_cloud_sha256'] not in ids and r['observation_valid'] and r['reason']=='accepted'
        assert r['covariance_status']=='unqualified' and not r['fusion_eligible'] and r['measurement']['covariance_6x6'] is None
        v=r['measurement'];rows.append((s,d,pose(v['position_m']+v['orientation_xyzw'])))
        delays.append(d-s);ids.add(r['source_cloud_sha256']);last_s,last_d=s,d
    assert max(delays)<2_000_000_000 and i[-1]>last_d
    write(out,dict(stage='Map-1-C2-B3-M-source-contract',map_source_timing_preflight=True,reference_binding_selftest=checks(T_M_I,boot,approval,rows[0]),
        anchor_b1_report_sha256=sha(anchor),map_tape_sha256=sha(fixed/'map-replay.json'),map_sha256=LOCK['map_sha256'],
        bootstrap_source_ns=boot,registration_delivery_ns=approval,bootstrap_approval_delay_s=(approval-boot)*1e-9,
        b1_validation_complete_before_approval=True,requires_same_run_exact_source_epoch_witness=True,hf_lag_s=2.0,
        T_map_imu_at_bootstrap=T_M_I.tolist(),observations=len(rows),unique_source_stamps=len(rows),unique_source_cloud_hashes=len(ids),
        exact_recorded_lio_stamp_matches=len(rows),delivery_at_real_imu_tick_count=len(rows),
        observation_delay_min_ms=min(delays)*1e-6,observation_delay_median_ms=float(np.median(delays))*1e-6,
        observation_delay_p95_ms=float(np.quantile(delays,.95))*1e-6,observation_delay_max_ms=max(delays)*1e-6,
        first_observation_source_after_approval_s=(rows[0][0]-approval)*1e-9,real_imu_tail_after_last_delivery_s=(i[-1]-last_d)*1e-9,
        all_source_covariances_unqualified=True,covariance_source_admission=False,actual_graph_association_verified=False,
        actual_hf_world_binding_qualified=False,hf_replayed=False,query_truth_read=False,production_admission=False,promotion=False))
    print(out.read_text())

if __name__=='__main__':main(*map(Path,sys.argv[1:]))
