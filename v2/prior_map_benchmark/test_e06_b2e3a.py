"""Deterministic record-level mask and all three independent scoring adapter fixtures."""
import json,os,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
from e06_b2e3a_mask import Mask,PROFILES,STAGE,select,window
from e06_b2e3a_score import main
from e06_b2e2a_seed import maybe_seed
from e06_b2d2c_audit import sha
from test_e06_b2e2b import dump,table

def msg(t,as_array=False):
    n=128;a=np.zeros(n,dtype=np.dtype({'names':['x','y','z','t','intensity','tag','line'],'formats':['<f4','<f4','<f4','<u4','<f4','u1','u1'],'offsets':[0,4,8,12,16,20,21],'itemsize':24}))
    theta=np.arange(n)*2*np.pi/n-np.pi
    a['x']=np.cos(theta);a['y']=np.sin(theta);a['z']=np.arange(n)*.01;a['t']=np.arange(n)*100000;a['intensity']=np.arange(n);a['tag']=3;a['line']=np.arange(n)%4
    a['intensity'][0]=np.nan # raw vs valid time anchor
    raw=a.tobytes()
    z=NS(header=NS(stamp=NS(sec=t//10**9,nanosec=t%10**9),frame_id='livox_frame'),height=1,width=n,point_step=24,row_step=24*n,is_bigendian=False,
        fields=[NS(name=x,offset=o,datatype=d,count=1) for x,o,d in [('x',0,7),('y',4,7),('z',8,7),('t',12,6),('intensity',16,7),('tag',20,2),('line',21,2)]],
        data=np.frombuffer(raw,dtype=np.uint8).copy() if as_array else raw)
    return z

class MaskTest(unittest.TestCase):
    def test_record_lock(self):
        stamp=21_000_000_000;z=msg(stamp)
        o={k:select(z,stamp,k) for k in PROFILES};records=np.frombuffer(z.data,dtype='u1').reshape(128,24)
        for k,(b,idx,w) in o.items():
            self.assertEqual(b,records[idx].tobytes())
            self.assertEqual((w['raw_min_t'],w['valid_min_t'],w['raw_max_t']),(0,100000,12700000))
            self.assertLessEqual(w['extra_anchor_count'],4)
            self.assertEqual(b,select(z,stamp,k)[0])
            self.assertTrue(np.all(np.diff(idx)>0))
        self.assertTrue(set(o['DENSITY25'][1])<=set(o['DENSITY50'][1]))
        self.assertTrue(set(o['FOV90'][1])<=set(o['FOV180'][1]))
        self.assertEqual(o['CONTROL'][0],z.data)
        for array in (False,True):
            with tempfile.TemporaryDirectory() as d,patch.dict(os.environ,E06_SCAN_MASK_PROFILE='FOV90',E06_SCAN_GAP_PROFILE='',E06_SEED_PROFILE='EXACT'):
                mask=Mask('D04',0,Path(d));m=msg(stamp,array);raw=bytes(m.data);m,changed=mask.process(m,stamp,stamp,raw)
                self.assertTrue(changed);self.assertEqual(bytes(m.data),o['FOV90'][0]);self.assertEqual(m.row_step,m.width*24)
                self.assertEqual(isinstance(m.data,np.ndarray),array)
    def test_s1(self):self.fixture('S1')
    def test_s4(self):self.fixture('S4')
    def test_s5(self):self.fixture('S5')
    def fixture(self,method):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);ev=root/'evaluator';ev.mkdir()
            seed=10**9;epochs=[seed+i*100_000_000 for i in range(433)];pose=[0,0,0,0,0,0,1]
            s=dict(dataset='D04',frame='map',base_frame='livox_frame',stamp_ns=seed,bag_ns=seed,pose_xyzw=pose)
            source=root/'seed.json';dump(source,s)
            table(ev/'reference.csv',['stamp_ns','x','y','z','qx','qy','qz','qw'],[[t,*pose] for t in epochs])
            table(ev/'clouds.csv',['stamp_ns','bag_ns'],[[t,t] for t in epochs])
            m=dict(dataset='D04',reference_sha256=sha(ev/'reference.csv'),clouds_sha256=sha(ev/'clouds.csv'),reference_rows=433,seed_sha256=sha(source),map_sha256='map',counts={'/livox/imu':44})
            dump(ev/'manifest.json',m)
            for profile in PROFILES:
                p=root/profile;p.mkdir()
                with patch.dict(os.environ,E06_SEED_PROFILE='EXACT',E06_SCAN_MASK_PROFILE=profile,E06_SCAN_GAP_PROFILE=''):
                    new,z=maybe_seed(s,source,p);mask=Mask('D04',seed,p)
                    for t in epochs:
                        cloud=msg(t,method=='S5');raw=bytes(cloud.data);mask.process(cloud,t,t,raw)
                    for i in range(44):mask.observe_imu(seed+i,seed+i,b'imu')
                    g=mask.finish()
                r=dict(stage=STAGE+'-'+method,dataset='D04',seed_sha256=sha(source),manifest_sha256=sha(ev/'manifest.json'),map_sha256='map',seed_stamp_ns=seed,seed_intervention=z,
                    reference_runtime_access=False,formal_accuracy=False,promotion=False,map_unchanged=True,scan_mask=g,complete=True)
                # FOV90 intentionally has no output; must not count it as zero error.
                deliver=[] if profile=='FOV90' else epochs[1:]
                if method=='S1':
                    table(p/'cloud-sends.csv',['stamp_ns','bag_ns','sent_mono_ns','seed_admitted'],[[t,t,t,1] for t in epochs])
                    (p/'params.yaml').write_text('fixed');(p/'tf-plan.jsonl').write_text('fixed')
                    rr=[dict(stamp_ns=seed,seed_ack_phase=True,frame='map',pose=new['pose_xyzw'],recv_mono_ns=seed)]
                    rr += [dict(stamp_ns=t,seed_ack_phase=False,frame='map',pose=pose,recv_mono_ns=t+5000000) for t in deliver]
                    (p/'poses.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in rr))
                    r.update(method='NDT_OMP',external_odom=True,seed_sent=1,seed_ack=True,seed_anchor_tf=True,sent_imu=44,sent_clouds=433,
                        tf_emitted=433,odom_expected=433,odom_available=433,binary_sha256='bin',lio_receipt_sha256='lr',lio_pose_sha256='lp')
                elif method=='S4':
                    table(p/'cloud-inventory.csv',['stamp_ns','bag_ns'],[[t,t] for t in epochs])
                    table(p/'point-times.csv',['stamp_ns','min_offset_ns','max_offset_ns','points'],[[x['stamp_ns'],x['raw_min_t'],x['raw_max_t'],x['kept_points']] for x in mask.rows])
                    dump(p/'environment.json',{'MOLA_INITIAL_'+a:'0' for a in ['X','Y','Z','YAW','PITCH','ROLL']})
                    native=p/'native-tum.txt'
                    native.write_text(''.join(f'{t//10**9}.{t%10**9:09d} 0 0 0 0 0 0 1\n' for t in deliver))
                    r.update(returncode=0,input_counts={'/benchmark/imu':44,'/benchmark/points':433},cloud_inventory_sha256=sha(p/'cloud-inventory.csv'),point_times_sha256=sha(p/'point-times.csv'),
                          time_profile='header',native_binary_sha256='bin',native_map_sha256='map',pipeline_sha256='pipe',state_config_sha256='state',native_tum_sha256=sha(native))
                else:
                    inv=[[x['stamp_ns'],x['bag_ns'],x['stamp_ns']+x['valid_min_t'],x['raw_min_t'],x['raw_max_t'],x['kept_points'],x['kept_valid'],x['selected_records_sha256']] for x in mask.rows]
                    table(p/'cloud-inventory.csv',['stamp_ns','bag_ns','normalized_ns','min_offset_ns','max_offset_ns','raw_points','converted_points','bin_sha256'],inv)
                    norm={x[0]:x[2] for x in inv};(p/'config').mkdir();(p/'config/test.json').write_text('{}')
                    dump(p/'command.json',['app','--init-pose',*map(str,pose)])
                    (p/'native').mkdir();native=p/'native/traj_localization.txt'
                    native.write_text(''.join(f'{norm[t]//10**9}.{norm[t]%10**9:09d} 0 0 0 0 0 0 1\n' for t in deliver))
                    table(p/'native/frames.csv',['stamp_ns','state'],[[norm[t],'TRACKING'] for t in deliver])
                    r.update(returncode=0 if deliver else 1,complete=bool(deliver),cloud_inventory_sha256=sha(p/'cloud-inventory.csv'),imu_rows_raw=44,num_frames=433,
                          nominal_T_lidar_imu=pose,init_pose_world_imu=pose,native_binary_sha256='bin',native_map_files={'x':'y'},converter_sha256='conv',imu_sha256='imu',
                          **{'frames.csv_sha256':sha(p/'native/frames.csv'),'traj_localization.txt_sha256':sha(native)})
                dump(p/'receipt.json',r)
            main(method,ev,root,root/'score')
            v=json.loads((root/'score/result.json').read_text())['results']
            for k,x in v.items():
                self.assertEqual(x['pre']['expected'],99);self.assertEqual(x['during']['expected'],300);self.assertEqual(x['after']['expected'],33)
                self.assertEqual(x['metrics']['expected'],432)
            self.assertEqual(v['CONTROL']['point_retention'],1.);self.assertLess(v['DENSITY25']['point_retention'],v['DENSITY50']['point_retention'])
            self.assertEqual(v['FOV90']['metrics']['missing'],432);self.assertIsNone(v['FOV90']['metrics']['rmse_m'])
            self.assertFalse(v['FOV90']['recovery']['captured'])
            self.assertEqual(v['DENSITY50']['recovery']['first_stable_confirmation_s'],.4)

if __name__=='__main__':unittest.main()
