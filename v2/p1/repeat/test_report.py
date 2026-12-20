import tempfile,unittest,json,contextlib,io
from pathlib import Path
import numpy as np
import yaml
from report import pair,factor_trace,main
from validate import request
class Repeat(unittest.TestCase):
    def fake(self,root,arm,kind='msn-de',candidate=False,offset=0):
        p=root/arm;p.mkdir()
        cfg={'adapter':{'output_dir':str(p),'gnss_quality_mode':'recovery'}}
        if candidate:cfg['adapter']['gnss_gate_profile']='i2nav_1hz_legacy'
        (p/'adapter_params.yaml').write_text(yaml.safe_dump({'/rtk_hf_estimator':{'ros__parameters':cfg}}))
        (p/'binary-sha256.txt').write_text(('c' if candidate else 'a')*64+'  /tmp/rtk_hf_estimator\n'+'b'*64+'  /tmp/super_lio_node\n')
        (p/'gnss_quality.csv').write_text('timestamp,accepted,reason,state,sigma_x,sigma_y,sigma_z,residual_m,nis_proxy,cov_age_s,lio_age_s,sigma_scale,bridge_error_m\n'+''.join(f'{i+1}.0,1,innovation_pass,trusted,1,1,1,.1,.1,.02,.02,1,0\n' for i in range(20)))
        (p/'events.csv').write_text('timestamp,event,value\n'+''.join(f'{i+1}.0,gnss_submitted,0\n' for i in range(20)))
        gnss='GNSS_fixed' if kind=='msn-de' else 'OEM7_position'
        logs=[]
        for i in range(20):
            for f in (gnss,'LioAbsolute'):
                k=i+1;t=k
                if kind=='msn-de':logs.append(f'HF_E2BR_ASSOC,{f},{t}.0,{k}.0,0,0.025,1\n')
                logs.append(f'HF_DIAG_FACTOR,{f},{t}.0,buffered,{k}.0,0\n')
        (p/'hf.log').write_text(''.join(logs))
        t=np.arange(0,20,.1);a=np.column_stack([t,t+offset,t*0,t*0,t*0,t*0,t*0,t*0+1])
        for n in ('lio_local.tum','hf_local.tum','traj_online.txt'):np.savetxt(p/n,a)
        (p/'runtime.json').write_text('{"mode":"full","rate":1,"variant":"recovery"}')
        (p/'gates.json').write_text('{"runtime_ok":true}')
        return p
    def test_repeat_and_fail(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);r=request(Path(__file__).with_name('request.json'));lim=r['compatibility_limits']
            a=self.fake(root,'r1');b=self.fake(root,'r2')
            x=pair(a,b,'msn-de',lim);self.assertTrue(x['pass']);self.assertEqual(x['association']['state_time_differing_gt_1us'],0)
            s=(b/'hf.log').read_text().replace('GNSS_fixed,1.0,buffered,1.0,0','GNSS_fixed,1.0,buffered,1.01,0.01',1);(b/'hf.log').write_text(s)
            x=pair(a,b,'msn-de',lim);self.assertEqual(x['association']['state_time_differing_gt_1us'],1)
            b3=self.fake(root,'r3',offset=3)
            self.assertFalse(pair(a,b3,'msn-de',lim)['checks']['global_delta'])
            (root/'sensor_delivery_audit.json').write_text('{"all_pass":true}')
            (root/'resolved-plan.json').write_text(json.dumps(r))
            with contextlib.redirect_stdout(io.StringIO()):self.assertEqual(main(root,'msn-de','baseline'),0)
            result=json.loads((root/'repeatability.json').read_text());self.assertFalse(result['repeatability_pass']);self.assertEqual(len(result['legacy_pairs']),3)
            (b/'hf.log').unlink()
            with contextlib.redirect_stdout(io.StringIO()):self.assertEqual(main(root,'msn-de','baseline'),2)
    def test_candidate(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);r=request(Path(__file__).with_name('request.json'));lim=r['compatibility_limits']
            a=self.fake(root,'r1','i2nav-robot');b=self.fake(root,'candidate','i2nav-robot',True)
            self.assertTrue(pair(a,b,'i2nav-robot',lim,True,'i2nav_1hz_legacy')['pass'])
if __name__=='__main__':unittest.main()
