import tempfile, unittest, json, contextlib, io
from pathlib import Path
import numpy as np
import yaml
from compare import main
class Compatibility(unittest.TestCase):
    def test_pass_and_reject(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            (root/'resolved-plan.json').write_bytes(Path(__file__).with_name('request.json').read_bytes())
            (root/'sensor_delivery_audit.json').write_text('{"all_pass":true}')
            for arm in ('legacy','shared'):
                p=root/arm;p.mkdir()
                params={'adapter':{'output_dir':str(p),'gnss_quality_mode':'recovery'}}
                if arm=='shared':params['adapter']['gnss_gate_profile']='native_10hz'
                (p/'adapter_params.yaml').write_text(yaml.safe_dump({'/rtk_hf_estimator':{'ros__parameters':params}}))
                (p/'gnss_quality.csv').write_text('timestamp,accepted,reason,state,sigma_x,sigma_y,sigma_z\n'+''.join(f'{i}.0,1,innovation_pass,trusted,1,1,1\n' for i in range(20)))
                (p/'events.csv').write_text('timestamp,event,value\n'+''.join(f'{i}.0,gnss_submitted,0\n' for i in range(20)))
                (p/'hf.log').write_text(''.join(f'HF_E2BR_ASSOC,GNSS_fixed,{i}.0,{i}.0,0,0.025,1\nHF_DIAG_FACTOR,GNSS_fixed,{i}.0,buffered,{i}.0,0\nHF_DIAG_FACTOR,LioAbsolute,{i}.0,buffered,{i}.0,0\n' for i in range(20)))
                t=np.arange(0,20,.1)
                traj=np.column_stack([t,t,t*0,t*0,t*0,t*0,t*0,t*0+1])
                for n in ('lio_local.tum','hf_local.tum','traj_online.txt'):np.savetxt(p/n,traj)
                (p/'adapter_summary.json').write_text('{}')
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(main(root,'rtk-slam'),0)
                p=root/'shared/traj_online.txt'
                a=np.loadtxt(p);a[:,1]+=3;np.savetxt(p,a)
                self.assertEqual(main(root,'rtk-slam'),2)
                self.assertFalse(json.loads((root/'comparison.json').read_text())['checks']['global_delta'])
                (root/'shared/gnss_quality.csv').unlink()
                self.assertEqual(main(root,'rtk-slam'),2)
                self.assertIn('error',json.loads((root/'comparison.json').read_text()))
if __name__=='__main__':unittest.main()
