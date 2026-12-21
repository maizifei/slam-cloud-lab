import tempfile,unittest
from pathlib import Path
from consumer_audit import write
from replay_candidate import metrics,read,REQ
from patch_ouster import patch
class ReplayTests(unittest.TestCase):
    def test_patch_scope(self):
        src='  LoadParamFromRos(*this);\ncase OUSTER:\n    lidar_data.start_time = stampToSec(msg->header.stamp);\n      offset_time = pt.t * 1e-9;\n    lidar_data.end_time = lidar_data.start_time + offset_time;\n  default:\n'
        result=patch(src)
        self.assertIn('lidar_data.start_time = header_time - duration;',result)
        self.assertNotIn('max_offset_time',result.split('case OUSTER:')[0])
        self.assertRaises(ValueError,patch,src.replace('pt.t','pt.time'))
    def test_timing_and_coverage(self):
        r=read(REQ)
        with tempfile.TemporaryDirectory() as tmp:
            d=Path(tmp)
            write(d/'runtime.json',dict(replay_exit=0,pre_replay_live=True,post_replay_live=True))
            write(d/'startup_gate.json',dict(qualification_pass=True))
            (d/'lio.log').write_text(''.join(f'FPV2_SCAN policy=max_end header={1000+i/10:.9f} start={999.9+i/10:.9f} end={1000+i/10:.9f} last=0.09 max=0.1 points=100\n' for i in range(800)))
            (d/'trajectory.tum').write_text(''.join(f'{1001+i/10:.9f} {i/100} 0 0 0 0 0 1\n' for i in range(780)))
            self.assertTrue(metrics(d,'max_end',r)['runtime_pass'])
            self.assertFalse(metrics(d,'max_start',r)['runtime_pass'])
            (d/'trajectory.tum').write_text('nan 0 0 0 0 0 0 1\n')
            self.assertFalse(metrics(d,'max_end',r)['runtime_pass'])
if __name__=='__main__':unittest.main()
