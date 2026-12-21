import copy
import hashlib
import json
import os
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace
from i2nav import HERE,resolve,split,check_identity,PROJECTION,validate_payload_lock
from normalizers import unbound_globals
from common import read,write

class I2NavTests(unittest.TestCase):
    def test_plan_and_recovery_lock(self):
        request=read(HERE/'i2nav-request.json');p=resolve(request)
        self.assertEqual(p['artifact']['run_id'],50497642432)
        self.assertEqual(p['variant'],'recovery')
        for k,v in [('rate',2),('recovery','cold'),('fusion_profile','unknown')]:
            q=dict(request,**{k:v})
            with self.assertRaises(ValueError):resolve(q)
        m={'contract_key':p['contract_key'],'files':dict(p['historical_payload'],**{'source-receipt.json':'new'})}
        check_identity(p,m)
        m['files']['sensors/bag.db3']='bad'
        with self.assertRaises(ValueError):check_identity(p,m)
    def test_retry_and_sha_schema(self):
        p=resolve(read(HERE/'i2nav-request.json'))
        retry=resolve(read(HERE/'i2nav-retry.json'))
        self.assertEqual(retry['experiment_id'],'V2-P1-06-B2-R')
        self.assertEqual({k:v for k,v in p.items() if k!='experiment_id'},
                         {k:v for k,v in retry.items() if k!='experiment_id'})
        path='reference/truth_mid360_enu_flu.tum'
        for malformed in (p['historical_payload'][path][:-4],'g'*64,'A'*64,None):
            bad=dict(p['historical_payload']);bad[path]=malformed
            with self.assertRaisesRegex(ValueError,'invalid historical SHA256: '+path):
                validate_payload_lock(bad)
        for bad in ({k:v for k,v in p['historical_payload'].items() if k!=path},
                    dict(p['historical_payload'],extra='a'*64)):
            with self.assertRaisesRegex(ValueError,'paths mismatch'):validate_payload_lock(bad)
        m={'contract_key':p['contract_key'],'files':dict(p['historical_payload'])}
        m['files'][path]='0'*64
        with self.assertRaisesRegex(ValueError,'changed=.*truth_mid360'):check_identity(p,m)
    def test_independent_a_manifest(self):
        fixture=os.environ.get('I2NAV_HISTORY_MANIFEST')
        if not fixture:self.skipTest('archived A manifest not selected')
        a=read(Path(fixture));p=resolve(read(HERE/'i2nav-retry.json'))
        self.assertEqual((a['dataset'],a['sequence'],a['conversion_snapshot']),
                         ('i2nav-robot','building00',p['decoder_revision']))
        # Historical contract key differs as data code evolves; compare six exact payload hashes.
        self.assertEqual({k:v for k,v in a['files'].items() if k!='source-receipt.json'},
                         p['historical_payload'])
        check_identity(p,dict(a,contract_key=p['contract_key']))
    def test_split_uses_real_frozen_script(self):
        if not os.environ.get('I2NAV_FROZEN_SCRIPT'):self.skipTest('frozen i2Nav fixture not selected')
        f=Path(os.environ['I2NAV_FROZEN_SCRIPT']);s=f.read_text()
        replay,eval_code=split(s)
        self.assertEqual(unbound_globals(replay),set())
        self.assertEqual(unbound_globals(eval_code),set())
        self.assertIn('player=subprocess.Popen',replay)
        self.assertNotIn('I2NAV_REFERENCE_DIR',replay)
        self.assertIn('I2NAV_REFERENCE_DIR',eval_code)
        self.assertIn('hf_initial_20s_translation_only',eval_code)
        self.assertIn('assert all(gates.values())',eval_code)
        with self.assertRaises(ValueError):split(s+'\n')
    def test_sensor_projection(self):
        roles={'imu':'/livox/mid360/imu','lidar':'/livox/mid360/points','gnss':'/novatel/oem7/fix','gnss_secondary':'/ublox/f9p/fix'}
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)
            inv={v:{'count':i+1,'first_record_ns':100+i,'last_record_ns':200+i} for i,v in enumerate(roles.values())}
            write(p/'input-manifest.json',{'dataset':'i2nav-robot','sequence':'building00','roles':roles,'observation':{'gnss_hz':1,'lidar':'livox_ros_driver2/msg/CustomMsg'},'topic_inventory':inv})
            write(p/'calibration.json',{'T_I_L':[],'T_A_L':[],'T_A_I':[],'gnss_lever_I_m':[0,0,0]})
            import pathlib
            ctx={'pathlib':pathlib,'json':json,'os':SimpleNamespace(environ={'I2NAV_CONSUMER_VIEW':d})}
            exec(PROJECTION,ctx)
            self.assertEqual(ctx['meta']['start_ns'],100);self.assertEqual(ctx['meta']['end_ns'],204)
            self.assertEqual(ctx['contract']['gps_primary_topic'],roles['gnss'])
            self.assertEqual(ctx['contract']['gps_secondary_topic'],roles['gnss_secondary'])

if __name__=='__main__':unittest.main()
