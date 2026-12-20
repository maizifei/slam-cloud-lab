import copy
import ast
import sqlite3
import tempfile
import unittest
from pathlib import Path
from common import *
from bundle import inventory_bag, verify, verify_topics, expected_counts
from normalizers import patch_msn, unbound_globals

class DataContracts(unittest.TestCase):
    def test_registry_plan_and_second_sequence(self):
        a=plan(read(HERE/'request.json'))
        self.assertEqual(len(a['cases']),3)
        self.assertFalse(a['algorithm_build'])
        self.assertEqual(a['cases'][0]['sequence'],'construction_seq2')
        q=read(HERE/'request.json')
        q['cases'][0]['sequence']='construction_seq1'
        b=plan(q)
        self.assertNotEqual(a['cases'][0]['key'],b['cases'][0]['key'])
        self.assertEqual(a['cases'][0]['provider'],b['cases'][0]['provider'])
        q['cases'][0]['sequence']='unregistered'
        with self.assertRaises(KeyError):plan(q)

    def test_reject_bad_requests(self):
        q=read(HERE/'request.json')
        q['cases'].append(q['cases'][0])
        with self.assertRaises(ValueError):plan(q)
        q=read(HERE/'request.json');q['cases'][0]['algorithm_sha']='x'
        with self.assertRaises(ValueError):plan(q)
        q=read(HERE/'request.json');q['cases'][0]['mode']='skip'
        with self.assertRaises(ValueError):plan(q)

    def test_real_sqlite_bundle_and_corruption(self):
        spec=copy.deepcopy(case('rtk-slam','construction_seq2'))
        spec['sequence_lock']['counts']=[2,3,1]
        obs={'lidar':'livox_ros_driver2/msg/CustomMsg'}
        with tempfile.TemporaryDirectory() as td:
            b=Path(td)
            (b/'sensors').mkdir();(b/'reference').mkdir()
            (b/'sensors/metadata.yaml').write_text('fixture\n')
            (b/'reference/control_points.csv').write_text('evaluation only\n')
            for f in ('calibration.json','conversion.json','source-receipt.json'):write(b/f,{})
            with sqlite3.connect(b/'sensors/test.db3') as c:
                c.execute('create table topics (id integer, name text, type text)')
                c.execute('create table messages (id integer primary key, topic_id integer, timestamp integer)')
                types=[obs['lidar'],'sensor_msgs/msg/Imu','sensor_msgs/msg/NavSatFix']
                for i,(role,count) in enumerate(zip(('lidar','imu','gnss'),(2,3,1))):
                    c.execute('insert into topics values (?,?,?)',(i,spec['topics'][role],types[i]))
                    c.executemany('insert into messages(topic_id,timestamp) values (?,?)',[(i,t) for t in range(count)])
            inv=inventory_bag(b);verify_topics(spec,inv,obs)
            m=dict(schema_version=1,dataset=spec['dataset'],sequence=spec['sequence'],contract_key=spec['contract_key'],files={str(p.relative_to(b)):digest(p) for p in b.rglob('*') if p.is_file()},reference_evaluation_only=True,reference_scope=spec['reference_scope'],roles=spec['topics'],observation=obs,topic_inventory=inv)
            write(b/'bundle-manifest.json',m)
            self.assertEqual(verify(spec,b)['topic_inventory'],inv)
            (b/'sensors/extra').write_text('unexpected')
            with self.assertRaises(ValueError):verify(spec,b)
            (b/'sensors/extra').unlink()
            (b/'reference/control_points.csv').write_text('corruption')
            with self.assertRaises(ValueError):verify(spec,b)

    def test_unbound_global_guard(self):
        self.assertEqual(unbound_globals("frames = {}\nsummary = dict(a=base['frames'])"),{'base'})
        self.assertEqual(unbound_globals("frames = {}\nsummary = dict(a=frames['x'])"),set())

    def test_frozen_msn_decoders(self):
        fixture=os.environ.get('MSN_DECODER_ROOT')
        if not fixture:
            self.skipTest('real pinned decoder checkout is supplied by CI')
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)
            # Test both decoder variants from their exact pinned checkout.
            for rel in ('experiments/run13c/prepare.py','experiments/run13c_r4/prepare.py'):
                dst=root/rel
                dst.parent.mkdir(parents=True,exist_ok=True)
                shutil.copyfile(Path(fixture)/rel,dst)
            patch_msn(case('msn-de','07_1128_outdoor_campus'),root)
            frames={'t_imu_antenna_m':[1,2,3],'t_imu_base_m':[4,5,6]}
            for rel in ('experiments/run13c/prepare.py','experiments/run13c_r4/prepare.py'):
                txt=(root/rel).read_text()
                tree=ast.parse(txt)
                self.assertEqual(unbound_globals(txt),set())
                self.assertNotIn('config/rtk_slam/',txt)
                self.assertEqual(sum(isinstance(n,ast.Name) and n.id=='base' for n in ast.walk(tree)),0)
                # Execute the two actual summary expressions (no sensor download).
                fields={k.arg:k.value for n in ast.walk(tree) if isinstance(n,ast.Call) for k in n.keywords if k.arg in ('antenna_in_imu','base_in_imu')}
                self.assertEqual(set(fields),{'antenna_in_imu','base_in_imu'})
                for k,name in [('antenna_in_imu','t_imu_antenna_m'),('base_in_imu','t_imu_base_m')]:
                    result=eval(compile(ast.Expression(fields[k]),rel,'eval'),{'frames':frames})
                    self.assertEqual(result,frames[name])
                compile(txt,rel,'exec')

    def test_role_count_and_unknown_truth_topic(self):
        spec=case('i2nav-robot','building00')
        t={k:{'type':'sensor_msgs/msg/NavSatFix','count':v} for k,v in expected_counts(spec).items()}
        t[spec['topics']['lidar']]['type']='livox_ros_driver2/msg/CustomMsg'
        t[spec['topics']['imu']]['type']='sensor_msgs/msg/Imu'
        verify_topics(spec,t,{'lidar':'livox_ros_driver2/msg/CustomMsg'})
        t['/truth']={'type':'nav_msgs/msg/Odometry','count':1}
        with self.assertRaises(ValueError):verify_topics(spec,t,{'lidar':'livox_ros_driver2/msg/CustomMsg'})

if __name__=='__main__':unittest.main()
