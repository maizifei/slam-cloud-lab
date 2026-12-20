import copy,sqlite3,tempfile,unittest
from native import *

class NativeTests(unittest.TestCase):
    def test_plan(self):
        r=read(Path(__file__).with_name('request.json'))
        p=resolve(r); self.assertEqual(len(p['cases']),2)
        self.assertEqual(p['cases'][0]['key'],case('rtk-slam','construction_seq2')['contract_key'])
        self.assertFalse(p['promotion'])
        for change in ('rate','profile','transport','duplicate','dataset'):
            q=copy.deepcopy(r)
            if change=='rate':q['rate']=2
            elif change=='profile':q['fusion_profile']='unqualified'
            elif change=='transport':q['cases'][0]['transport']='native-1hz'
            elif change=='duplicate':q['cases'].append(q['cases'][0])
            else:q['cases'][0]['sequence']='construction_seq1'
            with self.assertRaises(ValueError):resolve(q)

    def fixture(self,b,spec):
        (b/'sensors').mkdir(parents=True);(b/'reference').mkdir()
        (b/'sensors/metadata.yaml').write_text('fixture\n')
        (b/'reference/control_points.csv').write_text('evaluation only\n')
        for f in ('calibration.json','conversion.json','source-receipt.json'):write(b/f,{})
        obs={'lidar':'livox_ros_driver2/msg/CustomMsg'}
        with sqlite3.connect(b/'sensors/test.db3') as c:
            c.execute('create table topics (id integer, name text, type text)')
            c.execute('create table messages (id integer primary key, topic_id integer, timestamp integer)')
            for i,(role,count,typ) in enumerate(zip(('lidar','imu','gnss'),(2,3,1),(obs['lidar'],'sensor_msgs/msg/Imu','sensor_msgs/msg/NavSatFix'))):
                c.execute('insert into topics values (?,?,?)',(i,spec['topics'][role],typ))
                c.executemany('insert into messages(topic_id,timestamp) values (?,?)',[(i,t) for t in range(count)])
        from bundle import inventory_bag
        write(b/'bundle-manifest.json',dict(schema_version=1,dataset=spec['dataset'],sequence=spec['sequence'],contract_key=spec['contract_key'],files={str(p.relative_to(b)):digest(p) for p in b.rglob('*') if p.is_file()},reference_evaluation_only=True,reference_scope=spec['reference_scope'],roles=spec['topics'],observation=obs,topic_inventory=inventory_bag(b)))

    def test_cas_warm_view_and_tamper(self):
        s=copy.deepcopy(case('rtk-slam','construction_seq2'));s['sequence_lock']['counts']=[2,3,1]
        with tempfile.TemporaryDirectory() as td:
            p=Path(td);b=p/'bundle';store=p/'cache';view=p/'input'
            self.fixture(b,s);publish(s,b,store)
            self.assertFalse(b.exists())
            m=restore(s,store,view)
            self.assertEqual(m,check_input(view))
            self.assertFalse((view/'reference').exists())
            self.assertFalse((view/'source-receipt.json').exists())
            self.assertEqual(store.stat().st_mode & 0o777,0o700)
            self.assertEqual((view/'sensors/test.db3').stat().st_mode & 0o777,0o444)
            self.assertEqual((view/'sensors/test.db3').stat().st_ino,(store/s['contract_key']/'sensors/test.db3').stat().st_ino)
            with self.assertRaises(ValueError):restore(s,store,view)
            corrupt=store/s['contract_key']/'reference/control_points.csv';corrupt.write_text('tampered')
            with self.assertRaises(ValueError):restore(s,store,p/'other')
            view.chmod(0o755);(view/'sensors').chmod(0o755)
            sensor=view/'sensors/metadata.yaml';sensor.chmod(0o644);sensor.write_text('tamper')
            with self.assertRaises(ValueError):check_input(view)

if __name__=='__main__':unittest.main()
