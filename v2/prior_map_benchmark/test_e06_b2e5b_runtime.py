import sqlite3,struct,tempfile,unittest
from pathlib import Path
from e06_b2e5a_catalog import sha,inventory
from e06_b2e5b_runtime import ingest
class TestLockedIngest(unittest.TestCase):
    def test_select_and_reject_index_mutation(self):
        with tempfile.TemporaryDirectory() as t:
            src=Path(t)/'raw.sqlite'
            topics={'/p':'sensor_msgs/msg/PointCloud2','/i':'sensor_msgs/msg/Imu','/c':'livox_ros_driver2/msg/CustomMsg'}
            with sqlite3.connect(src) as db:
                db.execute('CREATE TABLE topics(id INTEGER,name TEXT,type TEXT,serialization_format TEXT)')
                db.execute('CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER,timestamp INTEGER,data BLOB)')
                for i,(nm,typ) in enumerate(topics.items(),1):
                    db.execute('INSERT INTO topics VALUES(?,?,?,?)',(i,nm,typ,'cdr'))
                    b=b'\0\1\0\0'+struct.pack('<iI',1,i)+b'payload'
                    db.execute('INSERT INTO messages VALUES(?,?,?,?)',(i,i,100+i,b))
            lock={'bytes':src.stat().st_size,'db3_sha256':sha(src),'topics':{k:{'count':1} for k in topics}}
            original=sorted(inventory(src,0,lock,topics));expected=[(i,*r) for i,r in enumerate(original)]
            with sqlite3.connect(':memory:') as dst:
                dst.execute('CREATE TABLE packets(seq INTEGER PRIMARY KEY,topic TEXT,stamp_ns INTEGER,bag_ns INTEGER,data BLOB)')
                bad=expected.copy();bad[0]=(*bad[0][:-1],bad[0][-1]+1)
                with self.assertRaises(AssertionError):ingest(src,0,lock,topics,bad,{'/p','/i'},dst)
                rec=ingest(src,0,lock,topics,expected,{'/p','/i'},dst)
                self.assertEqual(rec['counts'],{'/p':1,'/i':1})
                self.assertEqual(dst.execute('SELECT seq,topic FROM packets ORDER BY seq').fetchall(),[(0,'/p'),(1,'/i')])
if __name__=='__main__':unittest.main()
