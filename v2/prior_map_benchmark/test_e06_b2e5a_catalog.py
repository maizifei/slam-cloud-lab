import tempfile,sqlite3,struct,unittest
from pathlib import Path
from e06_b2e5a_catalog import inventory,summarize_windows,sha
class CatalogTests(unittest.TestCase):
 def test_locked_inventory(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)/'raw.db3'
   with sqlite3.connect(p) as db:
    db.execute('CREATE TABLE topics(id INTEGER,name TEXT,type TEXT,serialization_format TEXT)')
    db.execute('CREATE TABLE messages(id INTEGER,topic_id INTEGER,timestamp INTEGER,data BLOB)')
    db.execute("INSERT INTO topics VALUES(1,'/points','sensor_msgs/msg/PointCloud2','cdr')")
    for i in (1,2):
     payload=b'\x00\x01\x00\x00'+struct.pack('<iI',0,i)+b'x'
     db.execute('INSERT INTO messages VALUES(?,?,?,?)',(i,1,100+i,payload))
   lock={'bytes':p.stat().st_size,'db3_sha256':sha(p),'topics':{'/points':{'count':2}}}
   self.assertEqual(inventory(p,0,lock,{'/points':'sensor_msgs/msg/PointCloud2'}),[(101,0,1,'/points',1,13),(102,0,2,'/points',2,13)])
   lock['db3_sha256']='0'*64
   with self.assertRaises(AssertionError):inventory(p,0,lock,{'/points':'sensor_msgs/msg/PointCloud2'})
 def test_windows_partition(self):
  a=summarize_windows([0,4,10,11,20],[0,4,11,20],0,20,4,10)
  self.assertEqual([x['clouds'] for x in a],[2,2,1])
  self.assertEqual([x['postseed_reference_epochs'] for x in a],[0,1,1])
if __name__=='__main__':unittest.main()
