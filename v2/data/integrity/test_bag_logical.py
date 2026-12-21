import pathlib,sqlite3,tempfile,unittest
from bag_logical import audit,compare
P=pathlib.Path
def build(p,*,tid=1,first=b'abc',stamp=20,reverse=False,user_version=0):
    p.mkdir();(p/'metadata.yaml').write_text('same metadata')
    with sqlite3.connect(p/'x.db3') as c:
        c.execute('pragma user_version='+str(user_version))
        c.execute('create table topics(id integer primary key,name text,type text,serialization_format text)')
        c.execute('create table messages(id integer primary key,topic_id integer,timestamp integer,data blob)')
        c.execute("insert into topics values(?, '/imu','sensor_msgs/msg/Imu','cdr')",(tid,))
        rows=[(tid,stamp,first),(tid,21,b'def')]
        if reverse:rows.reverse()
        c.executemany('insert into messages(topic_id,timestamp,data) values (?,?,?)',rows)
class LogicalTests(unittest.TestCase):
    def test_container_vs_logical(self):
        with tempfile.TemporaryDirectory() as d:
            root=P(d)
            for name,kw in [('a',{}),('b',dict(tid=7,user_version=80)),('payload',dict(first=b'abx')),('time',dict(stamp=19)),('order',dict(reverse=True))]:
                build(root/name,**kw)
            a=audit(root/'a');x=compare(a,audit(root/'b'));self.assertTrue(x['logical_equal']);self.assertFalse(x['byte_equal'])
            for p in ['payload','time','order']:self.assertFalse(compare(a,audit(root/p))['logical_equal'])
            (root/'b'/'metadata.yaml').write_text('changed');self.assertFalse(compare(a,audit(root/'b'))['logical_equal'])
if __name__=='__main__':unittest.main()
