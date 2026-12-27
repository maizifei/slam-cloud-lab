"""Local tests for one-to-one ROS2 timestamp associations without downloading sensor data."""
from hard01 import headers,pair,np,Path,tempfile,struct,sqlite3
def test():
    def reject(a,b):
        try:pair(np.array(a,dtype=np.int64),np.array(b,dtype=np.int64))
        except AssertionError:return
        raise AssertionError('invalid mapping accepted')
    reject([0,1,20000000],[0,20000000])
    reject([0,0],[0,20000000])
    t=1694532825000704946
    a=np.array([t,t+100_000_000,t+500_000_000,t+900_000_000])
    b=np.array([t+58,t+100_000_002,t+300_000_000,t+901_000_000])
    ind,stats=pair(a,b)
    assert ind.tolist()==[0,1,-1,3]
    assert stats['matched']==3 and stats['counts_within_ns']['500']==2
    assert stats['unused_target']==1
    with tempfile.TemporaryDirectory() as d:
        path=Path(d)/'fixture.db3'
        with sqlite3.connect(path) as db:
            db.execute('create table topics(id integer, name text)')
            db.execute('create table messages(id integer, timestamp integer, topic_id integer, data blob)')
            db.execute('insert into topics values(1,"/test")')
            for i,s in enumerate(a):
                db.execute('insert into messages values(?,?,?,?)',(i,int(s)+123456,1,struct.pack('<IiI',256,*divmod(int(s),10**9))))
        assert np.array_equal(headers([path],'/test'),a)
    print('PASS nanoseconds, one-to-one, exact tolerance boundary, missing, duplicate and CDR header')
if __name__=='__main__':test()
