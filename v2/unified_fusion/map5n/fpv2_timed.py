"""Exact reacquisition of the original FPV2 Ouster point-time payload for the
previously locked sparse native scan roster. No map, truth, or pose fit."""
import hashlib,json,sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5fg'));import query_tape as g
sys.path.insert(0,str(U/'p3ar1'));import receipt

def timed(p,lock,out,q):
    scans=out/'scans';scans.mkdir();rows=[];seen=0
    by={int(r['record_ns']):(i,r) for i,r in enumerate(old)}
    store=g.get_typestore(g.Stores.ROS1_NOETIC)
    with g.Reader(p) as bag:
        cs=[c for c in bag.connections if c.topic==lock['topic']]
        assert cs and all(c.msgtype=='sensor_msgs/msg/PointCloud2' for c in cs)
        for c,t,raw in bag.messages(connections=cs):
            seen+=1;t=int(t)
            if t not in by:continue
            i,r=by[t];assert i==len(rows)
            assert hashlib.sha256(raw).hexdigest()==r['raw_message_sha256']
            m=store.deserialize_ros1(raw,c.msgtype);v,data=g.xyz(m)
            h=int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec)
            assert h==r['header_ns'] and m.header.frame_id==r['frame_id']=='ouster00'
            assert hashlib.sha256(data).hexdigest()==r['raw_data_sha256']
            fields={x.name:x for x in m.fields};names=['x','y','z','t'];assert fields['t'].datatype==6 and fields['t'].count==1
            assert not m.is_bigendian
            dt=np.dtype(dict(names=names,formats=['<f4']*3+['<u4'],offsets=[fields[x].offset for x in names],itemsize=m.point_step))
            z=np.ndarray((m.height,m.width),dtype=dt,buffer=data,strides=(m.row_step,m.point_step))
            xyz=np.column_stack([z[n].reshape(-1) for n in 'xyz']);valid=np.isfinite(xyz).all(axis=1);offset=z['t'].reshape(-1)[valid].copy()
            xyz=xyz[valid];assert len(xyz)==len(offset)==r['finite_points'] and np.array_equal(xyz,v.astype(np.float32))
            # Re-encode original PCD from actual source then compare exact prior
            # evidence hash, not merely point counts. Never publish pose factors.
            chk=out/'_check.pcd';re=g.save(chk,v);assert re['pcd_sha256']==r['pcd_sha256'];chk.unlink()
            lo=int(offset.min());hi=int(offset.max());dst=scans/(Path(r['file']).stem+'.npz')
            np.savez_compressed(dst,xyz=xyz,raw_t_uint32=offset)
            rows.append(dict(index=i,record_ns=t,header_ns=h,file=dst.name,sha256=receipt.sha(dst),raw_pcd_sha256=r['pcd_sha256'],raw_data_sha256=r['raw_data_sha256'],points=len(xyz),t_min=lo,t_max=hi,t_span=hi-lo,distinct_t=int(len(np.unique(offset))),record_minus_header_ns=t-h,
                hypothesis_end_ns=[h-hi+lo,h],hypothesis_start_ns=[h+lo,h+hi]))
            if len(rows)%20==0:print('timed scans',len(rows),'t span',hi-lo,flush=True)
            receipt.write(out/'timed-roster.json',rows)
    assert seen==lock['expected_count'] and len(rows)==len(old)
    spans=np.array([x['t_span'] for x in rows]);q.update(topic_count=seen,scans=len(rows),point_time_uint32_preserved=True,timed_roster_sha256=receipt.sha(out/'timed-roster.json'),source_roster_sha256=oldhash,
        raw_pcd_hash_equal_count=len(rows),t_span_raw_min=int(spans.min()),t_span_raw_max=int(spans.max()),t_span_raw_median=float(np.median(spans)),all_span_80_120ms_if_ns=bool(np.all((spans>=80_000_000)&(spans<=120_000_000))),header_origin_confirmed=False,point_time_unit_hypothesis='nanoseconds (verify against historical Ouster policy)',deskewed=False)
if __name__=='__main__':
    qp,out=map(Path,sys.argv[1:])
    L=receipt.read(U/'map5h/ARTIFACT_LOCK.json')['map5G-FPV2-transition-native-query-tape'];receipt.meta(L);receipt.tree(L,qp)
    old=receipt.read(qp/'query-roster.json');oldhash=receipt.sha(qp/'query-roster.json');assert oldhash==receipt.read(qp/'report.json')['roster_sha256']
    g.sample_stream=timed;g.main('FPV2-transition',out)
