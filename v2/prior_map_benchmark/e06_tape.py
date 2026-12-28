"""E06-A raw continuous sensor tape audit, no reference or query scan output to runtime."""
from pathlib import Path
import sys,json,sqlite3,hashlib,struct,tempfile,zipfile
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from prepare import HERE,read,digest
from bags import jeplo,gt_rows
from hard01 import unpack,acquire_one,pair
from controlled import head
Q=read(HERE/'e06-a-request.json')
def quant(a):
    a=np.asarray(a)
    return [float(x) for x in np.percentile(a,[0,50,95,99,100])] if len(a) else None
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def streams(paths):
    data={};sources=[]
    for path in paths:
        with sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
            db.execute('PRAGMA trusted_schema=OFF')
            src={'db3_sha256':sha(path),'bytes':path.stat().st_size,'topics':{}}
            for i,name,typ,ser in db.execute('SELECT id,name,type,serialization_format FROM topics'):
                count=db.execute('SELECT count(*) FROM messages WHERE topic_id=?',(i,)).fetchone()[0]
                src['topics'][name]={'type':typ,'serialization':ser,'count':count}
                cls=typ.rsplit('/',1)[-1]
                if cls not in ('CustomMsg','Imu','PointCloud2'):continue
                assert ser=='cdr'
                st=data.setdefault(name,dict(type=typ,t=[],bag=[],frame=set(),acc=[],gyro=[],span=[],timebase_error=[],points=[],invalid_shape=0,invalid_offsets=0))
                assert st['type']==typ
                fields='timestamp,data' if cls!='PointCloud2' else 'timestamp,substr(data,1,256)'
                for bag,buf in db.execute('SELECT '+fields+' FROM messages WHERE topic_id=? ORDER BY timestamp,id',(i,)):
                    t,h=head(buf)
                    _,_,ln=struct.unpack_from('<iII',buf,4)
                    st['t'].append(t);st['bag'].append(bag);st['frame'].add(buf[16:16+ln-1].decode('utf-8'))
                    if cls=='Imu':
                        wr=np.array(struct.unpack_from('<ddd',buf,h+8*13));ac=np.array(struct.unpack_from('<ddd',buf,h+8*25))
                        assert np.isfinite(wr).all() and np.isfinite(ac).all()
                        st['acc'].append(float(np.linalg.norm(ac)));st['gyro'].append(float(np.linalg.norm(wr)))
                    elif cls=='CustomMsg':
                        try:
                            tb,n,_,count=struct.unpack_from('<QIII',buf,h)
                            if not(n==count and n>0 and 20*n-1<=len(buf)-h-20<=20*n+4):
                                st['invalid_shape']+=1;continue
                            dt=np.ndarray((n,),dtype='<u4',buffer=buf,offset=h+20,strides=(20,))
                            span=int(dt.max());st['points'].append(int(n));st['span'].append(span);st['timebase_error'].append(int(tb)-t)
                            if span>=160000000:st['invalid_offsets']+=1
                        except (struct.error,ValueError):st['invalid_shape']+=1
            sources.append(src)
    return data,sources

def main(ds,consumer,out):
    cfg=Q['data'][ds];out.mkdir(parents=True,exist_ok=True)
    ci=read(consumer/'index.json')
    assert ci['dataset']==ds and ci['map_sha256']==cfg['map_sha256']==sha(consumer/ci['map'])
    result=dict(stage='E06-A-tape',dataset=ds,qualified_source=False,formal_accuracy=False,promotion=False,runtime_ready=False,geometry_map_sha256=cfg['map_sha256'],consumer_index_sha256=digest(consumer/'index.json'),reference_runtime_access=False,reference_session_alignment_verified=False)
    def save():(out/'receipt.json').write_text(json.dumps(result,indent=2)+'\n')
    save()
    try:
        with tempfile.TemporaryDirectory(dir=None,prefix='e06-sensor-') as t:
            t=Path(t);raw={}
            if ds=='D03':paths,gt=jeplo('EIL_Box',t,raw)
            else:
                hist=read(HERE/'evidence/hard01.json')
                with ThreadPoolExecutor(2) as pool:
                    fs=[pool.submit(unpack,t,k,hist) for k in ('a','b')]
                    gz=acquire_one(t,'gt.zip',hist['gt.zip'])
                    with zipfile.ZipFile(gz) as z:gt=gt_rows(z.read('gt/traj_lidar_outdoor_hard_01.txt'))
                    paths=[x.result() for x in fs]
                raw={k:hist[k] for k in ('gt.zip','outdoor_hard_01a.zip','outdoor_hard_01b.zip')}
            data,sources=streams(paths);result.update(raw_locks=raw,source_files=sources)
            by={}
            for nm,x in data.items():
                typ=x['type'].rsplit('/',1)[-1];assert typ not in by;by[typ]=(nm,x)
            _,lid=by['CustomMsg'];_,imu=by['Imu']
            lt=np.array(lid['t'],dtype=np.int64);it=np.array(imu['t'],dtype=np.int64)
            assert len(lt)==cfg['custom_count'] and len(gt)==cfg['reference_count']
            assert np.all(np.diff(lt)>0) and np.all(np.diff(it)>0)
            if ds=='D04':assert len(by['PointCloud2'][1]['t'])==cfg['pointcloud2_count']
            start=int(lt[0]);stop=start+int(Q['timing']['clip_seconds']*1e9)
            result['stream_summary']={}
            for nm,x in data.items():
                t=np.array(x['t'],dtype=np.int64);bag=np.array(x['bag'],dtype=np.int64)
                gaps=np.diff(t);clip=(t>=start)&(t<stop)
                rec=dict(type=x['type'],count=len(t),frames=sorted(x['frame']),header_non_increasing=int((gaps<=0).sum()),gap_ms_p0_p50_p95_p99_max=quant(gaps*1e-6),bag_minus_header_ms_p0_p50_p95_p99_max=quant((bag-t)*1e-6),duration_s=float((t[-1]-t[0])*1e-9),clip_count=int(clip.sum()))
                if x['acc']:
                    rec.update(acceleration_norm_raw=quant(x['acc']),gyro_norm_raw=quant(x['gyro']),first_5s_acceleration_norm_raw=quant(np.array(x['acc'])[(t>=start)&(t<start+5000000000)]),acc_unit_status='requires explicit native adapter scale; no automatic change')
                if x['span']:
                    rec.update(point_count=quant(x['points']),point_offset_max_ns=quant(x['span']),timebase_minus_header_ns=quant(x['timebase_error']),invalid_shape=x['invalid_shape'],offset_span_ge_160ms=x['invalid_offsets'],structurally_decoded=len(x['span']))
                result['stream_summary'][nm]=rec
            j=np.searchsorted(it,lt);inside=(j>0)&(j<len(it));jj=j[inside]
            result['lidar_header_imu_bracket']=dict(n=len(lt),inside=int(inside.sum()),gap_within_20ms=int((it[jj]-it[jj-1]<=Q['timing']['imu_gap_ns']).sum()),gap_ms=quant((it[jj]-it[jj-1])*1e-6))
            result['clip']=dict(start_policy='first native lidar header, no GT selection',seconds=60,stream_counts={k:v['clip_count'] for k,v in result['stream_summary'].items()},time_origin_rewrite=False)
            # Reference timing separately evaluated; no poses or timestamp lists are exported to native runtime.
            rt=np.array([a for a,_ in gt],dtype=np.int64)
            assert np.all(np.diff(rt)>0)
            if ds=='D04':
                pc=np.array(by['PointCloud2'][1]['t'],dtype=np.int64)
                _,result['pc2_reference_pair']=pair(pc,rt)
                _,result['pc2_custom_pair']=pair(pc,lt)
            else:
                k=np.searchsorted(rt,lt);present=(k>0)&(k<len(rt));ki=k[present]
                result['reference_bracket']=dict(n=len(lt),inside=int(present.sum()),within_30ms=int((rt[ki]-rt[ki-1]<=30000000).sum()))
            result.update(qualified_source=True,continuous_source_audit_complete=True,reference_count=len(gt),runtime_input_topics={k:v['type'] for k,v in result['stream_summary'].items()},native_replay_status='await calibrated schema adapters, units, initial-pose and frame contract; not a replay')
    finally:save()
    print(ds,'source audit complete',result['stream_summary'])
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
