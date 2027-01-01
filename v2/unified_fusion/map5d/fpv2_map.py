"""Read only a precisely locked official map archive; no query trajectory use."""
import json,math,os,shutil,struct,subprocess,sys,tempfile
from pathlib import Path
import mag_inventory as inv
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'p3ar1'))
import receipt
ROOT='gdrive:FusionPortableV2_dataset_release/'
FILES={'campus':'groundtruth/map/campus/hkustgz_campus.7z','north':'groundtruth/map/campus/hkustgz_campus_north_building.7z','parking':'groundtruth/map/underground_parking/underground_parking_merge.7z'}
MAX=8*1024**3
def clean(path):return bool(path) and not path.startswith(('/','-')) and '\\' not in path and ':' not in path and all(x not in ('','.','..') for x in path.split('/')) and not any(ord(c)<32 for c in path)
def sample_geo(p,h):
    # Uniform binary vertex sampling only. Never describe it as an exact whole-map bounding box.
    if not h.get('valid'):return dict(sample_supported=False)
    header=h['header'];kind=p.suffix.lower();n=h['declared_points'];fmt=None
    if kind=='.pcd':
        tags={x.split()[0].upper():x.split()[1:] for x in header if x and not x.startswith('#')}
        if tags.get('DATA')!=['binary']:return dict(sample_supported=False,reason='not uncompressed binary PCD')
        names=tags['FIELDS'];sizes=list(map(int,tags['SIZE']));types=tags['TYPE'];counts=list(map(int,tags.get('COUNT',['1']*len(names))))
        lookup={('F',4):'f',('F',8):'d',('I',1):'b',('I',2):'h',('I',4):'i',('I',8):'q',('U',1):'B',('U',2):'H',('U',4):'I',('U',8):'Q'}
        fmts=[lookup.get((t,s)) for t,s in zip(types,sizes)]
        if None in fmts or len(names)!=len(sizes) or len(names)!=len(counts) or len(names)!=len(fmts):return dict(sample_supported=False)
        offsets={};stride=0
        for name,size,count,code in zip(names,sizes,counts,fmts):offsets[name]=(stride,code);stride+=size*count
        endian='<'
    else:
        fmt=next((x for x in header if x.startswith('format ')),None)
        if fmt not in ('format binary_little_endian 1.0','format binary_big_endian 1.0'):return dict(sample_supported=False,reason='not fixed binary PLY')
        endian='<' if 'little' in fmt else '>'
        lookup={'char':'b','uchar':'B','int8':'b','uint8':'B','short':'h','ushort':'H','int16':'h','uint16':'H','int':'i','uint':'I','int32':'i','uint32':'I','float':'f','float32':'f','double':'d','float64':'d'}
        offsets={};stride=0;vertex=False;first_element=next((x for x in header if x.startswith('element ')),None)
        if not first_element or not first_element.startswith('element vertex '):return dict(sample_supported=False,reason='vertex not first')
        for x in header:
            if x.startswith('element '):vertex=x.startswith('element vertex ')
            if vertex and x.startswith('property '):
                parts=x.split()
                if len(parts)!=3 or parts[1] not in lookup:return dict(sample_supported=False,reason='unsupported variable vertex properties')
                code=lookup[parts[1]];offsets[parts[2]]=(stride,code);stride+=struct.calcsize(endian+code)
    if not all(k in offsets for k in 'xyz') or not 0<stride<=16384:return dict(sample_supported=False)
    with p.open('rb') as f:
        for _ in header:f.readline(8192)
        start=f.tell()
        # For PCD the binary payload should have exactly the declared record count.
        assert start+n*stride<=p.stat().st_size,'truncated geometry'
        lo=[math.inf]*3;hi=[-math.inf]*3;finite=0;cnt=min(n,4096)
        for i in range(cnt):
            k=i*(n-1)//max(1,cnt-1);f.seek(start+k*stride);raw=f.read(stride)
            xyz=[struct.unpack_from(endian+offsets[a][1],raw,offsets[a][0])[0] for a in 'xyz']
            if all(math.isfinite(v) for v in xyz):
                finite+=1;lo=[min(a,b) for a,b in zip(lo,xyz)];hi=[max(a,b) for a,b in zip(hi,xyz)]
        return dict(sample_supported=True,samples=cnt,finite=finite,sampled_xyz_min=lo if finite else None,sampled_xyz_max=hi if finite else None,exact_bbox=False)
def main(case,prior,out):
    out.mkdir(parents=True,exist_ok=True)
    lock=receipt.read(H/'ARTIFACT_LOCK.json')['map5BR1-FPV2-source-inventory'];source=receipt.meta(lock);receipt.tree(lock,prior)
    base=inv.DATA['FPV2'];old=receipt.read(prior/'report.json');assert old['source_verified'] and old['inventory_complete']
    x=[z for z in receipt.read(prior/'source-inventory.json') if z['path']==FILES[case]]
    assert len(x)==1;x=x[0];assert x['md5'] and x['id'] and 0<x['bytes']<=2*1024**3
    q=dict(stage='source_recheck',dataset='FPV2',case=case,source_archive=x,inventory_lock=source,formal_accuracy=False,georeference_proven=False,overlap_proven=False,independence_proven=False,query_truth_used=False,promotion=False,geometry_checks=[])
    try:
      with tempfile.TemporaryDirectory(prefix='fpv2map-') as t:
        tmp=Path(t);conf=tmp/'rclone.conf';conf.touch(mode=0o600);conf.write_text(inv.config(os.environ.pop('DRIVE_CONFIG')))
        def run(args,timeout):
            p=subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=timeout)
            if p.returncode:raise RuntimeError('operation failed '+Path(args[0]).name+' exit='+str(p.returncode))
            return p.stdout
        def drive(args,timeout):return run(['rclone','--config',str(conf),'--log-level','ERROR','--stats','0','--retries','1','--timeout','90s',*args],timeout)
        s=inv.observed(json.loads(drive(['lsjson','--stat','--hash',ROOT+x['path']],120)))
        assert s['size']==x['bytes'] and s['md5']==x['md5'] and s['id']==x['id'],'official map metadata changed'
        q['stage']='archive_download';assert shutil.disk_usage(tmp).free>x['bytes']+2*1024**3
        archive=tmp/'source.7z';drive(['copyto',ROOT+x['path'],str(archive)],1800)
        assert archive.stat().st_size==x['bytes'] and inv.digest(archive,'md5')==x['md5'],'archive integrity'
        q.update(archive_sha256=inv.digest(archive,'sha256'),archive_payload_verified=True,stage='archive_inventory')
        receipt.write(out/'report.json',q)
        raw=run(['7z','l','-slt','-ba',str(archive)],180).decode('utf-8',errors='strict')
        entries=[]
        for block in raw.strip().split('\n\n'):
            a=dict(l.split(' = ',1) for l in block.splitlines() if ' = ' in l)
            if 'Path' in a and 'Size' in a:
                p=a['Path'];assert clean(p),'unsafe archive member'
                entries.append(dict(path=p,bytes=int(a['Size']),folder=a.get('Folder')=='+',attributes=a.get('Attributes',''),CRC=a.get('CRC')))
        assert entries and len({e['path'] for e in entries})==len(entries)
        receipt.write(out/'archive-members.json',entries)
        candidates=[v for v in entries if not v['folder'] and v['bytes']>0 and Path(v['path']).suffix.lower() in ('.pcd','.ply')]
        q['geometry_member_count']=len(candidates);q['candidate_members']=candidates
        q['stage']='geometry_check';allocated=0
        # Only direct geometry members, bounded by runner disk. No reference trajectory.
        for i,m in enumerate(sorted(candidates,key=lambda v:(-v['bytes'],v['path']))):
            if len(q['geometry_checks'])>=2:break
            if allocated+m['bytes']>MAX or shutil.disk_usage(tmp).free<m['bytes']+2*1024**3:continue
            dest=tmp/('extracted'+str(i));dest.mkdir()
            run(['7z','x','-y','-spd','-o'+str(dest),str(archive),m['path']],1200)
            p=dest/m['path'];assert p.is_file() and not p.is_symlink() and p.resolve().is_relative_to(dest.resolve()) and p.stat().st_size==m['bytes']
            h=inv.header(p);q['geometry_checks'].append(dict(m,sha256=inv.digest(p,'sha256'),header=h,sample=sample_geo(p,h)))
            allocated+=m['bytes'];shutil.rmtree(dest);receipt.write(out/'report.json',q)
        q.update(stage='archive_qualification_finished',member_inventory_complete=True,geometry_payload_header_qualified=any(z['header']['valid'] for z in q['geometry_checks']),note='Official archive integrity, declared geometry and sampled bounds only; not proof of query overlap, survey datum or calibration.')
    finally:
        receipt.write(out/'report.json',q);print(json.dumps(q),flush=True)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
