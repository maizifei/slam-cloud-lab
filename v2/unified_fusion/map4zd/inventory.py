"""Scope read-only rclone to the previously qualified dataset folder. No personal root listing."""
import base64,configparser,hashlib,json,os,re,subprocess,sys,tempfile
from pathlib import Path
DATA={
 'FPV2':dict(directory='FusionPortableV2_dataset_release',sentinel='sensor_data/ugv_transition00.7z',bytes=14779194746,md5='4f767b54529a45b63ce30a89c0fbcd39',queries=['ugv_transition00'],scene=['transition']),
 'MAG4D':dict(directory='IROS26_Mag4D',sentinel='bags/campus_day_fwd_01/metadata.yaml',bytes=2984,md5='aef6334035d17adfc97bfc9dd4c4ff18',queries=['campus_day_fwd_01','circle_day_fwd_rev_06'],scene=['campus','circle'])
}
CAP=256*1024**2
def config(raw):
    opts=[raw]
    try:opts.append(base64.b64decode(raw.strip(),validate=True).decode())
    except (ValueError,UnicodeError):pass
    for s in opts:
        try:
            p=configparser.ConfigParser(interpolation=None);p.read_string(s)
            if p.get('gdrive','type',fallback='')=='drive':return s
        except configparser.Error:pass
    raise ValueError('configured gdrive remote unavailable')
def write(path,doc):path.write_text(json.dumps(doc,indent=2,allow_nan=False)+'\n')
def digest(path,method):
    with path.open('rb') as f:return hashlib.file_digest(f,method).hexdigest()
def header(p):
    with p.open('rb') as f:
        result=[];kind=p.suffix.lower();total=0
        for n in range(500):
            b=f.readline(8192);total+=len(b)
            if not b or len(b)>8191 or total>128*1024:break
            try:s=b.decode('ascii').strip()
            except UnicodeError:break
            result.append(s)
            if (kind=='.ply' and s=='end_header') or (kind=='.pcd' and s.upper().startswith('DATA ')):
                break
    if not result:return dict(valid=False)
    if kind=='.ply':
        count=next((int(x.split()[2]) for x in result if re.fullmatch(r'element vertex [0-9]+',x)),0)
        # Only properties of the vertex element are relevant.
        props=[];is_vertex=False
        for x in result:
            if x.startswith('element '):is_vertex=x.startswith('element vertex ')
            if is_vertex and x.startswith('property '):props.append(x.split()[-1])
        valid=result[0]=='ply' and result[-1]=='end_header' and count>0 and {'x','y','z'}<=set(props)
    else:
        count=next((int(x.split()[1]) for x in result if re.fullmatch(r'POINTS [0-9]+',x,re.I)),0)
        props=next((x.split()[1:] for x in result if x.upper().startswith('FIELDS ')),[])
        valid=result[-1].upper().startswith('DATA ') and count>0 and {'x','y','z'}<=set(props)
    return dict(valid=valid,declared_points=count,fields=props,header=result)
def main(dataset,out):
    d=DATA[dataset];out.mkdir(parents=True,exist_ok=True)
    q=dict(dataset=dataset,source_directory=d['directory'],stage='access',source_verified=False,inventory_complete=False,query_sessions=d['queries'],map_payload_checks=[],formal_admission=False,independent_traversal_proven=False,overlap_proven=False,georeference_proven=False,reference_point_proven=False,promotion=False)
    try:
      with tempfile.TemporaryDirectory(prefix='map5b-') as t:
        tmp=Path(t);c=tmp/'rclone.conf';c.touch(mode=0o600);c.write_text(config(os.environ.pop('DRIVE_CONFIG')))
        def run(args,timeout):
            # Never include subprocess stderr or config/token in output artifacts.
            p=subprocess.run(['rclone','--config',str(c),'--log-level','ERROR','--stats','0','--retries','1','--timeout','60s',*args],stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=timeout)
            if p.returncode:raise RuntimeError('rclone operation failed: '+args[0]+' exit='+str(p.returncode))
            return p.stdout
        root='gdrive:'+d['directory']
        sentinel=json.loads(run(['lsjson','--stat','--hash',root+'/'+d['sentinel']],120))
        assert sentinel['Size']==d['bytes'] and sentinel.get('Hashes',{}).get('MD5','').lower()==d['md5'],'previously locked source sentinel mismatch'
        q.update(source_verified=True,stage='inventory',sentinel=dict(path=d['sentinel'],size=sentinel['Size'],md5=d['md5'],id=sentinel.get('ID')))
        entries=json.loads(run(['lsjson','--recursive','--max-depth','4','--hash','--files-only',root],240))
        # Store only relevant dataset file metadata; no personal Drive enumeration.
        def meta(x):return dict(path=x['Path'],bytes=x['Size'],md5=x.get('Hashes',{}).get('MD5'),id=x.get('ID'),modified_time=x.get('ModTime'))
        def safe(p):return not p.startswith('/') and not any(x in ('','.','..') for x in p.split('/')) and not any(ord(c)<32 for c in p) and '\\' not in p and ':' not in p
        records=[meta(x) for x in entries if safe(x['Path'])]
        assert len(records)==len(entries)
        assert len({x['path'] for x in records})==len(records),'ambiguous paths'
        write(out/'source-inventory.json',records)
        q.update(inventory_complete=True,inventory_max_depth=4,total_files=len(records),stage='payload_check')
        maps=[];docs=[]
        for x in records:
            p=x['path'].lower();suffix=Path(p).suffix
            if suffix in ('.pcd','.ply','.las','.laz','.e57') or (suffix in ('.7z','.zip','.tar','.gz') and ('map' in p) and not p.startswith(('sensor_data/','bags/'))):
                same=any(n in p for n in d['queries']);scene=any(n in p for n in d['scene'])
                maps.append(dict(x,session_name_relation='query_named' if same else 'possible_other_scene_traversal' if scene else 'unknown',name_only_not_independence=True))
            elif suffix in ('.txt','.md','.json','.yaml','.yml','.csv','.pdf') and any(k in p for k in ('map','calib','geo','frame','pose','readme','summary','groundtruth','ground_truth','gt')):
                docs.append(x)
        write(out/'map-candidates.json',maps);write(out/'metadata-candidates.json',docs)
        q.update(map_candidates=len(maps),metadata_candidates=len(docs))
        picks=[x for x in maps if Path(x['path']).suffix.lower() in ('.pcd','.ply') and 0<x['bytes']<=CAP and x['md5']]
        picks.sort(key=lambda x:({'possible_other_scene_traversal':0,'unknown':1,'query_named':2}[x['session_name_relation']],x['bytes'],x['path']))
        # At most two geometries, no sensor bags or large archives; retain hashes/header only.
        for i,x in enumerate(picks[:2]):
            dst=tmp/('map'+str(i)+Path(x['path']).suffix.lower())
            run(['copyto',root+'/'+x['path'],str(dst)],600)
            assert dst.stat().st_size==x['bytes'] and digest(dst,'md5')==x['md5'].lower(),'metadata/payload mismatch'
            h=header(dst);q['map_payload_checks'].append(dict(x,sha256=digest(dst,'sha256'),payload_integrity=True,header=h));dst.unlink()
            write(out/'report.json',q)
        q.update(stage='inventory_completed',candidate_status='payload_header_checked' if q['map_payload_checks'] else 'no_small_direct_geometry_payload',note='Names and bytes do not prove independent overlap, CRS, datum, or calibration. No map accepted for formal trial.')
    finally:
        write(out/'report.json',q);print(json.dumps(q),flush=True)
if __name__=='__main__':main(sys.argv[1],Path(sys.argv[2]))
