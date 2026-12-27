"""Validate only the immutable map / raw query artifacts; emit isolated XYZ PCD."""
import hashlib,json,pathlib,sys,struct,math,random
P=pathlib.Path
base=P(__file__).resolve().parents[1]/'unified_fusion'/'map0'
lock=json.loads((base/'assets-lock.json').read_text())
idx=json.loads((base/'scan-index.json').read_text())
raw=P(sys.argv[1]); out=P(sys.argv[2]); blind=P(sys.argv[3])
out.mkdir(parents=True,exist_ok=True);blind.mkdir(parents=True,exist_ok=True)
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def receipt(alias):
    x=lock['artifacts'][alias];d=raw/alias
    rows=[[p.relative_to(d).as_posix(),p.stat().st_size,sha(p)] for p in sorted(d.rglob('*')) if p.is_file()]
    assert all(not p.is_symlink() for p in d.rglob('*'))
    assert len(rows)==x['extracted_file_count']
    assert sum(r[1] for r in rows)==x['extracted_bytes']
    assert hashlib.sha256(json.dumps(rows,separators=(',',':'),ensure_ascii=False).encode()).hexdigest()==x['extracted_tree_sha256']
    return rows
def xyz(p,dest):
    with p.open('rb') as f:
        h={}
        while True:
            line=f.readline();assert line and len(line)<1024
            a=line.decode('ascii').split()
            if a and not a[0].startswith('#'):h[a[0]]=a[1:]
            if a[:1]==['DATA']:break
        assert h['DATA']==['binary'] and h['FIELDS'] in (['x','y','z'],['x','y','z','intensity']), (p,h)
        width=len(h['FIELDS']);assert h['SIZE']==['4']*width and h['TYPE']==['F']*width and h['COUNT']==['1']*width, (p,h)
        b=f.read(); n=int(h['POINTS'][0]);assert len(b)==4*width*n
    q=bytearray()
    for values in struct.iter_unpack('<'+'f'*width,b):
        assert all(map(math.isfinite,values))
        q.extend(struct.pack('<fff',*values[:3]))
    header=f'VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n'
    dest.write_bytes(header.encode()+q)
    return n
assert idx['source_frame']=='imu'
rows={k:receipt(k) for k in ('full','source','source_preflight')}
m=json.loads((raw/'full'/'manifest.json').read_text())
p=json.loads((raw/'source_preflight'/'c2-source-on'/'map_manifest.json').read_text())
assert m['source_sequence']=='construction_seq1' and not m['query_data_used_for_retention']
assert p['source_sequence']=='construction_seq1' and p['query_sequence_reserved']=='construction_seq2' and not p['uses_query_data'] and not p['uses_gnss_in_mapping']
assert sha(raw/'full'/'map.pcd')==lock['map_sha256']==p['map_sha256']
assert xyz(raw/'full'/'map.pcd',blind/'map.pcd')==416818
packets=idx['packets'];assert len(packets)==587
assert len({x['file'] for x in packets})==587
assert set(x['file'] for x in packets)=={p.name for p in (raw/'source'/'dense').glob('*.pcd')}
r=random.Random(61227); ids=list(range(len(packets)));r.shuffle(ids)
mapping=[]
(blind/'query').mkdir(exist_ok=True)
for i,x in zip(ids,packets):
    src=raw/'source'/'dense'/x['file'];assert sha(src)==x['sha256']
    name=f'q{i:04d}.pcd';dest=blind/'query'/name
    n=xyz(src,dest);mapping.append({'opaque_id':name,'source_file':x['file'],'source_ns':x['source_ns'],'point_count':n,'xyz_sha256':sha(dest)})
(out/'evaluator-only-mapping.json').write_text(json.dumps(mapping,indent=2))
(out/'construction.json').write_text(json.dumps({'status':'historical_geometry_integrity_qualified','map_points':416818,'queries':587,'map_sha256':sha(blind/'map.pcd'),'frame':'imu','source_sampling':'historical ~1 Hz','formal_pose_benchmark_admitted':False,'reason':'continuous independent pose GT and native-rate data not in fixture','artifacts':{k:{'files':len(v),'id':lock['artifacts'][k]['id']} for k,v in rows.items()}},indent=2))
