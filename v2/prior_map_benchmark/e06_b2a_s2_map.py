"""Lossless XYZ geometry -> Lightning 100m static tile adapter and native map-load probe.
No sensor messages and no reference pose; functional point is map-derived preload only.
"""
import json,os,re,signal,subprocess,sys,time
from pathlib import Path
import numpy as np
import yaml
from e06_tape import sha
from prepare import read

def read_xyz(path):
    with path.open('rb') as f:
        h={}
        while True:
            line=f.readline().decode('ascii').strip()
            if not line:raise ValueError('PCD header')
            if line.startswith('#'):continue
            k,*v=line.split();h[k]=v
            if k=='DATA':break
        assert h['FIELDS']==['x','y','z'] and h['SIZE']==['4']*3 and h['TYPE']==['F']*3 and h['COUNT']==['1']*3 and h['DATA']==['binary']
        raw=f.read();n=int(h['POINTS'][0]);pts=np.frombuffer(raw,dtype='<f4').reshape(n,3)
        assert np.isfinite(pts).all()
        return pts

def write_tile(path,xyz):
    n=len(xyz);arr=np.zeros((n,4),dtype='<f4');arr[:,:3]=xyz
    with path.open('wb') as f:
        f.write((f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n').encode())
        f.write(arr.tobytes())
    with path.open('rb') as f:
        while f.readline()!=b'DATA binary\n':pass
        got=np.frombuffer(f.read(),dtype='<f4').reshape(n,4)
    assert np.array_equal(got[:,:3].view('<u4'),xyz.view('<u4')) and not got[:,3].any()

def compile_map(pcd,dst):
    pts=read_xyz(pcd);dst.mkdir(parents=True)
    # Upstream Pos2Grid uses float32 1/100 inverse cast to double, centered floor.
    keys=np.floor(pts[:,:2].astype(np.float64)*float(np.float32(.01))+.5).astype(np.int64)
    unique,ix,count=np.unique(keys,axis=0,return_inverse=True,return_counts=True)
    order=np.argsort(ix,kind='stable');offset=0;tiles=[];lines=['0 0 0']
    for i,(xy,n) in enumerate(zip(unique,count)):
        inds=order[offset:offset+n];offset+=int(n);tile=dst/f'{i}.pcd'
        write_tile(tile,pts[inds]);lines.append(f'{i} {xy[0]} {xy[1]} {i}.pcd')
        tiles.append(dict(id=i,grid=xy.tolist(),points=int(n),sha256=sha(tile)))
    assert offset==len(pts) and np.array_equal(np.sort(order),np.arange(len(pts)))
    # No query/GT pose. The most populated tile's first original point is a deterministic loader probe.
    idx=int(np.argmax(count));probe=pts[order[int(count[:idx].sum())]]
    lines+=['# functional points',f'geometry_probe {probe[0]:.9g} {probe[1]:.9g} {probe[2]:.9g} 0 0 0 1']
    (dst/'index.txt').write_text('\n'.join(lines)+'\n')
    return dict(input_points=len(pts),output_points=sum(t['points'] for t in tiles),tiles=tiles,index_sha256=sha(dst/'index.txt'),geometry_only=True,zero_intensity=True,downsampling=False,preload_policy='most-populated tile first original point; no reference/seed; not a localization pose')

def snapshot(d):return {p.name:sha(p) for p in sorted(d.iterdir()) if p.is_file()}

def main(ds,runtime,install,out):
    out.mkdir(parents=True,exist_ok=True)
    assert {p.name for p in runtime.iterdir()}=={'map.pcd','manifest.json'}
    m=read(runtime/'manifest.json');assert ds==m['dataset'] and sha(runtime/'map.pcd')==m['map_sha256']
    tiles=out/'tiles';receipt=compile_map(runtime/'map.pcd',tiles)
    receipt.update(dataset=ds,stage='E06-B2-A-S2-map-load',formal_accuracy=False,promotion=False,native_map_schema='centered 100m XY, index.txt and original XYZ with zero intensity',source_map_sha256=m['map_sha256'],native_loader_ok=False,localization_replay=False)
    before=snapshot(tiles)
    for f in tiles.iterdir():f.chmod(0o444)
    tiles.chmod(0o555)
    src=install/'lightning/lib/lightning/config/default_livox.yaml';cfg=yaml.safe_load(src.read_text())
    cfg['system'].update(dict(with_ui=False,with_2dui=False,with_g2p5=False,map_path=str(tiles),pub_tf=False,with_loop_closing=False,enable_lidar_loc_rviz=False))
    cfg['maps'].update(dict(load_dyn_cloud=False,save_dyn_when_quit=False,save_dyn_when_unload=False,with_dyn_area=False,delete_when_unload=False))
    cfg['lidar_loc'].update(dict(update_dynamic_cloud=False,init_with_fp=False,enable_dynamic_polygon=False))
    param=out/'params.yaml';param.write_text(yaml.safe_dump(cfg))
    exe=install/'lightning/lib/lightning/run_loc_online'
    log=out/'native-map.log'
    try:
        with log.open('w') as f:
            proc=subprocess.Popen([str(exe),'--config='+str(param)],cwd=out,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                end=time.monotonic()+120
                while time.monotonic()<end:
                    s=log.read_text(errors='replace')
                    # Exact native source log count; verify every tile loaded.
                    count=re.search(r'loaded chunks:\s*(\d+),\s*fps:\s*(\d+)',s)
                    if count and 'online loc node has been created.' in s:
                        assert int(count[1])==len(receipt['tiles']) and int(count[2])==1
                        receipt['native_loader_ok']=True
                        break
                    if proc.poll() is not None:raise RuntimeError('native loader exited '+str(proc.returncode))
                    time.sleep(.25)
                assert receipt['native_loader_ok'],'native loader qualification timeout'
            finally:
                if proc.poll() is None:
                    os.killpg(proc.pid,signal.SIGINT)
                    try:proc.wait(timeout=12)
                    except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
                receipt['native_exit_code']=proc.returncode
    finally:
        receipt['tiles_unchanged']=snapshot(tiles)==before;receipt['source_map_unchanged']=sha(runtime/'map.pcd')==m['map_sha256']
        (out/'receipt.json').write_text(json.dumps(receipt,indent=2)+'\n')
        print(receipt)
    assert receipt['tiles_unchanged'] and receipt['source_map_unchanged']
if __name__=='__main__':main(sys.argv[1],*map(lambda x:Path(x).resolve(),sys.argv[2:]))
