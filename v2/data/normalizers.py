"""Data conversion adapters only; each returns a sensors-only bag, reference and calibration."""
import sqlite3
import sys
import ast
import builtins
import symtable
from common import *

def copy(src,dst):
    p=P(dst);p.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(src,p)

def rtk(spec, bundle):
    seq=spec['sequence'];s=spec['sequence_lock']
    reserve=12*1024**3
    require(digest('data/source.db3')==s['sha256'], 'bad raw RTK file')
    with sqlite3.connect('file:data/source.db3?mode=ro',uri=True) as c:
        rows=c.execute("SELECT t.name,count(*),coalesce(sum(length(m.data)),0) FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name IN ('/livox/lidar','/livox/imu','/gnss/fix') GROUP BY t.name").fetchall()
    require(len(rows)==3 and all(n>0 for _,n,_ in rows),'source streams missing')
    require_space(sum(row[2] for row in rows)*3//2+2*1024**3+reserve)
    out=P('conversion.json')
    # Exactly frozen converter; requires only ROS messages, not algorithm packages.
    run(sys.executable,'scripts/convert_bag.py','data/source.db3',f'data/eval/data/{seq}/rtk.txt','data/converted','--duration','0','--evidence',out)
    a=read(out);w=a['written']
    require([w[k] for k in ('/livox/lidar','/livox/imu','/gnss/fix')]==s['counts'] and a['invalid_lidar_count']==0 and a['terminal_empty_audit']['interior_pass'],'RTK conversion mismatch')
    import numpy as np
    r=np.loadtxt(f'data/eval/data/{seq}/rtk.txt')
    require(len(r)>100 and np.isfinite(r).all() and np.all(np.diff(r[:,0])>0) and .09<=np.median(np.diff(r[:,0]))<=.11,'native RTK cadence mismatch')
    shutil.move('data/converted',bundle/'sensors')
    copy(f'data/eval/ground_truth/{seq}.csv',bundle/'reference/control_points.csv')
    copy(f'data/eval/data/{seq}/rtk.txt',bundle/'reference/rtk_quality_sidecar.txt')
    P('data/source.db3').unlink()
    return a,spec['calibration'],{'lidar':'livox_ros_driver2/msg/CustomMsg','semantics':'native message stamps retained; scan-end derived by consumer','gnss_hz':10,'gnss_quality':[4]},{spec['topics'][role]:w[source] for role,source in [('lidar','/livox/lidar'),('imu','/livox/imu'),('gnss','/gnss/fix')]}

def unbound_globals(text):
    """Detect unresolved global names in the actual patched decoder, not just syntax."""
    table=symtable.symtable(text,'msn-decoder','exec')
    bound={s.get_name() for s in table.get_symbols() if s.is_assigned() or s.is_imported() or s.is_namespace()}
    allowed=bound | set(dir(builtins)) | {'__file__','__name__','__package__','__spec__','__doc__'}
    def walk(t):
        out={s.get_name() for s in t.get_symbols() if s.is_referenced() and s.is_global() and s.get_name() not in allowed}
        for child in t.get_children():out.update(walk(child))
        return out
    return walk(table)

def patch_msn(spec, root=P('.')):
    """Remove algorithm YAML reads/writes from exact frozen decoder sources.
    Calibration numbers came from the previous frozen physical sensor contract.
    Fail closed if the expected exact text is no longer present.
    """
    cal=spec['calibration']
    for rel in ('experiments/run13c/prepare.py','experiments/run13c_r4/prepare.py'):
        p=P(root)/rel
        txt=p.read_text()
        start=txt.index("base=yaml.safe_load(pathlib.Path('config/rtk_slam/experiment.yaml').read_text())")
        stop=txt.index('# Inspect truth file independently;',start)
        old=txt[start:stop]
        require(old.count("pathlib.Path('config/rtk_slam/experiment.yaml')")==2 and "dataset_config.yaml" in old,'unexpected frozen MSN calibration block')
        new=f"""frames={cal!r}
IL=np.array(frames['t_imu_lidar_m']);IR=np.array(frames['r_imu_lidar_row_major']).reshape(3,3)
frames['t_imu_antenna_m']=(IL+IR@R.T@(np.array(cfg['antlever'])-t)).tolist()
frames['t_imu_base_m']=(IL+IR@R.T@(-t)).tolist()
(E/'sensor_calibration.json').write_text(json.dumps(frames,indent=2))
"""
        txt=txt[:start]+new+txt[stop:]
        # These summary fields used to read the YAML-derived base object.
        # Preserve their values while eliminating the obsolete algorithm config dependency.
        for key in ('t_imu_antenna_m','t_imu_base_m'):
            old_ref=f"base['frames']['{key}']"
            require(txt.count(old_ref)==1,'unexpected frozen summary calibration reference: '+key)
            txt=txt.replace(old_ref,f"frames['{key}']")
        if 'run13c_r4' in rel:
            start=txt.index("    lio_path=pathlib.Path('config/rtk_slam/super_lio.yaml')")
            stop=txt.index("    summary['raw_counts_by_topic']",start)
            old=txt[start:stop]
            require("lio_path.write_text" in old and "super_lio_input_delta.json" in old,'unexpected frozen decoder config block')
            txt=txt[:start]+"    assert mapping['super_lio_lidar_type']==3\n"+txt[stop:]
        require('config/rtk_slam/' not in txt, 'algorithm configuration dependency remains')
        tree=ast.parse(txt)
        removed={'base','lio_path','before','after','params'}
        require(not any(isinstance(n,ast.Name) and n.id in removed for n in ast.walk(tree)), 'stale algorithm-calibration variable in decoder')
        missing=unbound_globals(txt)
        require(not missing,'unbound global names in patched decoder: '+str(sorted(missing)))
        p.write_text(txt)

def msn(spec,bundle):
    seq=spec['sequence'];s=spec['sequence_lock']
    patch_msn(spec)
    env=dict(os.environ,MSN_SEQUENCE=seq)
    run(sys.executable,'experiments/run13c6/prepare_input.py',env=env)
    a=read('evidence/run13b/input_audit.json');w=a['written']
    actual=[w[k] for k in ('/livox/imu','/livox/lidar','/byh_uav/ZEDF9P')]
    require(actual==s['counts'] and a['fixed_input_coverage']>=.90,'MSN counts differ from locked sequence')
    raw=P('msn_data/msn-de-campus/extracted')/seq
    shutil.move('data/msn_converted',bundle/'sensors')
    copy(raw/'GroundTruth.TXT',bundle/'reference/GroundTruth.TXT')
    choice=read('inventory/selection.json')[0]
    copy(raw/'GNSS/raw'/choice['rtk_file'],bundle/'reference/rtklib.pos')
    copy(raw/'config.yaml',bundle/'reference/source_calibration.yaml')
    d=read('evidence/run13c6/decoder_selection.json')
    decoder=d['decoder'];pc2=decoder.endswith('run13c_r4/prepare.py')
    return a,read('evidence/run13b/sensor_calibration.json'),{'lidar':'sensor_msgs/msg/PointCloud2' if pc2 else 'livox_ros_driver2/msg/CustomMsg','decoder_selection':d,'semantics':'frozen native timing decoder; PC2 XYZIT if detected','gnss_hz':1,'gnss_quality':[1]},{spec['topics'][role]:n for role,n in [('lidar',actual[1]),('imu',actual[0]),('gnss',actual[2])]}

def reduce_i2nav(spec):
    from rosbags.rosbag1 import Reader, Writer
    rows=read('report/source.json');root=P('raw-onedrive');dest=P('prepared')
    dest.mkdir()
    required=set(spec['topics'].values())
    for x in rows:
        p=root/x['Path'];require(p.stat().st_size==x['Size'],'raw size changed')
        if p.suffix!='.bag':copy(p,dest/x['Path'])
    p=next(root/x['Path'] for x in rows if x['Path'].endswith('.bag'))
    with Reader(p) as r:
        chosen=[c for c in r.connections if c.topic in required]
        require({c.topic for c in chosen}==required,'required streams absent')
        counts={}
        with Writer(dest/'sensors.bag') as w:
            mapping={c.id:w.add_connection(c.topic,c.msgtype,msgdef=c.msgdef.data,md5sum=c.digest) for c in chosen}
            for c,t,data in r.messages(connections=chosen):
                w.write(mapping[c.id],t,data);counts[c.topic]=counts.get(c.topic,0)+1
        require(all(counts.get(c.topic,0)==sum(k.msgcount for k in chosen if k.topic==c.topic) for c in chosen),'reduced bag count mismatch')
    copy('report/source.json',dest/'source.json');write(dest/'counts.json',counts)
    write(dest/'sha256.json',{str(p.relative_to(dest)):digest(p) for p in sorted(dest.rglob('*')) if p.is_file()})
    shutil.rmtree(root)

def valid_i2nav(spec, root='i2nav_ready'):
    p=P(root)
    verify_files(p,read(p/'sha256.json'))
    verify_files(p,spec['sequence_lock']['payload_lock'])
    require(read(p/'conversion.json')['counts']==spec['sequence_lock']['counts'],'i2Nav normalized counts mismatch')
    require(read(p/'contract.json')['truth_evaluation_only'] is True,'truth isolation contract missing')

def valid_reduced(spec):
    p=P('prepared');verify_files(p,read(p/'sha256.json'))
    require(hashlib.sha256(bytes.fromhex(digest(p/'source.json'))).hexdigest()==spec['source']['source_manifest_hashfiles_sha256'],'reduced source manifest mismatch')
    expected=dict(spec['sequence_lock']['counts']);expected[spec['topics']['lidar']]+=1
    require(read(p/'counts.json')==expected,'reduced bag counts mismatch')

def i2nav(spec,bundle):
    if not P('i2nav_ready').exists():
        if not P('prepared').exists():reduce_i2nav(spec)
        valid_reduced(spec)
        run(sys.executable,'i2nav/prepare_ros2.py')
    valid_i2nav(spec)
    p=P('i2nav_ready');a=read(p/'conversion.json');cal=read(p/'contract.json')
    # Move only sensor bag; truth physically isolated at the handoff.
    shutil.move(p/'bag',bundle/'sensors')
    for q in ('truth_mid360_enu_flu.tum','truth_adis_ned_unix.tum'):
        copy(p/q,bundle/'reference'/q)
    return a,{k:cal[k] for k in ('T_I_L','T_A_L','T_A_I','gnss_lever_I_m')},{'lidar':'livox_ros_driver2/msg/CustomMsg','semantics':cal['lidar_stamp_semantics'],'gnss_hz':1,'gnss_quality':'preserve original status/covariance; estimator strategy separate','imu_frame':cal['imu_frame_id'],'native_contract_hash':spec['sequence_lock']['payload_lock']['contract.json']},a['counts']

NORMALIZERS={'rtk-slam':rtk,'msn-de':msn,'i2nav-robot':i2nav}
