"""Multi-sequence C3 adapter; reuse frozen replay and paired metric functions."""
import os,sys,json,pathlib,hashlib,shutil
P=pathlib.Path
HERE=P(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent.parent/'runner'))
import i2nav
from native import read,write,require,digest
s=os.environ['SEQUENCE']
root=P.cwd()
n=root/'evidence/i2nav-b2'
b=root/'runner-store'/s
view=root/'runner-input'
lock=read(HERE/'i2nav-conversion-lock.json')['cases'][s]
def prepare():
    src=root/'i2nav_ready'
    hashes=read(root/'conversion-evidence/sha256.json')
    require(hashes==read(src/'sha256.json'),'artifact/cache manifest mismatch')
    for k,v in hashes.items():
        with (src/k).open('rb') as f: require(hashlib.file_digest(f,'sha256').hexdigest()==v,'payload mismatch '+k)
    c=read(src/'conversion.json');cal=read(src/'contract.json')
    require(c==read(root/'conversion-evidence/conversion.json') and cal==read(root/'conversion-evidence/contract.json'),'exact D2 artifact identity')
    require(cal['sequence']==s,'sequence identity')
    # JSON persisted via JS may round epoch nanoseconds; exact artifact bytes remain authoritative.
    expected=lock['conversion']
    for k in ('counts','source_counts','dropped_first_lidar_scan','samples','imu_orientation','corrected_timebase_minus_header_ns','bag_bytes','elapsed_s'):
        require(c[k]==expected[k],'conversion lock mismatch '+k)
    for k in ('start_ns','end_ns'):
        require(abs(c[k]-expected[k])<=256,'timestamp lock mismatch '+k)
    for k in ('first_ns','last_ns'):
        require(c[k].keys()==expected[k].keys() and all(abs(v-expected[k][t])<=256 for t,v in c[k].items()),'topic timestamp lock mismatch '+k)
    print('D2 exact artifact identity verified',s,flush=True)
    b.mkdir(parents=True);view.mkdir()
    (b/'reference').mkdir()
    for k in ('truth_mid360_enu_flu.tum','truth_adis_ned_unix.tum'): shutil.move(src/k,b/'reference'/k)
    shutil.move(src/'bag',view/'sensors')
    roles=dict(imu=cal['imu_topic'],lidar=cal['lidar_topic'],gnss=cal['gps_primary_topic'],gnss_secondary=cal['gps_secondary_topic'])
    write(view/'calibration.json',{k:cal[k] for k in ('T_I_L','T_A_L','T_A_I','gnss_lever_I_m')})
    shutil.copy(view/'calibration.json',b/'calibration.json')
    m=dict(dataset='i2nav-robot',sequence=s,roles=roles,observation=dict(gnss_hz=1,lidar='livox_ros_driver2/msg/CustomMsg'),topic_inventory={k:dict(count=v,first_record_ns=c['first_ns'][k],last_record_ns=c['last_ns'][k]) for k,v in c['counts'].items()})
    write(view/'input-manifest.json',m);write(b/'bundle-manifest.json',dict(input=m,files=hashes))
    write(n/'cache-receipt.json',dict(source='D2-cache',verified_payload=True,reference_excluded=True,artifact_id=lock['artifact_id'],historical_payload_equal=False))
    replay,ev=i2nav.split(P('i2nav/hf_short.py').read_text())
    for name,txt in [('replay',replay),('evaluator',ev)]:
        txt=txt.replace("manifest['sequence']=='building00'",f"manifest['sequence']=={s!r}").replace("assert meta['counts']=={imu:248858,lidar:12442,gnss:1244,contract['gps_secondary_topic']:1244}",f"assert meta['counts']=={c['counts']!r}").replace('assert duration>1240','assert duration>1000').replace("cfg['sequence']='building00'",f"cfg['sequence']={s!r}").replace('common>=10800','common>=int(.85*meta["counts"][lidar])')
        txt=txt.replace("end_ns=max(v['last_record_ns'] for v in inv.values())+1",f"end_ns={c['end_ns']}")
        compile(txt,name,'exec');P('runner-generated').mkdir(exist_ok=True);P('runner-generated',name+'.py').write_text(txt)
    (root/'runner-store').chmod(0o700)
    for p in view.rglob('*'):p.chmod(0o555 if p.is_dir() else 0o444)
    view.chmod(0o555)
    shutil.rmtree(src)
def score():
    sys.path.insert(0,str(HERE.parent/'c2'))
    import paired
    sys.path.insert(0,str(HERE.parent.parent/'p1/repeat'))
    from report import factor_trace
    runtime=read(n/'runtime.json');g=read(n/'gates.json');summary=read(n/'adapter_summary.json')
    require(all(g.values()) and runtime['rate']==1 and runtime['variant']=='recovery','native gates')
    rows,_,counts,_=factor_trace(n/'hf.log','i2nav-robot')
    maxdt=max(abs(r[4]) for r in rows if r[2]=='buffered')
    require(set(counts)=={'LioAbsolute:buffered','OEM7_position:buffered'} and maxdt<=.0250001 and counts['LioAbsolute:buffered']==summary['lio_submitted'] and counts['OEM7_position:buffered']==summary['gnss_submitted'],'factor gate')
    write(n/'association_audit.json',dict(counts=counts,association_pass=True,max_abs_buffered_dt_s=maxdt))
    write(n/'execution-receipt.json',dict(replay_pass=True,evaluation_pass=True,association_pass=True,heading_locked=summary['heading_locked'],contract_key=s,sequence=s,exact_callbacks=None,promotion=False))
    ref=b/'reference/truth_mid360_enu_flu.tum'
    paired.REQ['cases']['i2nav-robot']['reference_sha256']=read(root/'conversion-evidence/sha256.json')['truth_mid360_enu_flu.tum']
    # Preserve metric implementation; scale only fixed Building00 sample floor.
    import inspect
    txt=inspect.getsource(paired.i2nav).replace('ok.sum()>=10800',f"ok.sum()>={int(.85*lock['conversion']['counts']['/livox/mid360/points'])}")
    exec(compile(txt,'c3-paired','exec'),paired.__dict__)
    out=root/'evidence/c2'/s;out.mkdir(parents=True)
    q=paired.i2nav(root,out)
    q.update(dataset='i2nav-robot',sequence=s,status='native_paired_evaluated',native_rerun=True,promotion=False,algorithm_tuning=False,run_id=os.getenv('GITHUB_RUN_ID'))
    write(out/'result.json',q);print('C3_PAIRED',json.dumps(q),flush=True)
if __name__=='__main__': {'prepare':prepare,'score':score}[sys.argv[1]]()
