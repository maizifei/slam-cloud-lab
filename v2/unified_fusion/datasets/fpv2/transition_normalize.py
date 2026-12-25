"""C4-B: sequence-specific immutable locks; shared conversion and bundle API."""
import argparse,hashlib,json,os,shutil,sys,tempfile,zipfile,subprocess
from pathlib import Path
HERE=Path(__file__).resolve().parent
# The archive helper lives at v2/, not data/ or runner/. Resolve before chdir.
sys.path.insert(0,str(HERE.parent.parent))
import map_checkpoint
import reference_audit as a
import coordinate_discovery as c
import normalize_candidate as norm
import consumer_audit
from inspect_semantics import bag_connections,calib_summary
from inspect_source import members
from probe import run
from common import require,canonical,digest,write,read
import gdrive,bundle,native
ORIGINAL=HERE/'c4b-request.json'
REQ=HERE/'c4b-retry-request.json'
PROFILE='fpv2-ros1-lio-transition-candidate-v1'
def validate(r):
    original=read(ORIGINAL)
    expected=dict(original,experiment_id='V2-P1-06-C4-B-R',retry_of='V2-P1-06-C4-B',
                  failed_run=50768548729,failed_compact=17423941257,
                  failed_compact_sha256='03b16a1a4fe751b8d920e98c7f6698e9118192c4d91597a7ff44cc2ff83c8268')
    require(r==expected and original['experiment_id']=='V2-P1-06-C4-B','retry scope changed')
    require(r['experiment_id']=='V2-P1-06-C4-B-R' and r['sequence']=='ugv_transition01' and r['prior_run']==50761433016 and r['prior_artifact']==dict(id=17421615432,digest='sha256:2a4abd0046e69f92c5de1dd04b19630521e09b04fe661df415fc02fba3f02542') and not r['promotion'] and not r['executable_catalog'],'C4-B request lock')
    require(r['roles']==norm.ROLES and r['counts']=={'/os_cloud_node/points':3749,'/os_cloud_node/imu/data_raw':37490,'/stim300/imu/data_raw':75200,'/3dm_ins/imu/data_raw':184225} and r['duration_s']==60 and r['policies']==['max_start','max_end'],'C4-B scope lock')
def prior(z,r):
    def get(n):return json.loads(a.member(z,n))
    q=get('qualification.json');s=get('source-receipt.json');b=get('bag_audit.json');cal=get('calibration.json')
    require(q['experiment_id']=='V2-P1-06-C4-A' and q['audit_complete'] and q['payload_decode_pass'] and q['wire_schema_matches_parking'] and not q['promotion'],'C4-A payload qualification')
    require(s['provider']==r['source']['provider'] and len(s['files'])==9 and cal['sequence']==r['sequence'],'source provenance')
    locks=[]
    for name,count in r['counts'].items():
        row=b['topics'][name];require(row['count']==count and not row['header_backwards'] and not row['header_duplicate_adjacent'],'header/count mismatch')
        locks.append(dict(topic=name,type=row['type'],md5=row['md5'],count=count,definition_sha256=row['definition_sha256']))
    tf=b['topics']['/tf_static']['static_tf_edges']['ouster00 -> ouster00_imu']
    require(tf['count']==90240 and tf['max_translation_change']==tf['max_quaternion_sign_invariant_change']==0 and tf['quaternion']==[0,0,0,1],'sequence-specific static transform changed')
    p=cal['release_metadata']['calibration_files/20230426_calib/calib/ouster00.yaml']
    require(tf['translation']==p['translation_sensor_ouster00_imu']['data'] and p['quaternion_sensor_ouster00_imu']['data']==[1,0,0,0],'static TF and candidate YAML disagree')
    return s['files'],locks,tf
def spec_for(r,files,topics,tf):
    deps=[HERE/'transition_normalize.py',HERE/'normalize_candidate.py',HERE/'inspect_semantics.py',HERE/'inspect_source.py',HERE/'probe.py',HERE.parent/'plugins/gdrive.py',HERE.parent/'bundle.py',HERE.parent/'common.py',HERE/'coordinate_discovery.py',HERE/'reference_audit.py',ORIGINAL,REQ]
    spec=dict(dataset='fpv2',sequence=r['sequence'],provider=r['source']['provider'],normalizer=PROFILE,snapshot=PROFILE,topics=r['roles'],sequence_lock={'counts':r['counts']},reference_scope='position_only_candidate_unregistered_clock_frame_independence',dependencies={**{str(p.relative_to(HERE.parent)):digest(p) for p in deps},'../map_checkpoint.py':digest(Path(map_checkpoint.__file__))},source_locks=files,raw_bag=r['raw_bag'],wire_locks=topics,static_tf_candidate=tf,prior_artifact=r['prior_artifact'])
    spec['contract_key']=canonical(spec);return spec
def execute(r,out,work,secret):
    out=out.resolve();out.mkdir(parents=True,exist_ok=True);work=work.resolve();work.mkdir();res=dict(experiment_id=r['experiment_id'],normalization_pass=False,promotion=False,executable_catalog=False,algorithm_run=False)
    stage='prior_artifact'
    try:
        os.chdir(work)
        with tempfile.TemporaryDirectory(prefix='transition-private-',dir=work) as td:
            tmp=Path(td)
            with zipfile.ZipFile(c.fetch_zip(r['prior_artifact'],tmp)) as z:files,locks,tf=prior(z,r)
            stage='resolve_candidate'
            s=spec_for(r,files,locks,tf);write(out/'resolved-plan.json',dict(request=r,candidate_spec=s))
            pre=read(out/'prior-preflight.json')
            require(pre['archive_preflight_pass'] and pre['experiment_id']==r['experiment_id'] and pre['contract_key']==s['contract_key'],'preflight contract mismatch')
            def report(rows):
                receipt=dict(provider=r['source']['provider'],prior_artifact=r['prior_artifact'],files=rows)
                write(Path('source-receipt.json'),receipt);write(out/'source-receipt.json',receipt)
            stage='source_acquisition'
            paths=gdrive.acquire(r['source'],files,tmp/'download',secret,report);del secret
            stage='archive_verification'
            raw=r['raw_bag'];arc=paths['sensor_data/'+r['sequence']+'.7z'];ref=paths['groundtruth/traj/'+r['sequence']+'.txt']
            require(members(run(['7z','l','-slt','-ba',str(arc)],300).decode())==[dict(path=raw['path'],bytes=raw['bytes'],directory=False)],'archive member lock')
            free=shutil.disk_usage(tmp).free
            write(out/'disk-budget.json',dict(free_bytes=free,raw_bytes=raw['bytes'],normalized_budget_bytes=r['max_normalized_bytes'],archive_bytes=arc.stat().st_size,reserve=r['min_reserve_bytes']))
            require(free+arc.stat().st_size>raw['bytes']+r['max_normalized_bytes']+r['min_reserve_bytes'] and free>raw['bytes']+r['min_reserve_bytes'],'disk reserve insufficient for full normalization')
            stage='extract_raw'
            dst=tmp/'extracted';dst.mkdir();run(['7z','x','-y','-spd','-o'+str(dst),str(arc),raw['path']],3600)
            bag=dst/raw['path'];require(bag.is_file() and not bag.is_symlink() and bag.stat().st_size==raw['bytes'] and digest(bag)==raw['sha256'],'bag digest mismatch')
            arc.unlink();require(shutil.disk_usage(tmp).free>r['max_normalized_bytes']+r['min_reserve_bytes'],'normalized output reserve')
            stage='wire_schema'
            by={x['topic']:x for x in locks};seen=set()
            for _,(name,typ,md5,definition) in bag_connections(bag).items():
                if name in by:
                    l=by[name];require((typ,md5,hashlib.sha256(definition.encode()).hexdigest())==(l['type'],l['md5'],l['definition_sha256']),'wire definition mismatch');seen.add(name)
            require(seen==set(by),'missing wire schema')
            def normalizer(spec,root):
                receipt=norm.convert(bag,root/'sensors',dict(topics=locks))
                require(sum(p.stat().st_size for p in (root/'sensors').rglob('*') if p.is_file())<=r['max_normalized_bytes'],'normalized size budget exceeded')
                write(out/'conversion.json',receipt)
                (root/'reference').mkdir();shutil.copyfile(ref,root/'reference'/'position_candidate.tum')
                metadata={Path(x['path']).name:calib_summary(paths[x['path']]) for x in files if '/20230426_calib/' in x['path'] and x['path'].endswith('.yaml')}
                cal=dict(status='candidate; actual sequence static TF matches candidate YAML, calibration release assignment still unproved',official_sensor_calibration=metadata,ouster_static_tf=dict(parent='ouster00',child='ouster00_imu',translation_m=tf['translation'],quaternion_xyzw=tf['quaternion'],source='C4-A sequence-specific static TF'),assignment_qualified=False)
                consumer_audit.calibration(cal)
                return receipt,cal,dict(lidar='sensor_msgs/msg/PointCloud2',point_time='original uint32 t; header origin unqualified',gnss_available=False),r['counts']
            bundle.NORMALIZERS[PROFILE]=normalizer
            stage='normalize_and_semantic_readback'
            m=bundle.normalize(s,Path('bundle'));write(out/'bundle-manifest.json',m)
            shutil.copyfile('bundle/calibration.json',out/'calibration.json')
        stage='publish_restore'
        native.publish(s,Path('bundle'),Path('store'));public=native.restore(s,Path('store'),Path('view'))
        require(native.check_input(Path('view'))==public,'consumer view integrity')
        stage='reference_isolation'
        for cmd in [['test','!','-x',str(work/'store')],['test','!','-w',str(work/'view'/'sensors')],*[c for name in public['files'] for c in (['test','-r',str(work/'view'/name)],['test','!','-w',str(work/'view'/name)])]]:
            subprocess.run(['runuser','-u','fpv2-check','--',*cmd],check=True)
        write(out/'input-manifest.json',public);write(out/'cache-receipt.json',dict(contract_key=s['contract_key'],cold_publish=True,warm_restore=True,reference_excluded=True,verified_payload=True,scope='runner local hardlink view'))
        res.update(normalization_pass=True,reference_isolation_pass=True,contract_key=s['contract_key'],counts=r['counts'])
    except Exception as e:
        res.update(failure_stage=stage,failure_type=type(e).__name__)
        if isinstance(e,ModuleNotFoundError) and e.name and all(p.isidentifier() for p in e.name.split('.')):res['missing_module']=e.name
        raise RuntimeError('C4-B-R normalization failed at '+stage+': '+type(e).__name__) from None
    finally:write(out/'qualification.json',res)
def preflight(r,out):
    # Only the small, SHA-locked C4-A artifact. No provider credentials or data.
    out.mkdir(parents=True,exist_ok=True)
    report=dict(experiment_id=r['experiment_id'],prior_artifact=r['prior_artifact'],
                archive_preflight_pass=False,promotion=False)
    try:
        with tempfile.TemporaryDirectory(prefix='prior-preflight-') as td:
            with zipfile.ZipFile(c.fetch_zip(r['prior_artifact'],Path(td))) as z:
                files,locks,tf=prior(z,r)
                spec=spec_for(r,files,locks,tf)
        report.update(archive_preflight_pass=True,contract_key=spec['contract_key'],
                      source_locks=len(files),wire_locks=len(locks))
    except Exception as e:
        report.update(failure_stage='prior_artifact_preflight',failure_type=type(e).__name__)
        raise RuntimeError('C4-B-R prior artifact preflight failed: '+type(e).__name__) from None
    finally:write(out/'prior-preflight.json',report)
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--out',required=True,type=Path);ap.add_argument('--work',type=Path,default=Path('transition-work'));ap.add_argument('--preflight',action='store_true');x=ap.parse_args()
    r=read(REQ);validate(r)
    if x.preflight:preflight(r,x.out)
    else:execute(r,x.out,x.work,os.environ.pop('GDRIVE_RCLONE_CONFIG',''))
if __name__=='__main__':main()
