"""Evaluator-only diagnostic score after native replay. One initial seed output excluded."""
from pathlib import Path
import csv,json,sys
import numpy as np
from scipy.spatial.transform import Rotation
from prepare import read
from e06_tape import sha
def csvrows(p):
    with p.open() as f:return list(csv.DictReader(f))
def jsonrows(p):return [json.loads(x) for x in p.read_text().splitlines()]
def quant(a):return [float(x) for x in np.percentile(a,[50,95,99,100])] if len(a) else None
def main(ev,run,out):
    q=read(ev/'manifest.json');r=read(run/'receipt.json')
    assert r['manifest_sha256']==sha(ev/'manifest.json') and r['dataset']==q['dataset']
    assert sha(ev/'reference.csv')==q['reference_sha256'] and sha(ev/'clouds.csv')==q['clouds_sha256']
    clouds={int(x['stamp_ns']):int(x['bag_ns']) for x in csvrows(ev/'clouds.csv')}
    ref={int(x['stamp_ns']):np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for x in csvrows(ev/'reference.csv')}
    sd=csvrows(run/'cloud-sends.csv');sent={int(x['stamp_ns']):x for x in sd}
    assert len(sent)==len(sd) and all(t in clouds and int(x['bag_ns'])==clouds[t] for t,x in sent.items())
    ps=jsonrows(run/'poses.jsonl');status=jsonrows(run/'status.jsonl')
    real=[x for x in ps if not x['seed_ack_phase']]
    first={};duplicates=0;unexpected=0
    for p in real:
        t=p['stamp_ns']
        if p['frame']!='map' or t not in sent or sent[t]['seed_admitted']!='1':unexpected+=1;continue
        if t in first:duplicates+=1;continue
        first[t]=p
    valid=set(ref)&set(sent);eligible={t for t in valid if sent[t]['seed_admitted']=='1'}
    expected_after_seed={t for t in clouds if t>=r['seed_stamp_ns']}
    expected_eligible=expected_after_seed & set(ref)
    assert eligible<=expected_eligible
    complete=bool(r['complete'] and r.get('smoke_pass') and r['seed_ack'] and r['map_unchanged'] and len(sent)==len(clouds) and r['sent_imu']==q['counts']['/livox/imu'])
    err=[];ang=[];xy=[];z=[];wall=[];age=[];good=bad=timely=0
    for t,p in sorted(first.items()):
        dt=(p['recv_mono_ns']-int(sent[t]['sent_mono_ns']))/1e6
        ag=(p['recv_mono_ns']-r['schedule_mono_ns']-(t-r['first_bag_ns']))/1e6
        wall.append(dt);age.append(ag)
        if t not in eligible:continue
        x=np.array(p['pose']);y=ref[t];d=x[:3]-y[:3];a=float(np.degrees((Rotation.from_quat(y[3:]).inv()*Rotation.from_quat(x[3:])).magnitude()));e=float(np.linalg.norm(d))
        err.append(e);xy.append(float(np.linalg.norm(d[:2])));z.append(float(abs(d[2])));ang.append(a)
        correct=e<=.15 and a<=2;danger=e>.30 or a>5
        good+=int(correct);bad+=int(danger);timely+=int(correct and ag<=250)
    native_status={}
    for x in status:
        for s in x['status']:
            k=s['message'];native_status[k]=native_status.get(k,0)+1
    rss=r.get('rss_hwm_kib');result=dict(transport_gate=complete,expected_post_seed_clouds=len(expected_after_seed),expected_post_seed_reference=len(expected_eligible),missing_post_seed_outputs=len(expected_after_seed-set(first)),correct_rate_of_expected_reference=good/len(expected_eligible) if expected_eligible else None,danger_rate_of_expected_reference=bad/len(expected_eligible) if expected_eligible else None,timely_rate_of_expected_reference=timely/len(expected_eligible) if expected_eligible else None,sent_imu=r['sent_imu'],expected_imu=q['counts']['/livox/imu'],driver_schedule_lag_ms=quant([(int(x['sent_mono_ns'])-int(x['target_mono_ns']))/1e6 for x in sd]),dataset=q['dataset'],method=r['method'],complete=r['complete'],smoke_pass=r.get('smoke_pass',False),diagnostic_only=True,formal_accuracy=False,promotion=False,full_clip_clouds=len(clouds),sent=len(sent),post_seed_sent=sum(x['seed_admitted']=='1' for x in sd),full_clip_reference=len(ref),post_seed_reference=len(eligible),non_seed_unique_native_poses=len(first),duplicate_outputs=duplicates,unexpected_pose_outputs=unexpected,reference_scored=len(err),correct=good,danger=bad,correct_by_250ms=timely,xyz_rmse_m=float(np.sqrt(np.mean(np.square(err)))) if err else None,xy_rmse_m=float(np.sqrt(np.mean(np.square(xy)))) if err else None,z_rmse_m=float(np.sqrt(np.mean(np.square(z)))) if err else None,xyz_error_m=quant(err),angle_error_deg=quant(ang),send_to_output_ms=quant(wall),source_age_ms=quant(age),rss_hwm_kib=rss,cpu_s=float(r['cpu_ticks']/r['clock_ticks_per_sec']) if 'cpu_ticks' in r else None,alignment_status_counts=native_status,source_map_unchanged=r['map_unchanged'],seed_ack=r['seed_ack'],qualification='no external LIO; gyro-only scan deskew; accepted output only; no map alignment; reject/unprocessed counted as missing',native_receipt_sha256=sha(run/'receipt.json'))
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2)+'\n');print(result)
    assert complete,'incomplete or non-qualifying native replay; diagnostic score retained, gate fails'
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
