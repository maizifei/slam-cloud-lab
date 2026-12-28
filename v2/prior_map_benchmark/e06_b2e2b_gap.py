"""Opt-in fixed header-time cloud outage; original sensor bytes, bag and seed untouched."""
import csv,hashlib,json,os,struct
from pathlib import Path
PROFILES={'CONTROL':0,'GAP2':2,'GAP5':5,'GAP10':10}
START_S=20
E2C_PROFILES={'CONTROL':0,**{f'T{start}_GAP{duration}':duration for start in (10,30) for duration in (2,5,10)}}
FAMILIES={'E06-B2-E2-B':PROFILES,'E06-B2-E2-C':E2C_PROFILES}
def bounds(seed,profile):
    assert profile in PROFILES or profile in E2C_PROFILES
    offset=START_S if profile in PROFILES else int(profile.split('_')[0][1:])
    duration=PROFILES[profile] if profile in PROFILES else E2C_PROFILES[profile]
    start=seed+offset*1_000_000_000
    return start,start+duration*1_000_000_000

def omitted(stamp,seed,profile):
    a,b=bounds(seed,profile)
    return a<=stamp<b

class Gap:
    def __init__(self,ds,seed,out):
        self.profile=os.getenv('E06_SCAN_GAP_PROFILE','')
        self.stage=os.getenv('E06_SCAN_GAP_STAGE','E06-B2-E2-B')
        self.seed=seed
        self.out=out
        self.clouds=[]
        self.imu=hashlib.sha256();self.imu_count=0;self.dropped=0
        if self.profile:
            assert ds=='D04' and self.stage in FAMILIES and self.profile in FAMILIES[self.stage] and os.getenv('E06_SEED_PROFILE')=='EXACT'
    @property
    def active(self):return bool(self.profile)
    def observe(self,is_cloud,stamp,bag,data):
        if not self.active:return False
        d=hashlib.sha256(data).digest()
        if not is_cloud:
            self.imu.update(struct.pack('<qq',stamp,bag)+d);self.imu_count+=1
            return False
        skip=omitted(stamp,self.seed,self.profile)
        self.clouds.append([stamp,bag,d.hex(),int(not skip)]);self.dropped+=int(skip)
        return skip
    def finish(self):
        assert self.active
        p=self.out/'gap-cloud-witness.csv'
        with p.open('w') as f:
            w=csv.writer(f);w.writerow(['stamp_ns','bag_ns','raw_cdr_sha256','forwarded']);w.writerows(self.clouds)
        a,b=bounds(self.seed,self.profile)
        result=dict(stage=self.stage,profile=self.profile,seed_stamp_ns=self.seed,gap_start_ns=a,gap_end_ns=b,
            cloud_source_count=len(self.clouds),cloud_forwarded_count=len(self.clouds)-self.dropped,cloud_dropped_count=self.dropped,
            imu_raw_count=self.imu_count,imu_raw_stream_sha256=self.imu.hexdigest(),cloud_witness_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),
            policy='omit only original LiDAR clouds in [gap_start_ns,gap_end_ns); preserve all admitted IMU and original header/bag times; no reseed',formal_accuracy=False,promotion=False)
        (self.out/'gap-intervention.json').write_text(json.dumps(result,indent=2)+'\n')
        return result
