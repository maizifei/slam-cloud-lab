"""E3-B3: admit only previously qualified native maps; retain original runtime contract."""
import os
from pathlib import Path
from e06_b2e3b_map import PROFILES,sha,read,write
from e06_b2e3b_native import MAP_LOCK
from e06_b2d_geometry import snapshot

STAGE='E06-B2-E3-B3'
ROOT=Path(__file__).parent/'evidence/e06/B2-E3-B2'
LOCK_SHA='a329c1507494b3d8713ac334cae89108fb71304db612b1ed773595caf3ba6802'

def map_locks():
    p=ROOT/'native-maps-lock.json';assert sha(p)==LOCK_SHA
    d=read(p);assert d['dataset']=='D04' and d['stage']=='E06-B2-E3-B2' and d['map_profiles_sha256']==MAP_LOCK and not d['promotion'] and not d['formal_accuracy']
    return d['maps']

def admit_native(ds,method,rt,native,out):
    profile=os.environ.get('E06_MAP_PROFILE','')
    if not profile:return None,None
    assert ds=='D04' and method in ('S4','S5') and profile in PROFILES
    assert os.environ.get('E06_SEED_PROFILE')=='EXACT' and os.environ.get('E06_SCAN_MASK_PROFILE')=='CONTROL' and not os.environ.get('E06_SCAN_GAP_PROFILE')
    lock=map_locks()[method][profile];v=lock['map_variant']
    assert lock['geometry_pass'] and v['profile']==profile and v['dataset']==ds and v['map_profiles_sha256']==MAP_LOCK and not v['reference_access'] and not v['promotion'] and not v['formal_accuracy']
    assert sha(rt/'map.pcd')==v['source_map_sha256'] and sha(rt/'manifest.json')==v['source_manifest_sha256'] and sha(rt/'seed.json')==v['source_seed_sha256']
    assert snapshot(native)==lock['native_files'],'native map bytes differ from approved conversion'
    if method=='S4':(native/'map.mm').chmod(0o444)
    write(out/'map-variant.json',v)
    return lock,v

def attest(receipt,method,variant):
    if variant is not None:receipt.update(stage=STAGE+'-'+method,map_variant=variant,native_map_lock_sha256=LOCK_SHA)
