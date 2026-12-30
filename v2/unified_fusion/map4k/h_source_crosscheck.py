"""Offline H input/receipt cross-check, no changes to original failed run."""
import json,sqlite3,subprocess,sys
from pathlib import Path
import numpy as np
from h_audit import read,write
def main(native,arm,out):
    subprocess.run(['sha256sum','-c','H_INPUT_SHA256SUMS'],cwd=native,check=True)
    q=read(arm/'input.json');ro=read(arm/'lio-roster.json');low=[json.loads(l) for l in (native/'lio-odom.jsonl').open()]
    with sqlite3.connect((native/'normalized-imu.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        im=[t for t, in db.execute('SELECT stamp_ns FROM packets ORDER BY seq')]
    assert im==q['/livox/imu']['header_ns'] and len(low)==len(ro)==q['/lio/odom']['count']
    for a,b in zip(low,ro):
        assert a['stamp_ns']==b['stamp_ns'] and a['dispatch_bag_ns']==b['delivery_bag_ns'] and a['recv_mono_ns']==b['source_receive_mono_ns'] and a['pose']==b['raw_pose']
        p=np.array(a['pose']);p[3:]/=np.linalg.norm(p[3:]);assert np.max(abs(p-b['normalized_pose']))<1e-12
    write(out/'native-crosscheck.json',dict(normalized_imu_epoch_count=len(im),native_lio_count=len(low),exact_source_epochs_raw_poses_delivery=True,original_full_runtime_CDR_reconstruction_reserved_for_R1=True,formal_accuracy=False,promotion=False))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
