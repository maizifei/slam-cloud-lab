#!/usr/bin/env python3
"""Historical source/behavior receipts ONLY: real Mag4D common replay is D2."""
import json,sys,hashlib
from pathlib import Path
root=Path(sys.argv[1]);q={}
for case,counts,locked,gnss in [('campus',(240805,12039,1204),True,1099),('circle',(152603,7631,1288),False,0)]:
    p=root/case;b=json.loads((p/'bundle.json').read_text());r=json.loads((p/'fusion-result.json').read_text()); assert b['reference_excluded'] and b['consumer_view_pass'] and not b['calibration_verified'] and all(r['gates'].values()) and not r['reference_used'] and r['zero_lever_arm_assumed']
    assert tuple(b['topic_inventory'][k]['count'] for k in ('/livox/imu','/livox/lidar','/ublox_gps_node/fix'))==counts
    assert r['hf']['heading_locked']==locked and r['hf']['gnss_submitted']==gnss
    q[case]={'historical_bundle':b,'historical_result':r,'reference_grade':'diagnostic_only','physical_gnss_lever_verified':False,'actual_gnss_cadence_unverified':True,'common_runtime_replayed':False}
Path(sys.argv[2]).write_text(json.dumps(q,indent=2)+'\n');print(json.dumps({k:{'locked':v['historical_result']['hf']['heading_locked'],'gnss_submitted':v['historical_result']['hf']['gnss_submitted']} for k,v in q.items()}))
