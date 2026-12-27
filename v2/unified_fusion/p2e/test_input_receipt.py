#!/usr/bin/env python3
"""Local non-ROS fixtures cover both historical manifest shapes and mutation rejection."""
import tempfile,sqlite3,shutil,json
from pathlib import Path
from input_receipt import before,verify,sha
def w(p,x):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(x)+'\n')
def run(route):
    with tempfile.TemporaryDirectory() as td:
        r=Path(td);s='parking00' if route=='c3' else 'building00';v=r/'runner-input';(v/'sensors').mkdir(parents=True)
        dbp=v/'sensors/bag.db3'
        with sqlite3.connect(dbp) as db:
            db.executescript("CREATE TABLE topics(id INTEGER,name TEXT,type TEXT,serialization_format TEXT);CREATE TABLE messages(id INTEGER,topic_id INTEGER,timestamp INTEGER,data BLOB);INSERT INTO topics VALUES(1,'/imu','sensor_msgs/msg/Imu','cdr');INSERT INTO messages VALUES(1,1,100,x'00010203');INSERT INTO messages VALUES(2,1,101,x'00010204');")
        (v/'sensors/metadata.yaml').write_text('fixture')
        cal={k:[[1]] for k in ('T_I_L','T_A_L','T_A_I','gnss_lever_I_m')};w(v/'calibration.json',cal)
        m=dict(dataset='i2nav-robot',sequence=s,topic_inventory={'/imu':dict(count=2)})
        b=r/'runner-store'/(s if route=='c3' else 'locked');(b/'reference').mkdir(parents=True)
        for f in ('truth_mid360_enu_flu.tum','truth_adis_ned_unix.tum'):(b/'reference'/f).write_text(f)
        refs={f:sha(b/'reference'/f) for f in ('truth_mid360_enu_flu.tum','truth_adis_ned_unix.tum')}
        if route=='c3':
            ce=r/'conversion-evidence';w(ce/'contract.json',cal);w(ce/'conversion.json',{'counts':{'/imu':2}})
            hs={'bag/bag.db3':sha(dbp),'bag/metadata.yaml':sha(v/'sensors/metadata.yaml'),'contract.json':sha(ce/'contract.json'),'conversion.json':sha(ce/'conversion.json'),**refs}
            w(ce/'sha256.json',hs);shutil.copyfile(v/'calibration.json',b/'calibration.json');w(b/'bundle-manifest.json',{'input':m,'files':hs})
        else:
            files={f:sha(v/f) for f in ('sensors/bag.db3','sensors/metadata.yaml','calibration.json')};m.update(contract_key='locked',files=files)
            w(b/'bundle-manifest.json',{'files':{**files,**{'reference/'+k:h for k,h in refs.items()}}})
        w(v/'input-manifest.json',m)
        q=before(r,s,route);assert q['canonical']['topics']['/imu']['count']==2 and verify(r,s,route,q)
        (v/'sensors/metadata.yaml').write_text('mutated')
        try:verify(r,s,route,q)
        except AssertionError:pass
        else:raise AssertionError('mutation accepted')
        print(route,'exact envelope/canonical CDR and mutation rejection PASS')
if __name__=='__main__':
    for route in ['c3','historical_cas']:run(route)
