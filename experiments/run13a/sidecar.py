"""Read real sidecars, identify GNSS quality channels without treating truth as input."""
import pathlib, json, struct, collections, math, statistics
ROOT=pathlib.Path("evidence/run13a")
def ubx(p):
    b=p.read_bytes();i=0;ok=collections.Counter();bad=0;rows=[]
    while True:
        i=b.find(b'\xb5\x62',i)
        if i<0 or i+8>len(b):break
        cls,msg,n=struct.unpack_from('<BBH',b,i+2);end=i+6+n
        if end+2>len(b):break
        a=c=0
        for v in b[i+2:end]:a=(a+v)&255;c=(c+a)&255
        if b[end:end+2]!=bytes([a,c]):bad+=1;i+=1;continue
        ok[f'{cls:02x}/{msg:02x}']+=1
        d=b[i+6:end]
        if (cls,msg)==(1,7) and n>=92:
            tow=struct.unpack_from('<I',d)[0];year=struct.unpack_from('<H',d,4)[0]
            lon,lat,h,msl,ha,va=struct.unpack_from('<iiiiII',d,24)
            rows.append(dict(iTOW_ms=tow,utc=[year,*d[6:11]],utc_valid=int(d[11]),fix_type=int(d[20]),gnss_fix_ok=bool(d[21]&1),diff_soln=bool(d[21]&2),carrier_solution=(d[21]>>6)&3,num_sv=int(d[23]),lon_deg=lon*1e-7,lat_deg=lat*1e-7,height_m=h/1000,hMSL_m=msl/1000,hAcc_m=ha/1000,vAcc_m=va/1000))
        i=end+2
    return dict(path=str(p),verified_messages=dict(ok),bad_checksum_candidates=bad,nav_pvt_count=len(rows),carrier_solution_counts=dict(collections.Counter(r['carrier_solution'] for r in rows)),nav_pvt=rows)
def run(data):
    result={"ubx":[],"truth":[],"configs":[],"gnss_text":[]}
    for p in sorted(pathlib.Path(data).rglob("*")):
        if not p.is_file():continue
        if p.suffix.lower()==".ubx":
            x=ubx(p);result["ubx"].append(x)
        elif p.name.lower()=="groundtruth.txt":
            lines=p.read_text(errors="replace").splitlines()
            result["truth"].append(dict(path=str(p),line_count=len(lines),first_lines=lines[:12],last_lines=lines[-3:]))
        elif p.name.lower()=="config.yaml":
            result["configs"].append(dict(path=str(p),contents=p.read_text(errors="replace")))
        elif p.suffix.lower() in (".txt",".pos",".25o",".nav",".rnx") and "GNSS" in p.parts:
            with p.open(errors="replace") as f:
                samples=[]
                for _ in range(12):
                    line=f.readline()
                    if not line:break
                    samples.append(line.rstrip())
            result["gnss_text"].append(dict(path=str(p),first_lines=samples))
    (ROOT/"sidecar_audit.json").write_text(json.dumps(result,indent=2))
    return result
