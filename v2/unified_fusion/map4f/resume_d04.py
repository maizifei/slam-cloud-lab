"""Retry exact D04 source only; preserve bytes on transient failures.
No partner checkout modifications, no change to catalog ingest/DB/hash checks."""
import hashlib,subprocess,sys,time
from pathlib import Path
PARTNER_SHA='45544ff46777d89a5df53c719680669c9985e8cf'
def acquire_one(tmp,name,lock):
    assert name in ('outdoor_hard_01a.zip','outdoor_hard_01b.zip')
    path=Path(tmp)/name;size=lock['size'];assert 0<size<2400000000
    url='https://zenodo.org/records/10122133/files/'+name+'?download=1'
    # A retry must not restart from byte zero on ordinary timeout. curl refuses
    # a resume if the server does not honor Range; never concatenate blindly.
    fallback=False;deadline=time.monotonic()+4200
    for attempt in range(8):
        n=path.stat().st_size if path.exists() else 0
        if n==size:
            with path.open('rb') as f:got=hashlib.file_digest(f,'sha256').hexdigest()
            assert got==lock['sha256'],(name,got,lock['sha256'])
            print(name,'verified',n,got,flush=True);return path
        assert n<size,(name,n,size)
        remaining=int(deadline-time.monotonic())
        if remaining<60:break
        args=['curl','-fSL','--connect-timeout','30','--max-time',str(min(remaining,3600 if fallback else 1500)),
              '--max-filesize',str(size),'--speed-time','90','--speed-limit','1024','--silent','--show-error','--write-out','http=%{http_code} bytes=%{size_download} time=%{time_total}\n']
        if n:args+=['--continue-at','-']
        args += [url,'-o',str(path)]
        print(name,'attempt',attempt+1,'resume_offset',n,flush=True)
        code=subprocess.run(args,check=False).returncode
        after=path.stat().st_size if path.exists() else 0
        print(name,'curl_exit',code,'bytes_on_disk',after,'expected',size,flush=True)
        assert after<=size
        if after==size:continue
        if n and code in (33,36):
            # Server explicitly refused byte ranges; one long full request,
            # not repeated short restarts. Hash and length are still mandatory.
            if fallback:raise RuntimeError('range refused after full fallback')
            fallback=True;path.unlink(missing_ok=True)
        elif code==0:raise RuntimeError(('unexpected short successful transfer',name,after,size))
        time.sleep(min(2**attempt,20))
    raise RuntimeError(('locked source unavailable',name,path.stat().st_size if path.exists() else 0,size))
def main(partner,catalog,rt,ev):
    root=Path(partner).resolve()
    assert subprocess.check_output(['git','-C',str(root),'rev-parse','HEAD'],text=True).strip()==PARTNER_SHA
    sys.path.insert(0,str(root/'v2/prior_map_benchmark'))
    import hard01,e06_b2e5d1_lio_runtime as original
    hard01.acquire_one=acquire_one
    original.main('D04',Path(catalog),Path(rt),Path(ev))
if __name__=='__main__':main(*sys.argv[1:])
