"""Read standard split ZIP/ZIP64 by disk-relative offsets, without rewriting ZIP headers.
Only extract explicit dataset members, with non-overlap, size, path and CRC guards.
"""
import bisect, hashlib, json, pathlib, re, shutil, struct, zlib

RESERVE=12*1024**3
MAX_MEMBER=15*1024**3

class SplitZip:
    def __init__(self, parts):
        self.parts=[pathlib.Path(p) for p in parts]
        self.starts=[0]
        for p in self.parts: self.starts.append(self.starts[-1]+p.stat().st_size)
        self.total=self.starts[-1]
        self.files=[p.open('rb') for p in self.parts]
    def close(self):
        for f in self.files:f.close()
    def __enter__(self):return self
    def __exit__(self,*a):self.close()
    def read(self,off,n):
        if off<0 or n<0 or off+n>self.total:raise ValueError("archive out of range")
        chunks=[]
        while n:
            d=bisect.bisect_right(self.starts,off)-1
            k=min(n,self.starts[d+1]-off)
            f=self.files[d];f.seek(off-self.starts[d]);v=f.read(k)
            if len(v)!=k:raise ValueError("short archive read")
            chunks.append(v);off+=k;n-=k
        return b''.join(chunks)
    def absolute(self,disk,offset):
        if not 0<=disk<len(self.parts) or not 0<=offset<self.starts[disk+1]-self.starts[disk]:raise ValueError("disk offset out of range")
        return self.starts[disk]+offset
    def directory(self):
        n=min(self.total,65557)
        base=self.total-n;tail=self.read(base,n)
        i=tail.rfind(b'PK\x05\x06')
        if i<0 or i+22>len(tail):raise ValueError("EOCD missing")
        eocd=base+i
        _,disk,cd_disk,n_disk,n_total,cd_size,cd_offset,comment=struct.unpack_from('<4s4H2IH',tail,i)
        if eocd+22+comment!=self.total:raise ValueError("invalid EOCD comment")
        if eocd>=20 and self.read(eocd-20,4)==b'PK\x06\x07':
            _,zdisk,zoff,disks=struct.unpack('<4sIQI',self.read(eocd-20,20))
            if disks!=len(self.parts):raise ValueError("ZIP64 disk count mismatch")
            zp=self.absolute(zdisk,zoff)
            z=self.read(zp,56)
            sig,sz,_,_,disk,cd_disk,n_disk,n_total,cd_size,cd_offset=struct.unpack('<4sQ2H2I4Q',z)
            if sig!=b'PK\x06\x06' or sz<44:raise ValueError("bad ZIP64 EOCD")
        if disk!=len(self.parts)-1 or n_total>10000 or cd_size>64*1024**2:raise ValueError("unexpected directory")
        cd=self.absolute(cd_disk,cd_offset)
        if cd+cd_size>eocd:raise ValueError("directory overrun")
        entries=[];pos=cd
        for _ in range(n_total):
            h=self.read(pos,46)
            sig,_,_,flags,method,_,_,crc,comp,size,nm,nx,nc,d,_,_,off=struct.unpack('<4s6H3I5H2I',h)
            if sig!=b'PK\x01\x02':raise ValueError("bad central entry")
            nameb=self.read(pos+46,nm);extra=self.read(pos+46+nm,nx)
            name=nameb.decode('utf-8' if flags&2048 else 'cp437')
            pos+=46+nm+nx+nc
            if any(v==0xffffffff for v in (comp,size,off)) or d==0xffff:
                p=0;z64=None
                while p+4<=len(extra):
                    tag,sz=struct.unpack_from('<HH',extra,p);p+=4
                    if p+sz>len(extra):raise ValueError("bad extra")
                    if tag==1:z64=extra[p:p+sz];break
                    p+=sz
                if z64 is None:raise ValueError("missing ZIP64 extra")
                p=0
                vals=[size,comp,off,d]
                for j in range(4):
                    sentinel=0xffff if j==3 else 0xffffffff
                    if vals[j]==sentinel:
                        fmt='<I' if j==3 else '<Q';vals[j]=struct.unpack_from(fmt,z64,p)[0];p+=struct.calcsize(fmt)
                size,comp,off,d=vals
            if flags&1 or method not in (0,8):raise ValueError("unsupported encrypted/compression entry")
            start=self.absolute(d,off)
            loc=self.read(start,30)
            ls,_,lf,lm,_,_,_,_,_,ln,lx=struct.unpack('<4s5H3I2H',loc)
            if ls!=b'PK\x03\x04' or lm!=method or lf!=flags or self.read(start+30,ln)!=nameb:raise ValueError("local header mismatch")
            data=start+30+ln+lx
            end=data+comp
            if end>cd:raise ValueError("compressed payload crosses directory")
            entries.append(dict(name=name,bytes=size,compressed_bytes=comp,crc32=crc,method=method,header=start,data=data,end=end,disk=d,offset=off))
        if pos!=cd+cd_size:raise ValueError("central directory length mismatch")
        spans=sorted(entries,key=lambda x:x['header'])
        if len({x['name'] for x in entries})!=len(entries):raise ValueError("duplicate path")
        for a,b in zip(spans,spans[1:]):
            if a['end']>b['header']:raise ValueError("original split entries overlap")
        return entries
    def extract(self,x,dst,reserve=RESERVE):
        dst=pathlib.Path(dst);dst.parent.mkdir(parents=True,exist_ok=True)
        if x['bytes']>MAX_MEMBER or shutil.disk_usage(dst.parent).free<x['bytes']+reserve:raise ValueError("extraction budget exceeded")
        tmp=dst.with_name(dst.name+'.part')
        decoder=zlib.decompressobj(-15) if x['method']==8 else None
        n=0;crc=0;sha=hashlib.sha256();off=x['data']
        try:
            with tmp.open('wb') as f:
                def write(b):
                    nonlocal n,crc
                    n+=len(b)
                    if n>x['bytes']:raise ValueError("expanded size limit")
                    crc=zlib.crc32(b,crc);sha.update(b);f.write(b)
                while off<x['end']:
                    k=min(1024**2,x['end']-off);b=self.read(off,k);off+=k
                    if decoder:
                        while b:
                            write(decoder.decompress(b,1024**2));b=decoder.unconsumed_tail
                            if decoder.unused_data:raise ValueError("early end of deflate")
                    else:write(b)
                if decoder:
                    write(decoder.flush())
                    if not decoder.eof or decoder.unused_data:raise ValueError("invalid deflate ending")
            if n!=x['bytes'] or crc!=x['crc32']:raise ValueError("length/CRC mismatch")
            tmp.replace(dst)
            return dict(path=str(dst),bytes=n,crc32=crc,sha256=sha.hexdigest())
        finally:
            if tmp.exists():tmp.unlink()

def extract_open_sky(folder,evidence):
    folder=pathlib.Path(folder);evidence=pathlib.Path(evidence)
    # Official z00 is final ZIP volume, z01..z04 are preceding volumes.
    parts=[folder/f'open-sky.z{i:02d}' for i in range(1,5)]+[folder/'open-sky.z00']
    root=folder/'extracted';report=[]
    with SplitZip(parts) as z:
        entries=z.directory()
        (evidence/'split_archive_members.json').write_text(json.dumps(entries,indent=2))
        prefix='01_0705_outdoor_open-sky/'
        bags=[x for x in entries if x['name'].startswith(prefix) and x['name'].endswith('.bag')]
        if len(bags)!=1:raise ValueError("unexpected open-sky-01 bag inventory")
        # Extract metadata first, including both sequences' GNSS sidecars.
        chosen=[x for x in entries if not x['name'].endswith('/') and not x['name'].endswith('.bag') and x['bytes']<=100*1024**2]+bags
        for x in chosen:
            dst=root/x['name']
            if not dst.resolve().is_relative_to(root.resolve()):raise ValueError("unsafe member path")
            report.append(z.extract(x,dst))
            (evidence/'split_extraction.json').write_text(json.dumps(report,indent=2))
    return report
