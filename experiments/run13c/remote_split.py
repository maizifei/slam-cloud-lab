"""Remote split-ZIP reader for the 69.5 GB Campus release.
Central directory only; validate each selected local header and CRC before extraction.
Range reads for small metadata, bounded whole-volume cache for sequential bag extraction.
"""
import bisect, collections, json, pathlib, struct, shutil, os, sys, re
sys.path.insert(0,'experiments/run13a')
from split_reader import SplitZip,RESERVE
import download as d
SLUGS=['msn-de-campus','msn-de-campus-2','msn-de-campus-3']
BLOCK=2*1024**2
CACHE_LIMIT=2

def manifest():
    rows={}
    for slug,lo,hi in zip(SLUGS,[0,17,27],[16,26,33]):
        entries=d.list_files(slug)
        expected={f'campus.z{i:02d}' for i in range(lo,hi+1)}
        assert {x['name'] for x in entries}==expected,(slug,"unexpected inventory")
        for x in entries:
            n=d.size(x)
            assert n==(315842275 if x['name']=='campus.z00' else 2097152000),(slug,x['name'],n)
            rows[x['name']]={'slug':slug,'name':x['name'],'totalBytes':n,'creationDate':x.get('creationDate')}
    # .z00 is the last ZIP volume, as in the Open-sky split archive.
    return [rows[f'campus.z{i:02d}'] for i in range(1,34)]+[rows['campus.z00']]

class RemoteSplit(SplitZip):
    def __init__(self,rows,evidence,mode='range'):
        self.rows=rows;self.E=pathlib.Path(evidence);self.E.mkdir(parents=True,exist_ok=True)
        self.mode=mode;self.starts=[0];self.total=0
        self.parts=[pathlib.Path(r['name']) for r in rows]
        for r in rows:self.starts.append(self.starts[-1]+r['totalBytes'])
        self.total=self.starts[-1]
        self.full=collections.OrderedDict();self.blocks=collections.OrderedDict()
        self.no_range=set();self.transferred=0;self.full_downloads=[]
        self.stats={'range_requests':0,'range_hits':0,'range_bytes':0,'fallback_volumes':0}
        self._report()
    def _report(self):
        (self.E/'transfer.json').write_text(json.dumps(dict(**self.stats,full_downloads=self.full_downloads,network_bytes=self.transferred),indent=2))
    def close(self):
        for path,f in self.full.values():
            f.close();path.unlink(missing_ok=True)
        self.full.clear();self.blocks.clear();self._report()
    def _full(self,i):
        if i not in self.full:
            while len(self.full)>=CACHE_LIMIT:
                _,(p,f)=self.full.popitem(last=False);f.close();p.unlink(missing_ok=True)
            r=self.rows[i];m=d.download(r['slug'],r);p=pathlib.Path(m['path'])
            self.full_downloads.append(dict(volume=r['name'],slug=r['slug'],**m))
            self.transferred+=m['bytes'];self.stats['fallback_volumes']+=1
            self.full[i]=(p,p.open('rb'));self._report()
        self.full.move_to_end(i);return self.full[i][1]
    def _range_block(self,i,b):
        r=self.rows[i];start=b*BLOCK;end=min(start+BLOCK,r['totalBytes'])-1
        key=(i,b)
        if key in self.blocks:
            self.blocks.move_to_end(key);return self.blocks[key]
        if i in self.no_range or self.mode=='full':return None
        # Accept only verified 206 with the exact original member length.
        from urllib.parse import quote
        url=f"{d.BASE}/download/{d.OWNER}/{r['slug']}/{quote(r['name'],safe='')}"
        self.stats['range_requests']+=1
        try:
            with d.session.get(url,headers={'Range':f'bytes={start}-{end}','Accept-Encoding':'identity'},stream=True,timeout=(30,120)) as response:
                expected=f"bytes {start}-{end}/{r['totalBytes']}"
                if response.status_code!=206 or response.headers.get('Content-Range')!=expected:
                    self.no_range.add(i);return None
                data=response.raw.read(end-start+2)
                if len(data)!=end-start+1:raise IOError('short or overlong range')
        except (d.requests.RequestException,OSError):
            self.no_range.add(i);return None
        self.stats['range_hits']+=1;self.stats['range_bytes']+=len(data);self.transferred+=len(data)
        self.blocks[key]=data
        while len(self.blocks)>8:self.blocks.popitem(last=False)
        return data
    def read(self,off,n):
        if off<0 or n<0 or off+n>self.total:raise ValueError("archive out of range")
        chunks=[]
        while n:
            i=bisect.bisect_right(self.starts,off)-1;offset=off-self.starts[i]
            k=min(n,self.starts[i+1]-off)
            if i in self.full or i in self.no_range or self.mode=='full':
                f=self._full(i);f.seek(offset);v=f.read(k)
            else:
                b=offset//BLOCK;k=min(k,BLOCK-offset%BLOCK)
                data=self._range_block(i,b)
                if data is None:
                    f=self._full(i);f.seek(offset);v=f.read(k)
                else:v=data[offset%BLOCK:offset%BLOCK+k]
            if len(v)!=k:raise ValueError("short remote archive read")
            chunks.append(v);off+=k;n-=k
        return b''.join(chunks)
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
            if start>=cd or start+30+comp>cd:raise ValueError("invalid central member bounds")
            entries.append(dict(name=name,bytes=size,compressed_bytes=comp,crc32=crc,method=method,flags=flags,header=start,disk=d,offset=off))
        if pos!=cd+cd_size:raise ValueError("central directory length mismatch")
        spans=sorted(entries,key=lambda x:x['header'])
        if len({x['name'] for x in entries})!=len(entries):raise ValueError("duplicate path")
        for a,b in zip(spans,spans[1:]):
            if a['header']+30+a['compressed_bytes']>b['header']:raise ValueError("central entry overlaps next header")
        for i,x in enumerate(spans):
            x['limit']=spans[i+1]['header'] if i+1<len(spans) else cd
        return entries
    def validate_local(self,x):
        x=dict(x);start=x['header']
        loc=self.read(start,30)
        sig,_,flags,method,_,_,_,_,_,ln,lx=struct.unpack('<4s5H3I2H',loc)
        name=self.read(start+30,ln).decode('utf-8' if flags&2048 else 'cp437')
        if sig!=b'PK\x03\x04' or flags!=x['flags'] or method!=x['method'] or name!=x['name']:
            raise ValueError("local header mismatch")
        data=start+30+ln+lx;end=data+x['compressed_bytes']
        if end>x['limit']:raise ValueError("local payload overlaps next member")
        x.update(data=data,end=end)
        return x

    def extract(self,x,dst,reserve=RESERVE):
        return super().extract(self.validate_local(x),dst,reserve)
