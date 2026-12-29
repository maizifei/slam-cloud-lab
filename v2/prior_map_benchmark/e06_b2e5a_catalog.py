"""Full source catalog helpers; only read exact locked raw bag database."""
import hashlib,sqlite3,struct
from pathlib import Path
WINDOW_NS=120_000_000_000
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def inventory(path,part,lock,topics):
    assert path.stat().st_size==lock['bytes'] and sha(path)==lock['db3_sha256']
    result=[]
    with sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        db.execute('PRAGMA trusted_schema=OFF')
        ids={nm:(int(i),typ,ser) for i,nm,typ,ser in db.execute('SELECT id,name,type,serialization_format FROM topics') if nm in topics}
        assert set(ids)==set(topics)
        for nm,(i,typ,ser) in ids.items():
            assert typ==topics[nm] and ser=='cdr'
            prev=None;n=0
            for rowid,arrival,b,length in db.execute('SELECT id,timestamp,substr(data,1,12),length(data) FROM messages WHERE topic_id=? ORDER BY timestamp,id',(i,)):
                assert len(b)==12 and b[:2]==b'\x00\x01' and length>=12
                sec,ns=struct.unpack_from('<iI',b,4);assert ns<10**9
                stamp=sec*10**9+ns;assert prev is None or stamp>prev
                prev=stamp;n+=1
                result.append((int(arrival),part,int(rowid),nm,stamp,int(length)))
            assert n==lock['topics'][nm]['count'],(part,nm,n)
    return result

def summarize_windows(scans,refs,start,end,seed,window_ns=WINDOW_NS):
    assert end>=start and start<=seed<=end
    result=[]
    for lo in range(start,end+1,window_ns):
        hi=min(end+1,lo+window_ns)
        q=[t for t in scans if lo<=t<hi];e=[t for t in refs if lo<=t<hi]
        result.append(dict(begin_ns=lo,end_exclusive_ns=hi,clouds=len(q),reference_epochs=len(e),postseed_reference_epochs=sum(t>seed for t in e)))
    assert sum(x['clouds'] for x in result)==len(scans) and sum(x['reference_epochs'] for x in result)==len(refs)
    return result

