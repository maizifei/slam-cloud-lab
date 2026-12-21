"""Versioned SQLite bag logical identity, independent of file/container SHA256."""
import argparse,collections,hashlib,json,pathlib,sqlite3,struct
P=pathlib.Path
VERSION='ros2-sqlite-logical-v1'
def need(ok,msg):
    if not ok:raise ValueError(msg)
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def blob(h,b):
    h.update(struct.pack('<Q',len(b)));h.update(b)
def canon(x):
    return json.dumps(x,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
def audit(root):
    root=P(root);dbs=sorted(root.glob('*.db3'));need(len(dbs)==1 and (root/'metadata.yaml').is_file(),'single DB3 fixture required')
    p=dbs[0];need(not any(root.glob('*.db3-wal')) and not any(root.glob('*.db3-journal')),'unfinalized bag')
    mhash=sha(root/'metadata.yaml');total=hashlib.sha256();blob(total,VERSION.encode());by={}
    with sqlite3.connect(p.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as con:
        con.row_factory=sqlite3.Row
        cols=[x[1] for x in con.execute('pragma table_info(topics)')]
        need({'id','name','type','serialization_format'}<=set(cols),'topic schema incomplete')
        topics={}
        for row in con.execute('select * from topics'):
            a=dict(row);tid=a.pop('id');need(tid not in topics and a['name'] not in by,'duplicate topic')
            need(a['serialization_format']=='cdr','not CDR')
            topics[tid]=a;bh=hashlib.sha256();blob(bh,canon(a));by[a['name']]=dict(schema=a,hasher=bh,count=0,first=None,last=None)
        need(bool(topics),'empty topics')
        blob(total,canon(sorted(topics.values(),key=lambda a:a['name'])))
        prev=None;count=0
        for row in con.execute('select id,topic_id,timestamp,data from messages order by id'):
            i,tid,t,data=row;need(prev is None or i>prev,'message IDs not strictly monotonic');prev=i
            need(tid in topics and isinstance(t,int) and isinstance(data,bytes),'bad message')
            name=topics[tid]['name'];a=by[name];stamp=struct.pack('<q',t)
            blob(total,name.encode());total.update(stamp);blob(total,data)
            a['hasher'].update(stamp);blob(a['hasher'],data)
            a['count']+=1;count+=1;a['first']=t if a['first'] is None else min(a['first'],t);a['last']=t if a['last'] is None else max(a['last'],t)
        need(count>0 and all(x['count'] for x in by.values()),'empty topic')
    per={k:dict(schema=x['schema'],count=x['count'],first_record_ns=x['first'],last_record_ns=x['last'],ordered_sha256=x['hasher'].hexdigest()) for k,x in by.items()}
    return dict(version=VERSION,file=p.name,file_sha256=sha(p),metadata_sha256=mhash,logical=dict(ordered_global_sha256=total.hexdigest(),message_count=count,topics=per))
def compare(a,b):
    ok=a['version']==b['version']==VERSION and a['metadata_sha256']==b['metadata_sha256'] and a['logical']==b['logical']
    return dict(version=VERSION,logical_equal=ok,byte_equal=a['file_sha256']==b['file_sha256'],first=a,second=b)
def write(p,v):p=P(p);p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(v,sort_keys=True,indent=2)+'\n')
def main():
    p=argparse.ArgumentParser();s=p.add_subparsers(dest='action',required=True)
    a=s.add_parser('snapshot');a.add_argument('--bag',required=True);a.add_argument('--out',required=True)
    a=s.add_parser('compare');a.add_argument('--first',required=True);a.add_argument('--second',required=True);a.add_argument('--out',required=True)
    r=p.parse_args()
    if r.action=='snapshot':write(r.out,audit(r.bag))
    else:
        x=compare(json.loads(P(r.first).read_text()),json.loads(P(r.second).read_text()));write(r.out,x);need(x['logical_equal'],'independent normalized messages differ')
if __name__=='__main__':main()
