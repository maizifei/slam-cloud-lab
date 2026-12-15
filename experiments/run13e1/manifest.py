#!/usr/bin/env python3
"""Resolve all source DB3 files to one immutable HF dataset revision before any runner downloads."""
import json, os, re, urllib.request, time
BASE='https://huggingface.co/api/datasets/Willyzw/rtk-slam-dataset'
SEQ=('construction_seq2','construction_seq1','stadtgarten_seq1','stadtgarten_seq2')
PIN={'stadtgarten_seq2':'d303eeaa773ae1606ddbefb38c509009d9ef9c81a7d4bc6b68869db4287d27e2','construction_seq2':'9e808703a57d7be6afa6a37abb8f5d65c6566f71f4864cd4c24cb01f6ab82af5','stadtgarten_seq1':'6f674fff7182e54d2aa12cac36b0be36d022f67e8624b3df4d1acf8018fa6e5b'}
def get(url):
    for i in range(3):
        try:
            with urllib.request.urlopen(url,timeout=60) as r:return json.load(r)
        except Exception:
            if i==2:raise
            time.sleep(3*(i+1))
def resolve(fetch):
    rev='8abf10110b6e41ae2c9d0a03906d1027b48b8cf8'
    assert re.fullmatch(r'[a-f0-9]{40}',rev),rev
    rows=[]
    for seq in SEQ:
        path=f'ros2/{seq}/{seq}.db3'
        files=fetch(BASE+f'/tree/{rev}/ros2/{seq}')
        row=next(x for x in files if x['path']==path and x['type']=='file')
        digest=row['lfs']['oid'];size=int(row['lfs']['size'])
        assert size>0 and re.fullmatch(r'[a-f0-9]{64}',digest),row
        if seq in PIN: assert digest==PIN[seq],f'Previously verified data changed: {seq}'
        rows.append({'sequence':seq,'size':size,'sha256':digest})
    return rev,rows
if __name__=='__main__':
    revision,matrix=resolve(get)
    print(json.dumps({'revision':revision,'files':matrix},indent=2))
    with open(os.environ['GITHUB_OUTPUT'],'a') as f:
        f.write(f'revision={revision}\nmatrix={json.dumps(matrix,separators=(",",":"))}\n')
