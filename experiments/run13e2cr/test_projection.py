"""Tiny SQLite fixture: verify exact payload, timestamp and topic checks fail closed."""
import hashlib
from pathlib import Path
import sqlite3
import struct
import tempfile
import audit_projection as audit

def main():
    with tempfile.TemporaryDirectory() as tmp:
        p=Path(tmp)/'converted_0.db3'
        types=audit.TYPES
        audit.COUNTS={k:2 for k in types}
        source={'policy':audit.POLICY,'counts':audit.COUNTS,'topic_types':types,'topic_sha256':{}}
        with sqlite3.connect(p) as c:
            c.executescript('CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT,type TEXT,serialization_format TEXT); CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER,timestamp INTEGER,data BLOB);')
            for i,(n,t) in enumerate(types.items(),1):
                c.execute('INSERT INTO topics VALUES (?,?,?,?)',(i,n,t,'cdr'))
                stream=bytearray()
                for ts in (10,20):
                    raw=f'payload {i}:{ts}'.encode()
                    c.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES (?,?,?)',(i,ts,raw))
                    for f in (n.encode(),t.encode(),struct.pack('>q',ts),raw):
                        stream+=len(f).to_bytes(8,'big')+f
                source['topic_sha256'][n]=hashlib.sha256(stream).hexdigest()
        assert audit.verify_db(p.parent,source)['counts']==audit.COUNTS
        for sql,reverse in (
            ("UPDATE messages SET data=X'00' WHERE id=1", "UPDATE messages SET data=CAST('payload 1:10' AS BLOB) WHERE id=1"),
            ("UPDATE messages SET timestamp=11 WHERE id=1", "UPDATE messages SET timestamp=10 WHERE id=1"),
            ("UPDATE topics SET serialization_format='other' WHERE id=1", "UPDATE topics SET serialization_format='cdr' WHERE id=1")):
            with sqlite3.connect(p) as c:
                c.execute(sql)
            try:
                audit.verify_db(p.parent,source)
            except AssertionError:
                pass
            else:
                raise RuntimeError(f'tampering not rejected: {sql}')
            with sqlite3.connect(p) as c:
                c.execute(reverse)
            audit.verify_db(p.parent,source)
        print('projection fixture and payload/timestamp/format tamper rejection pass')

if __name__=='__main__':
    main()
