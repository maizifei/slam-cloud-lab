"""Read-only rosbag2 SQLite structural qualification; no dataset semantics."""
import sqlite3
def inspect(path):
    with sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        if db.execute('PRAGMA quick_check').fetchall()!=[('ok',)]:
            raise ValueError('SQLite quick_check failed')
        rows=db.execute("""SELECT t.name,t.type,t.serialization_format,COUNT(m.id),MIN(m.timestamp),MAX(m.timestamp)
          FROM topics t LEFT JOIN messages m ON m.topic_id=t.id GROUP BY t.id ORDER BY t.name""").fetchall()
        total=db.execute('SELECT COUNT(*) FROM messages').fetchone()[0]
        if sum(r[3] for r in rows)!=total or not total: raise ValueError('message coverage mismatch')
        topics=[]
        for name,typ,fmt,n,start,end in rows:
            topics.append(dict(name=name,type=typ,serialization_format=fmt,count=n,start_ns=start,end_ns=end,mean_hz=(n-1)*1e9/(end-start) if n>1 and end>start else None))
        return dict(integrity='ok',message_count=total,topics=topics)
