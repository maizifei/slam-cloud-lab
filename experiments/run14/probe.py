#!/usr/bin/env python3
"""Bounded public-data preflight. Pass means mandatory file headers verified, not full download."""
import hashlib, importlib.util, json, pathlib, urllib.request, re
from html.parser import HTMLParser
P=pathlib.Path("evidence/run14a"); P.mkdir(parents=True,exist_ok=True)
spec=importlib.util.spec_from_file_location("manifest","experiments/run13e1/manifest.py")
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
report={"mandatory":[],"optional":[]}
def read_prefix(url, n=65536):
    req=urllib.request.Request(url,headers={"Range":f"bytes=0-{n-1}","User-Agent":"slam-cloud-lab-run14"})
    with urllib.request.urlopen(req,timeout=60) as r:
        return dict(status=r.status,content_range=r.headers.get("Content-Range"),content_type=r.headers.get("Content-Type"),content_length=r.headers.get("Content-Length"),final_host=urllib.parse.urlparse(r.url).netloc),r.read(n)
import urllib.parse
try:
    rev,rows=m.resolve(m.get)
    report["revision"]=rev
    for row in rows:
        if row["sequence"] not in ("construction_seq1","construction_seq2"): continue
        seq=row["sequence"]; item=dict(row)
        report["mandatory"].append(item)
        try:
            url=f"https://huggingface.co/datasets/Willyzw/rtk-slam-dataset/resolve/{rev}/ros2/{seq}/{seq}.db3"
            meta,b=read_prefix(url)
            item.update(meta,sqlite_header=b.startswith(b"SQLite format 3\x00"),prefix_sha256=hashlib.sha256(b).hexdigest(),prefix_bytes=len(b))
            length=meta["content_range"] or ""
            item["size_verified"]=length.endswith("/"+str(row["size"])) or (meta["status"]==200 and meta["content_length"]==str(row["size"]))
            refs={}
            for f in [pathlib.Path(f"data/eval/data/{seq}/rtk.txt"),pathlib.Path(f"data/eval/ground_truth/{seq}.csv")]:
                refs[str(f)]={"exists":f.is_file(),"size":f.stat().st_size if f.is_file() else 0,"sha256":hashlib.sha256(f.read_bytes()).hexdigest() if f.is_file() else None}
            item["references"]=refs
            item["pass"]=item["sqlite_header"] and item["size_verified"] and all(v["size"]>0 for v in refs.values())
        except Exception as e:
            item.update(pass_=False,error=str(e), **{"pass":False})
except Exception as e:
    report["mandatory_error"]=str(e)
class Links(HTMLParser):
    def __init__(self): super().__init__();self.links=[]
    def handle_starttag(self,tag,attrs):
        if tag=="a":
            v=dict(attrs).get("href","")
            if v: self.links.append(v)
for name,url in [
    ("Mag4D","https://mag4d-dataset.github.io/Mag4d-Dataset/"),
    ("UrbanNav","https://raw.githubusercontent.com/IPNL-POLYU/UrbanNavDataset/master/README.md"),
    ("OxfordSpires","https://dynamic.robots.ox.ac.uk/datasets/oxford-spires/"),
    ("MSN-DE","https://raw.githubusercontent.com/lizhipro/MSN-DE/main/README.md"),
    ("TIERS","https://raw.githubusercontent.com/TIERS/multi_modal_lidar_dataset/main/README.md")]:
    item={"name":name,"url":url,"level":"L0"}
    try:
        meta,b=read_prefix(url,262144);doc=b.decode("utf-8",errors="replace")
        parser=Links();parser.feed(doc)
        links=parser.links+re.findall(r'https?://[^\s<>"\)]+',doc)
        item.update(meta,level="L1-document-only",candidate_links=sorted(set(l for l in links if any(k in l.lower() for k in ("download","drive.google","dropbox","kaggle","sharepoint","onedrive","huggingface","zenodo","dataset"))))[:100])
    except Exception as e: item["error"]=str(e)
    report["optional"].append(item)
report["pass"]=len(report["mandatory"])==2 and all(x.get("pass") for x in report["mandatory"])
(P/"dataset_probe.json").write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
if not report["pass"]:raise SystemExit("RTK-SLAM pair preflight failed")
