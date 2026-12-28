"""Read-only upstream manifest inspection at a fixed commit, no source modification."""
from pathlib import Path
import re,sys,json,hashlib,subprocess,xml.etree.ElementTree as E
from prepare import HERE,read,digest
Q=read(HERE/'e06-a-request.json')
def git(p,*args):return subprocess.check_output(['git','-C',str(p),*args],text=True).strip()
def main(s,root,out):
    q=next(x for x in Q['source_pins'] if x['id']==s)
    assert git(root,'rev-parse','HEAD')==q['sha']
    files=git(root,'ls-files').splitlines()
    assert len(files)>10
    manifests=[];interfaces=[];options=[];runtime=[]
    for f in files:
        p=root/f
        if not p.is_file() or p.is_symlink() or p.stat().st_size>2_000_000:continue
        if p.name=='package.xml':
            d=E.parse(p).getroot()
            manifests.append(dict(path=f,sha256=digest(p),name=d.findtext('name'),version=d.findtext('version'),licenses=[x.text for x in d.findall('license')],depends=[{'type':x.tag,'name':x.text,'condition':x.get('condition')} for x in d if x.tag.endswith('depend')]))
        if p.name in ('CMakeLists.txt','.gitmodules') or p.suffix=='.repos':
            interfaces.append(dict(path=f,sha256=digest(p)))
            if p.name=='CMakeLists.txt':
                txt=p.read_text(errors='replace')
                for n,l in enumerate(txt.splitlines(),1):
                    if re.search(r'^\s*(option|find_package|add_executable|FetchContent_Declare)\s*\(',l,re.I):
                        options.append(dict(path=f,line=n,declaration=l.strip()[:250]))
        if (p.suffix in ('.yaml','.yml','.py','.cpp','.hpp','.h','.md','.json') and re.search('localiz|reloc|map_compiler|offline|replay|initialpose|mid360|lidar_loc',f,re.I)):
            runtime.append(dict(path=f,sha256=digest(p)))
    r=dict(stage='E06-A-source',candidate=s,source=q,revision_verified=True,tracked_files=len(files),package_manifests=manifests,build_manifests=interfaces,build_declarations=options,runtime_path_candidates=runtime,submodule_manifest=[x for x in git(root,'ls-tree','-r','HEAD').splitlines() if x.startswith('160000 ')],source_dirty=bool(git(root,'status','--porcelain','--untracked-files=no')),native_build_verified=False,runtime_verified=False,formal_accuracy=False,promotion=False)
    assert not r['source_dirty'] and len(manifests)+len(interfaces)>0
    out.mkdir(parents=True,exist_ok=True);(out/'source.json').write_text(json.dumps(r,indent=2)+'\n')
    print(s,'source',q['sha'],'packages',len(manifests),'build manifests',len(interfaces),'runtime candidates',len(runtime))
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
