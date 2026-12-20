#!/usr/bin/env python3
"""Strict P0 plan resolver. Frozen v1 recipes are the only executable recipes until P1 ports candidates."""
import argparse, hashlib, json, pathlib, re, subprocess, sys
ROOT=pathlib.Path(__file__).resolve().parents[1]
ID=re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.-]{0,79}$')
# The P0 executor mapping is an audited lock of the three existing recipes.
FROZEN_RECIPE_DIGESTS={'rtk-slam': '723a9cca47f0ca2e45e76852e870b5b80b4fec0aa650ae6743eb5fcf57dfd5a6', 'msn-de': '84f691ac8f304b01cb52625533a0a428ca0b2f4e70aa3b3eb3dd7f7bb71109db', 'i2nav-robot': 'c956a49b7e6a8be2b4651eb6680b29e9385d0d210c5218a5c5bbeea18f6bf0bd'}
SHA=re.compile(r'^[a-f0-9]{40}$')
def require(ok,msg):
    if not ok:raise ValueError(msg)
def digest(raw):return hashlib.sha256(raw).hexdigest()
def canonical(obj):return json.dumps(obj,sort_keys=True,separators=(',',':'),ensure_ascii=False,allow_nan=False).encode()
def read(path):
    def unique(pairs):
        d={}
        for k,v in pairs:
            require(k not in d,'duplicate JSON key: '+k);d[k]=v
        return d
    return json.loads(path.read_text(),object_pairs_hook=unique)
def fields(d,expected,label):
    require(type(d) is dict and set(d)==set(expected),label+' fields must be '+', '.join(expected))
def identifiers(values,label):
    require(type(values) is list and bool(values) and all(type(x) is str and ID.fullmatch(x) for x in values),label+' requires identifiers')
    require(len(values)==len(set(values)),label+' has duplicates')
def catalog_check(catalog,root):
    require(catalog['schema_version']==2,'unknown catalog schema')
    ids=[x['id'] for x in catalog['recipes']]; identifiers(ids,'recipe IDs')
    for d in catalog['recipes']:
        require(d['id'] in FROZEN_RECIPE_DIGESTS and digest(canonical(d))==FROZEN_RECIPE_DIGESTS[d['id']], 'unverified recipe content: '+d['id'])
        require(SHA.fullmatch(d['snapshot']) is not None,'invalid snapshot')
        identifiers(d['sequences'],'sequences');identifiers(d['variants'],'variants')
        require(type(d['gnss_hz']) in (int,float) and d['gnss_hz']>0,'invalid frequency')
        p=root/d['workflow'];require(p.is_file(),'workflow missing '+str(p))
        require(digest(p.read_bytes())==d['workflow_sha256'],'frozen workflow changed: '+d['workflow'])
    return {x['id']:x for x in catalog['recipes']}
def resolve(request,catalog,root=ROOT):
    recipes=catalog_check(catalog,root)
    fields(request,['schema_version','experiment_id','profile','purpose','mode','datasets'],'request')
    require(type(request['schema_version']) is int and request['schema_version']==2,'wrong request schema')
    require(type(request['experiment_id']) is str and ID.fullmatch(request['experiment_id']),'invalid experiment ID')
    require(type(request['purpose']) is str and 1<=len(request['purpose'])<=500,'purpose required')
    require(request['mode'] in ('plan_only','execute'),'unknown mode')
    require(request['profile'] in catalog['profiles'],'unknown fusion profile')
    profile=catalog['profiles'][request['profile']]
    fields(profile,['requires','disabled'],'profile')
    identifiers(profile['requires'],'required capabilities')
    require(type(profile['disabled']) is list and all(type(x) is str and ID.fullmatch(x) for x in profile['disabled']),'invalid disabled observations')
    require(len(set(profile['disabled']))==len(profile['disabled']),'duplicate disabled observation')
    require(not set(profile['requires'])&set(profile['disabled']),'required capability disabled by profile')
    require(type(request['datasets']) is list and len(request['datasets'])>0,'empty datasets')
    ds=[];seen=set();cases=[]; artifacts=[]
    for spec in request['datasets']:
        fields(spec,['id','baseline_sha','candidate_sha','gnss_hz','playback_rate','sequences','variants'],'dataset request')
        key=spec['id'];require(type(key) is str and key in recipes,'unknown recipe: '+str(key))
        require(key not in seen,'duplicate dataset: '+key);seen.add(key)
        d=recipes[key]; capabilities=set(d['capabilities'])
        require(set(profile['requires'])<=capabilities,
                'profile not qualified for recipe '+key)
        require(request['profile'] in d['qualified_profiles'],'unqualified profile: '+key)
        # No silent fallback to legacy source. P0 recipes pin a complete existing executable matrix.
        for field in ('baseline_sha','candidate_sha'):
            require(type(spec[field]) is str and spec[field]==d['snapshot'],field+' not supported by frozen recipe '+key+'; register/validate a new recipe first')
        require(type(spec['gnss_hz']) in (int,float) and spec['gnss_hz']==d['gnss_hz'],'GNSS rate mismatch: '+key)
        require(type(spec['playback_rate']) in (int,float) and spec['playback_rate']==d['playback_rate'],'playback rate mismatch: '+key)
        for field in ('sequences','variants'):
            identifiers(spec[field],field)
            require(spec[field]==d[field],field+' must match frozen recipe '+key)
        ds.append({**spec,'code_snapshot':d['snapshot'],'workflow':d['workflow'],'workflow_sha256':d['workflow_sha256'],'reference':d['reference'],'source_lock':d['source_lock']})
        for sequence in spec['sequences']:
            for variant in spec['variants']:
                cases.append({'id':key+'/'+sequence+'/'+variant,'dataset':key,'sequence':sequence,'variant':variant,'source_sha':d['snapshot'],'gnss_hz':d['gnss_hz'],'playback_rate':d['playback_rate'],'reference':d['reference']})
        artifacts+=d['expected_artifacts']
    require(bool(cases),'zero qualified cases');require(len(set(artifacts))==len(artifacts),'artifact name collision')
    plan={'schema_version':2,'experiment_id':request['experiment_id'],'purpose':request['purpose'],
          'mode':request['mode'],'profile':request['profile'],'required_capabilities':profile['requires'],'disabled_observations':profile['disabled'],'request_sha256':digest(canonical(request)),
          'catalog_sha256':digest(canonical(catalog)),'datasets':ds,'cases':cases,
          'case_count':len(cases),'expected_artifacts':artifacts,'promotion':'never automatic'}
    plan['plan_sha256']=digest(canonical(plan))
    return plan
def pick_request(before,head,manual):
    base=ROOT/'v2'/'requests'
    if manual:
        require(ID.fullmatch(manual) is not None,'invalid request filename stem')
        return base/(manual+'.json')
    require(SHA.fullmatch(before) is not None and SHA.fullmatch(head) is not None and before!='0'*40,'invalid push range')
    p=subprocess.run(['git','diff','--name-status',before,head,'--','v2/requests/'],cwd=ROOT,check=True,capture_output=True,text=True)
    entries=[line.split('\t') for line in p.stdout.splitlines() if line]
    require(len(entries)==1 and len(entries[0])==2 and entries[0][0]=='A','push must add exactly one immutable request file')
    name=pathlib.PurePosixPath(entries[0][1])
    require(name.parent==pathlib.PurePosixPath('v2/requests') and name.suffix=='.json' and ID.fullmatch(name.stem),'request path invalid')
    return ROOT/name
def main():
    p=argparse.ArgumentParser();p.add_argument('--request',type=pathlib.Path);p.add_argument('--before');p.add_argument('--head');p.add_argument('--manual',default='');p.add_argument('--out',type=pathlib.Path,required=True);p.add_argument('--github-output',type=pathlib.Path);a=p.parse_args()
    path=a.request or pick_request(a.before,a.head,a.manual)
    catalog=read(ROOT/'v2'/'catalog.json');req=read(path)
    require(path.stem==req['experiment_id'],'filename and experiment ID mismatch')
    plan=resolve(req,catalog)
    a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(plan,indent=2,ensure_ascii=False)+'\n')
    print(f"{plan['experiment_id']}: {len(plan['datasets'])} datasets, {plan['case_count']} cases, {plan['mode']}, sha256={plan['plan_sha256']}")
    if a.github_output:
        chosen={d['id'] for d in plan['datasets']}
        with a.github_output.open('a') as f:
            for key in ('rtk-slam','msn-de','i2nav-robot'):f.write(f"{key.replace('-','_')}={str(key in chosen).lower()}\n")
            f.write(f"execute={str(plan['mode']=='execute').lower()}\nplan_sha256={plan['plan_sha256']}\nexperiment_id={plan['experiment_id']}\n")
if __name__=='__main__':
    try:main()
    except (ValueError,KeyError,TypeError,OSError,subprocess.CalledProcessError) as e:sys.exit('Plan rejected: '+str(e))
