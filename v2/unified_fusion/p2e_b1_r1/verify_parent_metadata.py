#!/usr/bin/env python3
"""Fail closed on exact parent artifact identity, including API byte-size field."""
import argparse
import copy
import json
import os
from pathlib import Path
import urllib.request

HERE = Path(__file__).resolve().parent

def normalize(a):
    return dict(artifact_id=a['id'], name=a['name'], digest=a['digest'],
                run_id=a['workflow_run']['id'], head_sha=a['workflow_run']['head_sha'],
                size_in_bytes=a['size_in_bytes'], expired=a['expired'])

def verify(lock, actual):
    fields = sorted(set(lock) | set(actual))
    mismatches = [k for k in fields if k not in lock or k not in actual
                  or type(lock[k]) is not type(actual[k]) or lock[k] != actual[k]]
    if mismatches or actual['expired'] is not False:
        raise ValueError(json.dumps(dict(expected=lock, actual=actual,
                                        mismatches=mismatches), sort_keys=True))
    if (actual['run_id'], actual['name']) != (52125374703, 'p2eb2r1-repaired-runtime'):
        raise ValueError('download step must match the locked B2-R1 parent')

def negative_tests(lock, a):
    variants = []
    for field, value in [('id', a['id']+1), ('name', 'wrong-name'),
                         ('digest', 'sha256:'+'0'*64), ('size_in_bytes', a['size_in_bytes']+1),
                         ('expired', True)]:
        bad = copy.deepcopy(a); bad[field] = value; variants.append(bad)
    for field, value in [('id', a['workflow_run']['id']+1), ('head_sha', '0'*40)]:
        bad = copy.deepcopy(a); bad['workflow_run'][field] = value; variants.append(bad)
    bad = copy.deepcopy(a); bad['size'] = bad.pop('size_in_bytes'); variants.append(bad)
    for bad in variants:
        try:
            verify(lock, normalize(bad))
        except (ValueError, KeyError):
            continue
        raise RuntimeError('metadata negative case was accepted')
    bad_lock = dict(lock)
    bad_lock['size'] = bad_lock.pop('size_in_bytes')
    try:
        verify(bad_lock, normalize(a))
    except ValueError:
        pass
    else:
        raise RuntimeError('legacy size-key mismatch was not rejected')
    print('exact parent metadata: 9 negative cases rejected')

def main():
    p = argparse.ArgumentParser()
    p.add_argument('--evidence', type=Path, required=True)
    p.add_argument('--api-json', type=Path, help='offline recorded API response, for local test only')
    args = p.parse_args()
    lock = json.loads((HERE/'prior-lock.json').read_text())['runtime']
    if args.api_json:
        a = json.loads(args.api_json.read_text())
    else:
        url = 'https://api.github.com/repos/'+os.environ['GITHUB_REPOSITORY']+'/actions/artifacts/'+str(lock['artifact_id'])
        req = urllib.request.Request(url, headers={'Authorization':'Bearer '+os.environ['GH_TOKEN']})
        with urllib.request.urlopen(req, timeout=60) as r:
            a = json.load(r)
    actual = normalize(a)
    args.evidence.parent.mkdir(parents=True, exist_ok=True)
    args.evidence.write_text(json.dumps(actual, indent=2)+'\n')
    verify(lock, actual)
    negative_tests(lock, a)
    print('verified immutable parent runtime', actual['artifact_id'], actual['digest'], actual['size_in_bytes'])

if __name__ == '__main__':
    main()
