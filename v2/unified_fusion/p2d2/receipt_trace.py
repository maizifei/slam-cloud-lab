"""Audit actual instrumented Super-LIO callback stamps against the sent tape."""
import collections, hashlib
from pathlib import Path


def audit(out, sent):
    out = Path(out)
    result = {}
    for kind, expected in sent.items():
        data = ''.join(f'{x}\n' for x in expected).encode()
        (out/f'lio_{kind}_sent_ns.txt').write_bytes(data)
        path = out/f'lio_{kind}_received_ns.txt'
        raw = path.read_bytes() if path.is_file() else b''
        actual = [int(x) for x in raw.splitlines()]
        missing = collections.Counter(expected)-collections.Counter(actual)
        extra = collections.Counter(actual)-collections.Counter(expected)
        first_diff = next((i for i,(a,b) in enumerate(zip(expected,actual)) if a!=b),
                          min(len(expected),len(actual)) if len(expected)!=len(actual) else None)
        result[kind] = dict(expected=len(expected), actual=len(actual),
                            exact=expected==actual and bool(expected) and path.is_file(),
                            sent_sha256=hashlib.sha256(data).hexdigest(),
                            received_sha256=hashlib.sha256(raw).hexdigest(),
                            missing_count=sum(missing.values()), extra_count=sum(extra.values()),
                            first_missing_ns=list(missing.elements())[:20],
                            first_extra_ns=list(extra.elements())[:20],
                            first_difference_index=first_diff)
    return result
