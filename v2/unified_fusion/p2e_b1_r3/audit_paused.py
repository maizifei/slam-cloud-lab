#!/usr/bin/env python3
"""Require R2's original gates AND the new paused-start receipt. Never waive exact input."""
from pathlib import Path
import json,os,sys
from paused_gate import topology,STABLE_SECONDS

def read(p):return json.loads(p.read_text())
def main():
    e=Path('evidence');out=e/'i2nav-b2'
    r=dict(stage='P2-E-B1-R3',sequence=os.environ['SEQUENCE'],promotion=False,full_17_case_admission=False,
           checks={},errors={})
    def check(name,fn):
        try:r['checks'][name]=bool(fn())
        except Exception as exc:r['checks'][name]=False;r['errors'][name]=str(exc)
    def pause():
        g=read(out/'paused_start_gate.json');r['startup_gate']=g
        return (g['ready'] and g['initially_paused'] and g['resumed'] and
                g['pre_resume_trace_empty'] and not any(g['pre_resume_monitor_counts'].values())
                and g['stable_seconds']>=STABLE_SECONDS and topology(g['endpoints'],*g['sensor_topics']))
    def exact():
        q=read(e/'p2c2-report.json')
        r['callback_receipts']=q['callback_receipts']
        return q['checks']['all_callbacks_exact'] and all(x['exact'] for x in q['callback_receipts'].values())
    def original():
        q=read(e/'p2e-b1-r1.json');r['original_lifecycle_report']=q
        return q['sequence']==r['sequence'] and q['pass'] and all(q['checks'].values())
    check('paused_graph_and_no_pre_resume_callbacks',pause)
    check('four_exact_callback_tapes',exact)
    check('original_r1_lifecycle_and_b1_sentinel_gates',original)
    r['pass']=all(r['checks'].values())
    (e/'p2e-b1-r3.json').write_text(json.dumps(r,indent=2)+'\n')
    print(json.dumps(r,indent=2),flush=True)
    return 0 if r['pass'] else 2
if __name__=='__main__':sys.exit(main())
