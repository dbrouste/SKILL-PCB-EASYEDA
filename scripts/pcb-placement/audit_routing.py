"""Replay a placement preview with reference demands from the original layout."""
import argparse,json,hashlib
from pathlib import Path
from optimize import build,snapshot,violations
from optimize_groups import load_start
from routing import evaluate,pad_via_proximity

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('geometry','config','routing'):p.add_argument(k,type=Path)
    p.add_argument('--proposal',type=Path);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    inputs=[a.geometry,a.config,a.routing]+([a.proposal] if a.proposal else [])
    if a.out.resolve() in [f.resolve() for f in inputs]:p.error('Output must be separate')
    gb,cb,rb=[f.read_bytes() for f in inputs[:3]]
    g,c,r=map(json.loads,(gb,cb,rb));m,meta,ko,gap,raw=build(g,c);ini=snapshot(m)
    if violations(m,meta,ko,gap):p.error('Invalid initial geometry')
    ref=evaluate(raw,m,c,r)
    if a.proposal:
        q=json.loads(a.proposal.read_bytes())
        if q.get('geometry_sha256')!=hashlib.sha256(gb).hexdigest() or q.get('config_sha256')!=hashlib.sha256(cb).hexdigest():p.error('Proposal snapshot mismatch')
        load_start(m,meta,q,ini)
        if violations(m,meta,ko,gap):p.error('Invalid proposed geometry')
    out={'reference':ref,'candidate':evaluate(raw,m,c,r,ref['reference_demands']) if a.proposal else ref,'pad_via_flags':pad_via_proximity(raw,m,r['clearance_mm'])}
    a.out.write_text(json.dumps(out,indent=2)+'\n')
if __name__=='__main__':main()
