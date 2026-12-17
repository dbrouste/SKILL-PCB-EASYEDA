"""V3 electrical-aware placement preview, starting from a V2 proposal."""
import argparse,hashlib,json
from pathlib import Path
from optimize_groups import refine

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('geometry','config','groups','electrical'):p.add_argument(name,type=Path)
    p.add_argument('--start-proposal',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args()
    inputs=[a.geometry,a.config,a.groups,a.electrical,a.start_proposal]
    if a.out.resolve() in [x.resolve() for x in inputs]:p.error('Output must be separate')
    gb,cb,sb,eb,pb=[x.read_bytes() for x in inputs]
    sha=lambda b:hashlib.sha256(b).hexdigest()
    start=json.loads(pb)
    for k,b in [('geometry',gb),('config',cb)]:
        if start.get(k+'_sha256')!=sha(b):p.error('Start snapshot hash mismatch: '+k)
    o=refine(json.loads(gb),json.loads(cb),json.loads(sb),start,json.loads(eb))
    o.update(geometry_sha256=sha(gb),config_sha256=sha(cb),groups_sha256=sha(sb),electrical_sha256=sha(eb),start_proposal_sha256=sha(pb))
    a.out.write_text(json.dumps(o,indent=2)+'\n')
    print(json.dumps({k:o[k] for k in ('status','before','start','after','electrical_score','evaluated','geometry_legal','runtime_seconds')}))
if __name__=='__main__':main()
