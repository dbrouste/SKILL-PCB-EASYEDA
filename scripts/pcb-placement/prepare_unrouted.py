"""V4.1: create a non-destructive, unrouted placement snapshot."""
import argparse,copy,hashlib,json
from pathlib import Path
from optimize import unwrap

def prepare(raw,cfg,electrical,keep_via_ids=()):
    src=unwrap(raw)
    if electrical.get('schema')!='placement-electrical-v3':raise ValueError('Invalid electrical schema')
    keep=list(keep_via_ids)
    if len(set(keep))!=len(keep):raise ValueError('Duplicate retained via ID')
    byid={v['id']:v for v in src['vias']}
    if len(byid)!=len(src['vias']):raise ValueError('Duplicate source via ID')
    if set(keep)-set(byid):raise ValueError('Unknown retained via ID: '+str(sorted(set(keep)-set(byid))))
    # A generic region export may contain copper/mechanical data with no
    # classification. Refuse instead of deleting or ignoring an unknown area.
    if src.get('regions'):raise ValueError('Unclassified regions present: review copper and mechanical constraints before rip-up')
    if any(p.get('layer') in (1,2,*range(15,47)) for p in src.get('polylines',[])):
        raise ValueError('Unclassified copper polyline: review before rip-up')
    g=copy.deepcopy(src);c=copy.deepcopy(cfg);e=copy.deepcopy(electrical)
    removed={k:len(g[k]) for k in ('tracks','arcs','pours')}
    removed['vias']=len(g['vias'])-len(keep)
    for k in ('tracks','arcs','pours'):g[k]=[]
    g['vias']=[v for v in g['vias'] if v['id'] in keep]
    # Return paths are scored through explicit loops/links to component pads,
    # not through arbitrary pre-existing routing vias.
    dropped=[m['id'] for m in e.get('return_access',[])]
    e['return_access']=[]
    c['allow_routed_preview']=False
    # Preserve all component pads, including plated-through pads, and all
    # placement limits. Unknown net weights are diagnosed later by build().
    manifest={'schema':'unrouted-preview-v41','board_modified':False,
              'removed_counts':removed,'retained_via_ids':sorted(keep),
              'removed_via_ids':[v['id'] for v in src['vias'] if v['id'] not in keep],
              'dropped_return_via_metrics':dropped,
              'components':len(g['comps']),'pads':sum(len(x['pads']) for x in g['comps']),
              'warnings':['All non-explicitly-retained old routing vias are removed only in the model. Export does not identify functional/locked vias; manually review before using this on a real board.',
                          'Tracks, arcs, and pours removed from model; no through-hole pads deleted. Plan nets are not validated. Review unclassified geometry and routing rules.']}
    return g,c,e,manifest

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('geometry','config','electrical'):p.add_argument(k,type=Path)
    p.add_argument('--keep-via',action='append',default=[]);p.add_argument('--out-dir',type=Path,required=True)
    a=p.parse_args();inputs=[a.geometry,a.config,a.electrical]
    paths=[a.out_dir/x for x in ('geometry.json','config.json','electrical.json','preparation.json')]
    if any(x.resolve() in [y.resolve() for y in inputs] for x in paths):p.error('Output must not overwrite input')
    data=[x.read_bytes() for x in inputs];g,c,e,m=prepare(*map(json.loads,data),a.keep_via)
    m['source_sha256']={k:hashlib.sha256(v).hexdigest() for k,v in zip(('geometry','config','electrical'),data)}
    a.out_dir.mkdir(parents=True,exist_ok=True)
    for path,obj in zip(paths,(g,c,e,m)):path.write_text(json.dumps(obj,indent=2)+'\n')
    print(json.dumps({k:m[k] for k in ('removed_counts','retained_via_ids','components','pads','board_modified')}))
if __name__=='__main__':main()
