"""Extract provisional via locations AFTER a simulated route; never writes EasyEDA."""
import argparse,hashlib,json
from pathlib import Path
from optimize import build,snapshot,violations,MIL,MM
from optimize_groups import load_start
from routing import Grid

def extract(raw,cfg,routing,proposal):
    m,meta,ko,gap,raw=build(raw,cfg);ini=snapshot(m)
    load_start(m,meta,proposal,ini)
    if violations(m,meta,ko,gap):raise ValueError('Invalid placement')
    grid=Grid(raw,m,cfg,routing)
    report=proposal['route_after'];seq=report['sequential']
    if report['grid']!=[grid.nx,grid.ny] or tuple(report['grid_origin_nm'])!=grid.origin or report['pitch_nm']!=grid.pitch:raise ValueError('Route grid mismatch')
    vias={};existing=0;new=0;failed=[]
    for record in seq['links']:
        net=record['net']
        if record['status']!='ok':
            failed.append({k:record[k] for k in ('net','a','b','status')});continue
        path=record['path_grid']
        if not path or path[0] not in grid.padcells[record['a']] or path[-1] not in grid.padcells[record['b']]:raise ValueError('Route endpoints mismatch')
        if any(not 0<=k<2*grid.n or not grid.free(k//grid.n,k%grid.n,net,True) for k in path):raise ValueError('Route crosses blocked grid')
        for a,b in zip(path,path[1:]):
            l,c=divmod(a,grid.n);ll,cc=divmod(b,grid.n)
            if l==ll:
                if abs(c%grid.nx-cc%grid.nx)+abs(c//grid.nx-cc//grid.nx)!=1:raise ValueError('Nonadjacent grid path')
                continue
            if c!=cc:raise ValueError('Invalid layer transition')
            kind=grid.via(c,net,True)
            if not kind:raise ValueError('Invalid via transition')
            if kind=='existing':existing+=1;continue
            new+=1;x,y=grid.xy(c)
            # Same-net transitions at same coordinates represent a single
            # proposed plated via; cross-net reservations remain checked.
            v=vias.setdefault((net,x,y),{'net':net,'x_mil':x/MIL,'y_mil':y/MIL,'diameter_mm':grid.via_d/MM,'demands':[]})
            demand=[record['a'],record['b']]
            if demand not in v['demands']:v['demands'].append(demand)
        grid.mark(path,net)
    if new!=seq['new_via_transitions'] or existing!=seq['existing_transitions']:raise ValueError('Transition counts mismatch')
    return {'schema':'simulated-via-plan-v41','board_modified':False,'complete':not failed and not report['excluded_plane_nets'],
            'demands_successful':seq['connected'],'demands_total':seq['demands'],'failed_demands':failed,
            'excluded_plane_nets':report['excluded_plane_nets'],'new_via_transitions':new,'unique_proposed_vias':len(vias),
            'existing_transitions':existing,'vias':list(vias.values()),
            'warnings':['Exploratory output after partial sequential routing; not a drill or fabrication file. No drill diameter was selected, and no planes or stitching vias were synthesized. Do not import automatically.']}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('geometry','config','routing','proposal'):p.add_argument(k,type=Path)
    p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    files=[a.geometry,a.config,a.routing,a.proposal]
    if a.out.resolve() in [f.resolve() for f in files]:p.error('Output must be separate')
    data=[x.read_bytes() for x in files];g,c,r,q=map(json.loads,data)
    for k,v in zip(('geometry','config','routing'),data):
        if q.get(k+'_sha256')!=hashlib.sha256(v).hexdigest():p.error('Snapshot mismatch: '+k)
    o=extract(g,c,r,q);a.out.write_text(json.dumps(o,indent=2)+'\n')
    print(json.dumps({k:o[k] for k in ('complete','demands_successful','demands_total','new_via_transitions','unique_proposed_vias')}))
if __name__=='__main__':main()
