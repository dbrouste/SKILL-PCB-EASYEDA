"""V4 bounded routing-guided refinement, preserving V3 electrical objectives."""
import argparse,json,hashlib,time,math
from pathlib import Path
from collections import defaultdict
from optimize import build,snapshot,restore,violations,MM,MIL
from optimize_groups import compile_groups,distances,net_values,positions,load_start
from electrical import Electrical
from routing import Grid,evaluate,mst_edges
from itertools import product

def quick_score(raw,model,cfg,spec,demands):
    """Cheap pad access/crossing screening. Full route evaluation selects finalists."""
    grid=Grid(raw,model,cfg,spec)
    padmap={p[0]:p for p in grid.pads}
    pairs=[(n,padmap[a],padmap[b]) for n,a,b in demands]
    ids={p[0] for _,a,b in pairs for p in (a,b)}
    free={i:sum(grid.free(k//grid.n,k%grid.n,padmap[i][1],False) for k in grid.padcells[i]) for i in ids}
    blocked=sum(not free[i] for i in ids)
    failures=sum(not free[a[0]] or not free[b[0]] for _,a,b in pairs)
    return (failures,blocked,-sum(min(5,n) for n in free.values()))

def score(report):
    # Coverage first, then congestion, then routing cost. Fixed demands.
    s=report['sequential'];i=report['independent']
    return (-s['connected'],-i['connected'],len(report['blocked_pads']),i['shared_center_cells'],s['new_via_transitions'],s['bottom_mm'],s['top_mm']+s['bottom_mm'])

def refine(raw,cfg,groups_spec,electrical_spec,route_spec,start,*,max_trials=8):
    model,meta,ko,gap,raw=build(raw,cfg);initial=snapshot(model)
    if violations(model,meta,ko,gap):raise ValueError('Initial geometry invalid')
    groups=compile_groups(raw,model,meta,groups_spec);elec=Electrical(raw,model,meta,electrical_spec)
    p=positions(model);initial_g=distances(groups,p);initial_e=elec.values(p.__getitem__);initial_n=net_values(model,p)
    t=time.perf_counter()
    baseline=evaluate(raw,model,cfg,route_spec)
    demands=baseline['reference_demands']
    load_start(model,meta,start,initial);start_state=snapshot(model)
    if violations(model,meta,ko,gap):raise ValueError('Invalid V3 geometry')
    p=positions(model);start_g=distances(groups,p);start_e=elec.values(p.__getitem__);start_n=net_values(model,p)
    if any(start_n[k]>initial_n[k]+2 for k in initial_n):raise ValueError('Start HPWL exceeds initial')
    weights={k:model.nets[k].weight for k in initial_n}
    weighted=lambda n:sum(v*weights[k] for k,v in n.items())
    start_report=evaluate(raw,model,cfg,route_spec,demands)
    # Candidate generation: targeted components with blocked pad or congested
    # route attempts first, followed by remaining allowed mobile refs.
    badrefs=defaultdict(int)
    for q in start_report['sequential']['links']:
        if q['status']!='ok':
            for side in ('a','b'):badrefs[q[side].split(':')[0]]+=1
    blocked_refs={pid.split(':')[0] for pid in start_report['blocked_pads']}
    mobile=sorted((i for i,m in enumerate(meta) if m['mobile']),key=lambda i:(-badrefs[meta[i]['ref']],meta[i]['ref']))
    # One-component local moves: filter cheap electrical and geometry guards.
    # Screen via full pad-access grid only after these strict checks.
    quick_start=quick_score(raw,model,cfg,route_spec,demands)
    shortlist=[];legal=0;guarded=0;screened=0
    step=round(float(groups_spec.get('step_mm',.1))*MM)
    for i in mobile:
        ref=meta[i]['ref'];f=model.footprints[i];x,y,r=start_state[i]
        offsets=[(d*step,0) for d in (-2,-1,1,2)]+[(0,d*step) for d in (-2,-1,1,2)]
        if ref in blocked_refs:
            offsets += [(d*step,0) for d in (-8,-6,-4,4,6,8)]+[(0,d*step) for d in (-8,-6,-4,4,6,8)]+[(a*step,b*step) for a,b in product((-4,4),repeat=2)]
        poses=[(dx,dy,r) for dx,dy in offsets]+[(0,0,a) for a in (0,-90,-180,-270) if (a-r)%360]
        if ref in blocked_refs:
            xx,yy,rr=initial[i];poses.append((xx-x,yy-y,rr))
            # Test reorientation at the more distant positions as well.
            poses += [(dx,dy,a) for dx,dy in offsets[-16:] for a in (0,-90,-180,-270) if (a-r)%360]
        for dx,dy,angle in poses:
            f.x=x+dx;f.y=y+dy;f.set_angle(angle)
            if violations(model,meta,ko,gap):continue
            legal+=1;p=positions(model);g=distances(groups,p);e=elec.values(p.__getitem__);n=net_values(model,p)
            # No group/metric worse than V3; net HPWL no worse than initial;
            # overall weighted/unweighted HPWL no worse than V3.
            if any(a>b for a,b in zip(g,start_g)) or any(a>b for a,b in zip(e,start_e)):continue
            if any(n[k]>initial_n[k]+2 for k in n) or sum(n.values())>sum(start_n.values())+2 or weighted(n)>weighted(start_n)+2:continue
            guarded+=1
            # Cheap grid only on candidates satisfying all prior objectives.
            q=quick_score(raw,model,cfg,route_spec,demands);screened+=1
            # Allow candidates with equal quick score; routes may change despite
            # unchanged access counts. Sort deterministically.
            if q<=quick_start:shortlist.append((q,-badrefs[ref],elec.score(e,initial_e),ref,i,(f.x,f.y,f.angle_deg)))
        f.x=x;f.y=y;f.set_angle(r)
    shortlist.sort()
    # Diversify: at most two tests per component in first round.
    chosen=[];count=defaultdict(int)
    for q in shortlist:
        if count[q[4]]>=2:continue
        chosen.append(q);count[q[4]]+=1
        if len(chosen)>=max_trials:break
    best=start_report;best_state=start_state;trials=[]
    for q in chosen:
        restore(model,start_state);f=model.footprints[q[4]];f.x,f.y=q[5][:2];f.set_angle(q[5][2])
        rep=evaluate(raw,model,cfg,route_spec,demands)
        better=score(rep)<score(best)
        # Never sacrifice coverage of a previously successful priority demand
        # or any independently routable demand, regardless of aggregate score.
        def ok(r,mode):return {(a['net'],a['a'],a['b']) for a in r[mode]['links'] if a['status']=='ok'}
        # Preserve all successfully connected sequential demands; adding a
        # different success at the expense of an existing one is not a gain.
        keeps=ok(start_report,'independent')<=ok(rep,'independent') and ok(start_report,'sequential')<=ok(rep,'sequential')
        trials.append({'ref':q[3],'pose_nm':q[5],'score':score(rep),'keep_coverage':keeps,'accepted_best':better and keeps})
        if better and keeps:best=rep;best_state=snapshot(model)
    restore(model,best_state)
    if violations(model,meta,ko,gap) or best_state[len(meta):]!=initial[len(meta):]:raise RuntimeError('Invalid final state')
    p=positions(model);g=distances(groups,p);e=elec.values(p.__getitem__);n=net_values(model,p)
    if any(a>b for a,b in zip(g,start_g)) or any(a>b for a,b in zip(e,start_e)) or any(n[k]>initial_n[k]+2 for k in n) or sum(n.values())>sum(start_n.values())+2 or weighted(n)>weighted(start_n)+2:raise RuntimeError('Final guards failed')
    changes=[{'id':m['id'],'ref':m['ref'],'layer':m['layer'],'before':{'x':initial[i][0]/MIL,'y':initial[i][1]/MIL,'rotation':(-initial[i][2])%360},'after':{'x':best_state[i][0]/MIL,'y':best_state[i][1]/MIL,'rotation':(-best_state[i][2])%360}} for i,m in enumerate(meta) if best_state[i]!=initial[i] and m['mobile']]
    return {'schema':'placement-proposal-v4','units':'mil','coordinate_frame':'native_y_up','board_modified':False,
            'status':'improved' if best_state!=start_state else 'retained_start',
            'before':{'hpwl_mm':sum(initial_n.values())/MM},'start':{'hpwl_mm':sum(start_n.values())/MM},'after':{'hpwl_mm':sum(n.values())/MM},
            'electrical_score':{'initial':elec.score(initial_e,initial_e),'start':elec.score(start_e,initial_e),'after':elec.score(e,initial_e)},
            'groups':[{'id':q[0],'initial_mm':a/MM,'start_mm':b/MM,'after_mm':c/MM} for q,a,b,c in zip(groups,initial_g,start_g,g)],
            'electrical_metrics':elec.report(initial_e,start_e,e),'changes':changes,
            'route_initial':baseline,'route_start':start_report,'route_after':best,
            'screening':{'legal_poses':legal,'guarded_poses':guarded,'screened':screened,'shortlist':len(shortlist),'trials':trials},
            'runtime_seconds':time.perf_counter()-t,
            'warnings':['Coarse grid and greedy order are heuristic; incomplete search is not proof of unroutability. Existing tracks are removed in preview, vias fixed. AGND excluded; no copper plane continuity. Width/clearance/via dimensions exploratory. No DRC or fabrication claim.']}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('geometry','config','groups','electrical','routing'):p.add_argument(k,type=Path)
    p.add_argument('--start-proposal',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--max-trials',type=int,default=8)
    a=p.parse_args();files=[a.geometry,a.config,a.groups,a.electrical,a.routing,a.start_proposal]
    if a.out.resolve() in [f.resolve() for f in files] or not 1<=a.max_trials<=30:p.error('Invalid output or trial limit')
    raw=[f.read_bytes() for f in files];data=list(map(json.loads,raw));sha=lambda b:hashlib.sha256(b).hexdigest()
    for k,b in zip(('geometry','config','groups','electrical'),raw):
        if data[-1].get(k+'_sha256')!=sha(b):p.error('Start proposal hash mismatch: '+k)
    o=refine(*data,max_trials=a.max_trials)
    o.update({k+'_sha256':sha(b) for k,b in zip(('geometry','config','groups','electrical','routing','start_proposal'),raw)})
    a.out.write_text(json.dumps(o,indent=2)+'\n')
    print(json.dumps({k:o[k] for k in ('status','before','start','after','electrical_score','screening','runtime_seconds')}))
if __name__=='__main__':main()
