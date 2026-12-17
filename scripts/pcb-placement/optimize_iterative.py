"""V4.2 route-informed local placement loop (read-only)."""
import argparse,hashlib,itertools,json,time
from pathlib import Path
from collections import Counter
from optimize import build,snapshot,restore,violations,MM,MIL
from optimize_groups import compile_groups,distances,net_values,positions,load_start
from electrical import Electrical,point_segment
from routing import Grid,evaluate,pad_geometry
from routing_iterative import portfolio,passes,successes,route_score,key

def refine(raw,cfg,groups_spec,electrical_spec,routing,start,*,rounds=2,trials=4,retry_budget=60000,portfolio_limit=4,baseline_reports=None):
    t0=time.perf_counter();model,meta,ko,gap,raw=build(raw,cfg);initial=snapshot(model)
    if violations(model,meta,ko,gap):raise ValueError('Invalid initial geometry')
    groups=compile_groups(raw,model,meta,groups_spec);elec=Electrical(raw,model,meta,electrical_spec)
    def metrics():
        p=positions(model);return distances(groups,p),elec.values(p.__getitem__),net_values(model,p)
    ig,ie,inn=metrics()
    demands=start['route_initial']['reference_demands'];priority=routing['priority_nets']
    # The same routing portfolio and retry budget for initial and optimized layout.
    initial_report=portfolio(raw,model,cfg,routing,demands,retry_budget,seed_report=start['route_initial'],limit=portfolio_limit) if baseline_reports is None else baseline_reports[0]
    load_start(model,meta,start,initial);base=snapshot(model)
    if violations(model,meta,ko,gap):raise ValueError('Invalid start placement')
    bg,be,bn=metrics();weights={k:model.nets[k].weight for k in bn}
    weighted=lambda n:sum(n[k]*weights[k] for k in n)
    def guards(g,e,n):
        return (all(a<=b for a,b in zip(g,bg)) and all(a<=b for a,b in zip(e,be)) and
                all(n[k]<=inn[k]+2 for k in n) and sum(n.values())<=sum(bn.values())+2 and weighted(n)<=weighted(bn)+2)
    if not guards(bg,be,bn):raise ValueError('Start HPWL guard failed')
    start_report=portfolio(raw,model,cfg,routing,demands,retry_budget,seed_report=start['route_after'],limit=portfolio_limit) if baseline_reports is None else baseline_reports[1]
    # Optional cached reports are internal only. Revalidate selected routes
    # when supplied and verify reference demand set before any placement.
    if baseline_reports is not None:
        for rep in baseline_reports:
            if set(map(tuple,rep['reference_demands']))!=set(map(tuple,demands)) or rep['routing_portfolio']['retry_budget']!=retry_budget:raise ValueError('Cached portfolio mismatch')
    current=base;current_report=start_report;history=[]
    step=round(groups_spec.get('step_mm',.1)*MM)
    mobile=[i for i,m in enumerate(meta) if m['mobile']]
    # Fixed reference demands; rank candidates using failed endpoints and
    # obstacles near failed chords, plus all mobile components as fallback.
    for roundno in range(rounds):
        restore(model,current)
        failed=[key(r) for r in current_report['sequential']['links'] if r['status']!='ok']
        counts=Counter(p.split(':')[0] for _,a,b in failed for p in (a,b))
        pg={p[0]:p[2] for p in pad_geometry(raw,model)}
        chords=[(a,b,pg[a],pg[b]) for _,a,b in failed]
        def near(i):
            f=model.footprints[i];ref=meta[i]['ref']
            return sum(point_segment((f.x,f.y),a,b)<2*MM for u,v,a,b in chords if ref not in (u.split(':')[0],v.split(':')[0]))
        ranks={i:(counts[meta[i]['ref']],near(i)) for i in mobile}
        # Local pose proposal generation. Strict electrical/geometric guard
        # before grid evaluation; use chord-length proxy only for shortlist.
        candidates=[];legal=guarded=0
        current_g,current_e,current_n=metrics()
        for i in mobile:
            f=model.footprints[i];x,y,r=current[i];ref=meta[i]['ref']
            offsets=[(d*step,0) for d in (-4,-2,-1,1,2,4)]+[(0,d*step) for d in (-4,-2,-1,1,2,4)]
            poses=[(x+dx,y+dy,r) for dx,dy in offsets]+[(x,y,a) for a in (0,-90,-180,-270) if (a-r)%360]
            for xx,yy,rr in poses:
                f.x=xx;f.y=yy;f.set_angle(rr)
                if violations(model,meta,ko,gap):continue
                legal+=1;g,e,n=metrics()
                if not guards(g,e,n):continue
                guarded+=1
                # Use transformed pads only for affected failed endpoints.
                # Near-chord obstacle score estimates lateral clearance, not copper.
                pos=positions(model);move={p[0]:p[2] for p in pad_geometry(raw,model) if p[0].split(':')[0]==ref}
                length=sum(abs(move.get(a,pa)[0]-move.get(b,pb)[0])+abs(move.get(a,pa)[1]-move.get(b,pb)[1]) for a,b,pa,pb in chords)
                prox=sum(max(0,2*MM-point_segment((xx,yy),pa,pb)) for a,b,pa,pb in chords if ref not in (a.split(':')[0],b.split(':')[0]))
                rank=(-ranks[i][0],-ranks[i][1],length+prox,elec.score(e,ie),sum(n.values()),ref,xx,yy,rr)
                candidates.append((rank,i,(xx,yy,rr)))
            f.x=x;f.y=y;f.set_angle(r)
        candidates.sort();chosen=[];seen=set()
        # At most one candidate per component for diverse exploration.
        for rank,i,pose in candidates:
            if i in seen:continue
            chosen.append((rank,i,pose));seen.add(i)
            if len(chosen)>=trials:break
        best=current;best_report=current_report;logs=[]
        required=successes(current_report['sequential'])
        required_ind=successes(current_report['independent'])
        order=current_report['routing_portfolio']['order']
        for rank,i,pose in chosen:
            restore(model,current);f=model.footprints[i];f.x,f.y=pose[:2];f.set_angle(pose[2])
            report=evaluate(raw,model,cfg,routing,demands,independent_only=True)
            # Re-run full routing at the retained order, retry budget failures.
            seq,first,attempts=passes(raw,model,cfg,routing,order,retry_budget)
            report['sequential']=seq;report['routing_portfolio']={'selected':'inherited_order','order':order,'retry_budget':retry_budget,'trials':[{'order':'inherited_order','before_retry':first['connected'],'after_retry':seq['connected'],'attempts':attempts}]}
            keep=required<=successes(seq) and required_ind<=successes(report['independent'])
            better=route_score(seq,priority)<route_score(best_report['sequential'],priority)
            logs.append({'ref':meta[i]['ref'],'pose_nm':pose,'coverage':seq['connected'],'score':route_score(seq,priority),'preserves_coverage':keep,'accepted_best':keep and better})
            if keep and better:best=snapshot(model);best_report=report
        changed=best!=current
        history.append({'round':roundno+1,'legal_poses':legal,'guarded_poses':guarded,'trials':logs,'accepted':changed})
        current=best;current_report=best_report
        if not changed:break
    restore(model,current);g,e,n=metrics()
    if violations(model,meta,ko,gap) or not guards(g,e,n) or current[len(meta):]!=initial[len(meta):]:raise RuntimeError('Final placement guards failed')
    changes=[{'id':m['id'],'ref':m['ref'],'layer':m['layer'],'before':{'x':initial[i][0]/MIL,'y':initial[i][1]/MIL,'rotation':(-initial[i][2])%360},'after':{'x':current[i][0]/MIL,'y':current[i][1]/MIL,'rotation':(-current[i][2])%360}} for i,m in enumerate(meta) if current[i]!=initial[i] and m['mobile']]
    return {'schema':'placement-proposal-v42','board_modified':False,'units':'mil','coordinate_frame':'native_y_up',
            'status':'improved' if route_score(current_report['sequential'],priority)<route_score(start['route_after']['sequential'],priority) else 'retained_start',
            'placement_changed_vs_v41':current!=base,'before':{'hpwl_mm':sum(inn.values())/MM},'start':{'hpwl_mm':sum(bn.values())/MM},'after':{'hpwl_mm':sum(n.values())/MM},
            'electrical_score':{'initial':elec.score(ie,ie),'start':elec.score(be,ie),'after':elec.score(e,ie)},
            'groups':[{'id':q[0],'initial_mm':a/MM,'start_mm':b/MM,'after_mm':c/MM} for q,a,b,c in zip(groups,ig,bg,g)],
            'electrical_metrics':elec.report(ie,be,e),'changes':changes,
            'route_initial':initial_report,'route_start':start_report,'route_after':current_report,
            'iterations':history,'runtime_seconds':time.perf_counter()-t0,
            'warnings':['Heuristic grid, partial routing; AGND plane excluded; no actual copper/DRC. No old routing vias added during placement.']}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('geometry','config','groups','electrical','routing'):p.add_argument(k,type=Path)
    p.add_argument('--start-proposal',required=True,type=Path);p.add_argument('--out',required=True,type=Path)
    p.add_argument('--rounds',type=int,default=2);p.add_argument('--trials',type=int,default=4);p.add_argument('--retry-budget',type=int,default=60000);p.add_argument('--portfolio-limit',type=int,default=4)
    a=p.parse_args();files=[a.geometry,a.config,a.groups,a.electrical,a.routing,a.start_proposal]
    if a.out.resolve() in [f.resolve() for f in files] or not(1<=a.rounds<=5 and 1<=a.trials<=12 and 1<=a.portfolio_limit<=4 and 1<=a.retry_budget<=200000):p.error('Invalid output or search budget')
    raw=[f.read_bytes() for f in files];data=list(map(json.loads,raw));sha=lambda b:hashlib.sha256(b).hexdigest()
    for k,b in zip(('geometry','config','groups','electrical','routing'),raw):
        if data[-1].get(k+'_sha256')!=sha(b):p.error('Start snapshot mismatch: '+k)
    o=refine(*data,rounds=a.rounds,trials=a.trials,retry_budget=a.retry_budget,portfolio_limit=a.portfolio_limit)
    o.update({k+'_sha256':sha(b) for k,b in zip(('geometry','config','groups','electrical','routing','start_proposal'),raw)})
    a.out.write_text(json.dumps(o,indent=2)+'\n')
    print(json.dumps({k:o[k] for k in ('status','placement_changed_vs_v41','after','electrical_score','iterations','runtime_seconds')}))
if __name__=='__main__':main()
