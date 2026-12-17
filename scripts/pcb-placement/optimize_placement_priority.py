"""V4.4: prioritize analog, logic, power at pad-level placement search.
Validate finalist moves with selective rerouting and return-path proxies.
Read-only, starting from a validated proposal on an unrouted snapshot.
"""
import argparse, copy, hashlib, itertools, json, time
from pathlib import Path
from optimize import build, snapshot, restore, violations, MM, MIL
from optimize_groups import compile_groups, distances, positions, net_values, load_start
from electrical import Electrical
from routing import Grid, evaluate, pad_geometry, mst_edges
from routing_iterative import passes, successes, key
from optimize_quality import CLASSES, classify, metrics, score

def pad_index(raw):
    return {f"{c['d']}:{p['n']}:{j}":(i,j) for i,c in enumerate(raw['comps']) for j,p in enumerate(c['pads'])}

def placement_score(pos, demands, ids, bynet):
    """Fixed reference MST chord sum (integer nm); no plane nets, no weights."""
    totals=dict.fromkeys(CLASSES,0)
    for n,a,b in demands:
        x,y=pos[ids[a]],pos[ids[b]]
        totals[bynet[n]]+=abs(x[0]-y[0])+abs(x[1]-y[1])
    return tuple(totals[c] for c in CLASSES)

def guard_return(candidate, base):
    return all(candidate[c]['bottom_mm']<=base[c]['bottom_mm'] and
               candidate[c]['layer_transition_locations']<=base[c]['layer_transition_locations'] for c in CLASSES)

def reroute(raw,model,cfg,routing,report,bynet,moved_refs,retry_budget):
    """Keep unaffected valid routes, reroute incident/obstructed demands only."""
    grid=Grid(raw,model,cfg,routing)
    order=sorted(map(tuple,report['reference_demands']),key=lambda k:(CLASSES.index(bynet[k[0]]),k))
    old={key(r):r for r in report['sequential']['links']}
    records=[];redo=set()
    for k in order:
        r=old[k];n,a,b=k
        if r['status']!='ok':
            records.append(r);continue
        path=r['path_grid']
        valid=(a.split(':')[0] not in moved_refs and b.split(':')[0] not in moved_refs and
               path[0] in grid.padcells[a] and path[-1] in grid.padcells[b] and
               all(grid.free(p//grid.n,p%grid.n,n,True) for p in path) and
               all(p//grid.n==q//grid.n or grid.via(p%grid.n,n,True) for p,q in zip(path,path[1:])) and
               all(r.get(f)==v for f,v in grid.details(path,n).items()))
        if valid:
            grid.mark(path,n);records.append(r)
        else:
            redo.add(k)
    # passes replays all surviving paths first, then reroutes the missing paths
    # in class order at the retry budget. Other failures are not retried.
    records.extend({'net':n,'a':a,'b':b,'status':'budget'} for n,a,b in order if (n,a,b) in redo)
    seq,_,_=passes(raw,model,cfg,routing,order,retry_budget,records,retry_keys=redo)
    return seq,len(redo)

def candidates_for(model,meta,ko,gap,groups,current,cp,values,guard,step,*,local_refs=None):
    mobile=[i for i,m in enumerate(meta) if m["mobile"] and (local_refs is None or m["ref"] in local_refs)]
    restore(model,current);candidates=[];legal=guarded=0
    def consider(updates):
        nonlocal legal,guarded
        for i,pose in updates:
            f=model.footprints[i];f.x,f.y=pose[:2];f.set_angle(pose[2])
        try:
            if violations(model,meta,ko,gap):return
            legal+=1;p,g,e,_=values()
            if not guard(g,e):return
            guarded+=1
            if p<cp:candidates.append((p,tuple(updates)))
        finally:
            for i,_ in updates:
                f=model.footprints[i];f.x,f.y=current[i][:2];f.set_angle(current[i][2])
    # Evaluate every permitted mobile component, orthogonal rotations
    # and local translations, then paired rotations/small translations.
    for i in mobile:
        x,y,r=current[i]
        offsets=[(0,0)]+[(d*step,0) for d in (-4,-2,-1,1,2,4)]+[(0,d*step) for d in (-4,-2,-1,1,2,4)]
        for dx,dy in offsets:
            for angle in (0,-90,-180,-270):
                pose=(x+dx,y+dy,angle)
                if pose!=current[i]:consider([(i,pose)])
    pairs=sorted({tuple(sorted(x)) for _,ix,_ in groups for x in itertools.combinations(ix,2) if all(i in mobile for i in x)})
    for i,j in pairs:
        a,b=current[i],current[j]
        for r,s in itertools.product((0,-90,-180,-270),repeat=2):
            consider([(i,(*a[:2],r)),(j,(*b[:2],s))])
        for dx,dy in ((step,0),(-step,0),(0,step),(0,-step)):
            consider([(i,(a[0]+dx,a[1]+dy,a[2])),(j,(b[0]+dx,b[1]+dy,b[2]))])
    candidates.sort()
    return candidates,legal,guarded

def refine(raw,cfg,groups_spec,electrical_spec,routing,classes,start,*,rounds=4,trials=18,retry_budget=60000):
    t=time.perf_counter()
    model,meta,ko,gap,raw=build(raw,cfg);initial=snapshot(model)
    if raw['vias']:raise ValueError('Use clean snapshot without original vias')
    if violations(model,meta,ko,gap):raise ValueError('Invalid original geometry')
    groups=compile_groups(raw,model,meta,groups_spec);elec=Electrical(raw,model,meta,electrical_spec)
    ids=pad_index(raw);report=start['route_after'];bynet=classify(classes,raw,report)
    demands=report['reference_demands']
    def values():
        p=positions(model)
        return placement_score(p,demands,ids,bynet),distances(groups,p),elec.values(p.__getitem__),net_values(model,p)
    ip,ig,ie,inn=values()
    load_start(model,meta,start,initial);base=snapshot(model)
    if violations(model,meta,ko,gap):raise ValueError('Invalid starting placement')
    bp,bg,be,bn=values()
    # Preserve geometric electrical constraints but intentionally drop total
    # and per-net HPWL caps: those could prevent an analog gain for a longer
    # digital or supply trace. Group and electrical proxies remain hard guards.
    def guard(g,e):return all(a<=b for a,b in zip(g,bg)) and all(a<=b for a,b in zip(e,be))
    # Validate the baseline path set against the exact starting pose.
    seq,_,_=passes(raw,model,cfg,routing,demands,retry_budget,report['sequential']['links'],retry_keys=set())
    if successes(seq)!=successes(report['sequential']):raise ValueError('Baseline route mismatch')
    bm=metrics(seq,report,bynet);required=successes(seq)
    current=base;cp=bp;cm=bm;current_report=copy.deepcopy(report);current_report['sequential']=seq
    step=round(groups_spec.get('step_mm',.1)*MM)
    if not 0<step<=MM:raise ValueError('Invalid step')
    history=[]
    for rnd in range(rounds):
        candidates,legal,guarded=candidates_for(model,meta,ko,gap,groups,current,cp,values,guard,step)
        selected=[];counts={}
        for p,updates in candidates:
            members=tuple(i for i,_ in updates)
            if counts.get(members,0)>=2:continue
            selected.append((p,updates));counts[members]=counts.get(members,0)+1
            if len(selected)>=trials:break
        best=current;best_p=cp;best_m=cm;best_rep=current_report;logs=[]
        for p,updates in selected:
            restore(model,current)
            for i,pose in updates:
                f=model.footprints[i];f.x,f.y=pose[:2];f.set_angle(pose[2])
            moved={meta[i]['ref'] for i,_ in updates}
            seq,nredo=reroute(raw,model,cfg,routing,current_report,bynet,moved,retry_budget)
            m=metrics(seq,report,bynet)
            keep=successes(seq)==required
            ret=guard_return(m,bm)
            take=keep and ret and score(m)<score(best_m)
            logs.append({'refs':sorted(moved),'updates':updates,'proxy_nm':p,'route_metrics':m,'rerouted_demands':nredo,'coverage_preserved':keep,'return_guard_ok':ret,'accepted_best':take})
            if take:
                best=snapshot(model);best_p=p;best_m=m;best_rep=copy.deepcopy(current_report);best_rep['sequential']=seq
        history.append({'round':rnd+1,'legal':legal,'electrically_guarded':guarded,'proxy_improvements':len(candidates),'trials':logs,'accepted':best!=current})
        print(f"Round {rnd+1}: {legal} legal, {guarded} guarded, {len(candidates)} shorter proxies, {len(logs)} routed, accepted={best!=current}",flush=True)
        if best==current:break
        current,cp,cm,current_report=best,best_p,best_m,best_rep
    restore(model,current);p,g,e,n=values()
    if violations(model,meta,ko,gap) or not guard(g,e) or p!=cp or p>bp or current[len(meta):]!=initial[len(meta):]:raise RuntimeError('Final placement validation failed')
    # Recompute independent route and metadata, revalidate every kept route.
    final=evaluate(raw,model,cfg,routing,demands,independent_only=True)
    final['sequential'],_,_=passes(raw,model,cfg,routing,demands,retry_budget,current_report['sequential']['links'],retry_keys=set())
    if successes(final['sequential'])!=required or metrics(final['sequential'],final,bynet)!=cm or not guard_return(cm,bm):raise RuntimeError('Final route validation failed')
    if not successes(report['independent'])<=successes(final['independent']):raise RuntimeError('Independent routing coverage regressed; no proposal written')
    final['routing_portfolio']={'selected':'local_class_priority','order':demands,'retry_budget':retry_budget}
    changes=[{'id':m['id'],'ref':m['ref'],'layer':m['layer'],'before':{'x':initial[i][0]/MIL,'y':initial[i][1]/MIL,'rotation':(-initial[i][2])%360},'after':{'x':current[i][0]/MIL,'y':current[i][1]/MIL,'rotation':(-current[i][2])%360}} for i,m in enumerate(meta) if current[i]!=initial[i]]
    return {'schema':'placement-proposal-v44','board_modified':False,'units':'mil','coordinate_frame':'native_y_up','status':'improved' if current!=base else 'retained_start','changes':changes,
            'changed_vs_start':[m['ref'] for i,m in enumerate(meta) if current[i]!=base[i]],
            'before':{'hpwl_mm':sum(inn.values())/MM},'start':{'hpwl_mm':sum(bn.values())/MM},'after':{'hpwl_mm':sum(n.values())/MM},
            'placement_class_mm':{label:dict(zip(CLASSES,[x/MM for x in v])) for label,v in [('initial',ip),('start',bp),('after',p)]},
            'route_class_metrics':{'start':bm,'after':cm},
            'electrical_metrics':elec.report(ie,be,e),'groups':[{'id':q[0],'initial_mm':a/MM,'start_mm':b/MM,'after_mm':c/MM} for q,a,b,c in zip(groups,ig,bg,g)],
            'route_initial':start['route_initial'],'route_start':report,'route_after':final,'iterations':history,'runtime_seconds':time.perf_counter()-t,
            'warnings':['Fixed MST chord proxy, not routed length. Local non-exhaustive search. AGND excluded; bottom/via guards do not verify plane continuity. No EasyEDA writes or DRC.']}

def initial_placement(raw,cfg,groups_spec,electrical_spec,routing,classes,*,rounds=4):
    """Standalone placement before routing; no old routes or vias required."""
    t=time.perf_counter();model,meta,ko,gap,raw=build(raw,cfg);initial=snapshot(model)
    if raw['vias'] or violations(model,meta,ko,gap):raise ValueError('Use legal clean snapshot without original vias')
    groups=compile_groups(raw,model,meta,groups_spec);elec=Electrical(raw,model,meta,electrical_spec)
    ids=pad_index(raw);by={}
    for pad in pad_geometry(raw,model):
        if pad[1] and pad[1] not in routing['plane_nets']:by.setdefault(pad[1],[]).append(pad)
    demands=[(n,a[0],b[0]) for n,pads in sorted(by.items()) for a,b in mst_edges(pads)]
    bynet=classify(classes,raw,{'excluded_plane_nets':routing['plane_nets'],'reference_demands':demands})
    def values():
        p=positions(model)
        return placement_score(p,demands,ids,bynet),distances(groups,p),elec.values(p.__getitem__),net_values(model,p)
    ip,ig,ie,inn=values()
    def guard(g,e):return all(a<=b for a,b in zip(g,ig)) and all(a<=b for a,b in zip(e,ie))
    current=initial;cp=ip;history=[];step=round(groups_spec.get('step_mm',.1)*MM)
    if not 0<step<=MM:raise ValueError('Invalid step')
    for rnd in range(rounds):
        options,legal,guarded=candidates_for(model,meta,ko,gap,groups,current,cp,values,guard,step)
        history.append({'round':rnd+1,'legal':legal,'electrically_guarded':guarded,'proxy_improvements':len(options)})
        if not options:break
        p,updates=options[0]
        for i,pose in updates:
            f=model.footprints[i];f.x,f.y=pose[:2];f.set_angle(pose[2])
        current=snapshot(model);cp=p
    p,g,e,n=values()
    if p!=cp or not guard(g,e) or violations(model,meta,ko,gap):raise RuntimeError('Final placement guard failed')
    changes=[{'id':m['id'],'ref':m['ref'],'layer':m['layer'],'before':{'x':initial[i][0]/MIL,'y':initial[i][1]/MIL,'rotation':(-initial[i][2])%360},'after':{'x':current[i][0]/MIL,'y':current[i][1]/MIL,'rotation':(-current[i][2])%360}} for i,m in enumerate(meta) if current[i]!=initial[i]]
    return {'schema':'placement-priority-preview-v44','board_modified':False,'units':'mil','coordinate_frame':'native_y_up','status':'improved' if current!=initial else 'retained_start','changes':changes,
            'placement_class_mm':{label:dict(zip(CLASSES,[x/MM for x in v])) for label,v in [('initial',ip),('after',p)]},
            'reference_demands':demands,'electrical_metrics':elec.report(ie,ie,e),'iterations':history,'runtime_seconds':time.perf_counter()-t,
            'warnings':['Placement-only fixed MST chord proxy; routing and return guard not evaluated. Do not apply before route and DRC validation.']}

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    for k in ('geometry','config','groups','electrical','routing','classes'):ap.add_argument(k,type=Path)
    ap.add_argument('proposal',type=Path,nargs='?');ap.add_argument('--placement-only',action='store_true')
    ap.add_argument('--out',required=True,type=Path);ap.add_argument('--rounds',type=int,default=4);ap.add_argument('--trials',type=int,default=18);ap.add_argument('--retry-budget',type=int,default=60000)
    a=ap.parse_args();files=[getattr(a,k) for k in ('geometry','config','groups','electrical','routing','classes')]
    if a.placement_only == bool(a.proposal):ap.error('Provide proposal, or --placement-only without proposal')
    if a.proposal:files.append(a.proposal)
    if a.out.resolve() in [f.resolve() for f in files] or not(1<=a.rounds<=10 and 1<=a.trials<=100 and 15000<=a.retry_budget<=200000):ap.error('Invalid output or search bounds')
    bs=[f.read_bytes() for f in files];data=list(map(json.loads,bs));sha=lambda b:hashlib.sha256(b).hexdigest()
    if a.placement_only:
        o=initial_placement(*data,rounds=a.rounds)
        o.update({k+'_sha256':sha(b) for k,b in zip(('geometry','config','groups','electrical','routing','classes'),bs)})
        a.out.write_text(json.dumps(o,indent=2)+'\n')
        print(json.dumps({k:o[k] for k in ('status','placement_class_mm','runtime_seconds')},indent=2));return
    for k,b in zip(('geometry','config','groups','electrical','routing'),bs):
        if data[-1].get(k+'_sha256')!=sha(b):ap.error('Start snapshot mismatch: '+k)
    o=refine(*data,rounds=a.rounds,trials=a.trials,retry_budget=a.retry_budget)
    o.update({k+'_sha256':sha(b) for k,b in zip(('geometry','config','groups','electrical','routing','classes','start_proposal'),bs)})
    a.out.write_text(json.dumps(o,indent=2)+'\n')
    print(json.dumps({k:o[k] for k in ('status','changed_vs_start','placement_class_mm','route_class_metrics','runtime_seconds')},indent=2))
if __name__=='__main__':main()
