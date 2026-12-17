"""V4.5: rigid analog block placement with class-priority route validation.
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
from placement_blocks import extend_config, compile_blocks, block_poses

from optimize_placement_priority import pad_index, placement_score, guard_return, reroute

def candidates_for(model,meta,ko,gap,blocks,current,cp,values,guard,step):
    restore(model,current);candidates=[];legal=guarded=0;attempted=0;perblock={}
    for name,updates in block_poses(current,blocks,step):
        attempted+=1;counts=perblock.setdefault(name,[0,0,0,0]);counts[0]+=1
        for i,pose in updates:
            f=model.footprints[i];f.x,f.y=pose[:2];f.set_angle(pose[2])
        try:
            if violations(model,meta,ko,gap):continue
            legal+=1;counts[1]+=1;p,g,e,_=values()
            if not guard(g,e):continue
            guarded+=1;counts[2]+=1
            if p<cp:candidates.append((p,name,updates));counts[3]+=1
        finally:
            for i,_ in updates:
                f=model.footprints[i];f.x,f.y=current[i][:2];f.set_angle(current[i][2])
    candidates.sort()
    return candidates,legal,guarded,attempted,perblock

def refine(raw,cfg,groups_spec,electrical_spec,routing,classes,blocks_spec,start,*,rounds=4,trials=18,retry_budget=60000):
    t=time.perf_counter()
    model,meta,ko,gap,raw=build(raw,cfg);initial=snapshot(model)
    if raw['vias']:raise ValueError('Use clean snapshot without original vias')
    if violations(model,meta,ko,gap):raise ValueError('Invalid original geometry')
    blocks=compile_blocks(meta,blocks_spec);groups=compile_groups(raw,model,meta,groups_spec);elec=Electrical(raw,model,meta,electrical_spec)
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
        candidates,legal,guarded,attempted,perblock=candidates_for(model,meta,ko,gap,blocks,current,cp,values,guard,step)
        selected=[];counts={}
        for p,name,updates in candidates:
            if counts.get(name,0)>=max(3,trials//len(blocks)):continue
            selected.append((p,name,updates));counts[name]=counts.get(name,0)+1
            if len(selected)>=trials:break
        best=current;best_p=cp;best_m=cm;best_rep=current_report;logs=[]
        for p,name,updates in selected:
            restore(model,current)
            for i,pose in updates:
                f=model.footprints[i];f.x,f.y=pose[:2];f.set_angle(pose[2])
            moved={meta[i]['ref'] for i,_ in updates}
            seq,nredo=reroute(raw,model,cfg,routing,current_report,bynet,moved,retry_budget)
            m=metrics(seq,report,bynet)
            keep=successes(seq)==required
            ret=guard_return(m,bm)
            take=keep and ret and score(m)<score(best_m)
            logs.append({'block':name,'refs':sorted(moved),'updates':updates,'proxy_nm':p,'route_metrics':m,'rerouted_demands':nredo,'coverage_preserved':keep,'return_guard_ok':ret,'accepted_best':take})
            if take:
                best=snapshot(model);best_p=p;best_m=m;best_rep=copy.deepcopy(current_report);best_rep['sequential']=seq
        history.append({'round':rnd+1,'attempted':attempted,'by_block':perblock,'legal':legal,'electrically_guarded':guarded,'proxy_improvements':len(candidates),'trials':logs,'accepted':best!=current})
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
    return {'schema':'placement-proposal-v45','board_modified':False,'units':'mil','coordinate_frame':'native_y_up','status':'improved' if current!=base else 'retained_start','changes':changes,
            'changed_vs_start':[m['ref'] for i,m in enumerate(meta) if current[i]!=base[i]],
            'before':{'hpwl_mm':sum(inn.values())/MM},'start':{'hpwl_mm':sum(bn.values())/MM},'after':{'hpwl_mm':sum(n.values())/MM},
            'placement_class_mm':{label:dict(zip(CLASSES,[x/MM for x in v])) for label,v in [('initial',ip),('start',bp),('after',p)]},
            'route_class_metrics':{'start':bm,'after':cm},
            'electrical_metrics':elec.report(ie,be,e),'groups':[{'id':q[0],'initial_mm':a/MM,'start_mm':b/MM,'after_mm':c/MM} for q,a,b,c in zip(groups,ig,bg,g)],
            'route_initial':start['route_initial'],'route_start':report,'route_after':final,'iterations':history,'runtime_seconds':time.perf_counter()-t,
            'warnings':['Fixed MST chord proxy, not routed length. Local non-exhaustive search. AGND excluded; bottom/via guards do not verify plane continuity. No EasyEDA writes or DRC.']}

def initial_placement(raw,cfg,groups_spec,electrical_spec,routing,classes,blocks_spec,*,rounds=4):
    """Standalone placement before routing; no old routes or vias required."""
    t=time.perf_counter();model,meta,ko,gap,raw=build(raw,cfg);initial=snapshot(model)
    if raw['vias'] or violations(model,meta,ko,gap):raise ValueError('Use legal clean snapshot without original vias')
    blocks=compile_blocks(meta,blocks_spec);groups=compile_groups(raw,model,meta,groups_spec);elec=Electrical(raw,model,meta,electrical_spec)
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
        options,legal,guarded,attempted,perblock=candidates_for(model,meta,ko,gap,blocks,current,cp,values,guard,step)
        history.append({'round':rnd+1,'attempted':attempted,'by_block':perblock,'legal':legal,'electrically_guarded':guarded,'proxy_improvements':len(options)})
        if not options:break
        p,name,updates=options[0]
        history[-1]['selected_block']=name
        for i,pose in updates:
            f=model.footprints[i];f.x,f.y=pose[:2];f.set_angle(pose[2])
        current=snapshot(model);cp=p
    p,g,e,n=values()
    if p!=cp or not guard(g,e) or violations(model,meta,ko,gap):raise RuntimeError('Final placement guard failed')
    changes=[{'id':m['id'],'ref':m['ref'],'layer':m['layer'],'before':{'x':initial[i][0]/MIL,'y':initial[i][1]/MIL,'rotation':(-initial[i][2])%360},'after':{'x':current[i][0]/MIL,'y':current[i][1]/MIL,'rotation':(-current[i][2])%360}} for i,m in enumerate(meta) if current[i]!=initial[i]]
    return {'schema':'placement-block-preview-v45','board_modified':False,'units':'mil','coordinate_frame':'native_y_up','status':'improved' if current!=initial else 'retained_start','changes':changes,
            'placement_class_mm':{label:dict(zip(CLASSES,[x/MM for x in v])) for label,v in [('initial',ip),('after',p)]},
            'reference_demands':demands,'electrical_metrics':elec.report(ie,ie,e),'iterations':history,'runtime_seconds':time.perf_counter()-t,
            'warnings':['Placement-only fixed MST chord proxy; routing and return guard not evaluated. Do not apply before route and DRC validation.']}

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    for k in ('geometry','config','groups','electrical','routing','classes','blocks'):ap.add_argument(k,type=Path)
    ap.add_argument('proposal',type=Path,nargs='?');ap.add_argument('--placement-only',action='store_true')
    ap.add_argument('--expanded-config',required=True,type=Path);ap.add_argument('--out',required=True,type=Path);ap.add_argument('--rounds',type=int,default=4);ap.add_argument('--trials',type=int,default=18);ap.add_argument('--retry-budget',type=int,default=60000)
    a=ap.parse_args();files=[getattr(a,k) for k in ('geometry','config','groups','electrical','routing','classes','blocks')]
    if a.placement_only == bool(a.proposal):ap.error('Provide proposal, or --placement-only without proposal')
    if a.proposal:files.append(a.proposal)
    if a.out.resolve()==a.expanded_config.resolve() or any(x.resolve() in [f.resolve() for f in files] for x in (a.out,a.expanded_config)) or not(1<=a.rounds<=10 and 1<=a.trials<=100 and 15000<=a.retry_budget<=200000):ap.error('Invalid output or search bounds')
    bs=[f.read_bytes() for f in files];data=list(map(json.loads,bs));sha=lambda b:hashlib.sha256(b).hexdigest()
    original_cfg_hash=sha(bs[1]);data[1]=extend_config(data[1],data[6]);expanded=(json.dumps(data[1],indent=2)+'\n').encode()
    if not a.placement_only:
        for k,b in zip(('geometry','config','groups','electrical','routing','classes'),bs):
            if data[-1].get(k+'_sha256')!=sha(b):ap.error('Start snapshot mismatch: '+k)
    a.expanded_config.write_bytes(expanded);bs[1]=expanded
    if a.placement_only:
        o=initial_placement(*data,rounds=a.rounds)
        o.update({k+'_sha256':sha(b) for k,b in zip(('geometry','config','groups','electrical','routing','classes','blocks'),bs)})
        o['baseline_config_sha256']=original_cfg_hash
        a.out.write_text(json.dumps(o,indent=2)+'\n')
        print(json.dumps({k:o[k] for k in ('status','placement_class_mm','runtime_seconds')},indent=2));return
    o=refine(*data,rounds=a.rounds,trials=a.trials,retry_budget=a.retry_budget)
    o['baseline_config_sha256']=original_cfg_hash
    o.update({k+'_sha256':sha(b) for k,b in zip(('geometry','config','groups','electrical','routing','classes','blocks','start_proposal'),bs)})
    a.out.write_text(json.dumps(o,indent=2)+'\n')
    print(json.dumps({k:o[k] for k in ('status','changed_vs_start','placement_class_mm','route_class_metrics','runtime_seconds')},indent=2))
if __name__=='__main__':main()
