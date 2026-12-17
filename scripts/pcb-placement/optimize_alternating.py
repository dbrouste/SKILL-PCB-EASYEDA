"""V4.6: alternate rigid blocks and local passive placement to bounded convergence.

Uses V4.4/V4.5 candidate generators, lexicographic route score, exact preserved
coverage, independent routing and monotone electrical/return proxies per phase.
No board edits. Uses a validated V4.5+ proposal and its expanded configuration.
"""
import argparse,copy,hashlib,json,time
from pathlib import Path
from optimize import build,snapshot,restore,violations,MM,MIL
from optimize_groups import compile_groups,distances,positions,net_values,load_start
from electrical import Electrical
from routing import evaluate
from routing_iterative import passes,successes
from optimize_quality import CLASSES,classify,metrics,score
from optimize_placement_priority import (pad_index,placement_score,guard_return,reroute,
                                         candidates_for as local_candidates)
from optimize_block_priority import candidates_for as block_candidates
from placement_blocks import compile_blocks
from parallel_passives import protected_pairs,preserves_rigid_pair

def select_diverse(candidates,limit,quota):
    """Candidates (proxy, group key, updates) already sorted by proxy."""
    selected=[];counts={}
    for p,k,u in candidates:
        if counts.get(k,0)>=quota:continue
        selected.append((p,k,u));counts[k]=counts.get(k,0)+1
        if len(selected)>=limit:break
    return selected

def advance_search(level,step_count,cycle_gain):
    """Return next step index; None means both phases stalled at finest scale."""
    if cycle_gain:return 0
    return level+1 if level+1<step_count else None

def refine(raw,cfg,groups_spec,electrical_spec,routing,classes,blocks_spec,start,*,
           cycles=6,block_trials=24,local_trials=24,retry_budget=60000,fine=True,start_fine=False):
    t=time.perf_counter()
    model,meta,ko,gap,raw=build(raw,cfg);initial=snapshot(model)
    if raw['vias'] or violations(model,meta,ko,gap):raise ValueError('Require legal clean snapshot without old vias')
    blocks=compile_blocks(meta,blocks_spec);groups=compile_groups(raw,model,meta,groups_spec);elec=Electrical(raw,model,meta,electrical_spec)
    local_refs=set(cfg['movable_refs'])-set(blocks_spec['additional_movable_refs'])
    ids=pad_index(raw);report=start['route_after'];bynet=classify(classes,raw,report);demands=report['reference_demands']
    def values():
        p=positions(model)
        return placement_score(p,demands,ids,bynet),distances(groups,p),elec.values(p.__getitem__),net_values(model,p)
    ip,ig,ie,inn=values()
    load_start(model,meta,start,initial);base=snapshot(model)
    if violations(model,meta,ko,gap):raise ValueError('Invalid starting placement')
    protected=protected_pairs(meta,start)
    blocks += [("parallel:"+meta[i]["ref"]+":"+meta[j]["ref"],i,(i,j)) for i,j,_ in protected]
    local_refs -= {meta[i]["ref"] for pair in protected for i in pair[:2]}
    bp,bg,be,bn=values()
    seq,_,_=passes(raw,model,cfg,routing,demands,retry_budget,report['sequential']['links'],retry_keys=set())
    if successes(seq)!=successes(report['sequential']):raise ValueError('Baseline route mismatch')
    bm=metrics(seq,report,bynet);required=successes(seq)
    current=base;cp=bp;cm=bm;cg=bg;ce=be;current_report=copy.deepcopy(report);current_report['sequential']=seq
    independent_required=successes(report['independent'])
    coarse=round(groups_spec.get('step_mm',.1)*MM)
    if not 0<coarse<=MM:raise ValueError('Invalid step')
    steps=[coarse]+([max(1,coarse//2)] if fine and coarse>1 else [])
    if start_fine and len(steps)<2:raise ValueError('Fine start requires a smaller step')
    level=1 if start_fine else 0;history=[];stop_reason='cycle_budget'
    for cycle in range(1,cycles+1):
        step=steps[level];cycle_gain=False
        for phase in ('block','local'):
            restore(model,current)
            def guard(g,e):return all(a<=b for a,b in zip(g,cg)) and all(a<=b for a,b in zip(e,ce)) and all(preserves_rigid_pair(current,snapshot(model),pair) for pair in protected)
            if phase=='block':
                options,legal,guarded,attempted,perblock=block_candidates(model,meta,ko,gap,blocks,current,cp,values,guard,step)
                selected=select_diverse(options,block_trials,max(3,block_trials//len(blocks)))
            else:
                options,legal,guarded=local_candidates(model,meta,ko,gap,groups,current,cp,values,guard,step,local_refs=local_refs)
                attempted=None;perblock=None
                selected=select_diverse([(p,tuple(i for i,_ in u),u) for p,u in options],local_trials,2)
            best=current;best_p=cp;best_m=cm;best_rep=current_report;best_g=cg;best_e=ce;logs=[]
            for p,k,updates in selected:
                restore(model,current)
                for i,pose in updates:
                    f=model.footprints[i];f.x,f.y=pose[:2];f.set_angle(pose[2])
                moved={meta[i]['ref'] for i,_ in updates}
                sr,nredo=reroute(raw,model,cfg,routing,current_report,bynet,moved,retry_budget)
                m=metrics(sr,report,bynet);keep=successes(sr)==required;ret=guard_return(m,cm)
                take=keep and ret and score(m)<score(best_m)
                ind_ok=None
                if take:
                    ind=evaluate(raw,model,cfg,routing,demands,independent_only=True)
                    ind_ok=independent_required<=successes(ind['independent'])
                    take=ind_ok
                logs.append({'candidate':k,'refs':sorted(moved),'updates':updates,'proxy_nm':p,'route_metrics':m,'rerouted_demands':nredo,
                             'coverage_preserved':keep,'return_guard_ok':ret,'independent_guard_ok':ind_ok,'accepted_best':take})
                if take:
                    best=snapshot(model);best_p=p;best_m=m;best_rep=ind;best_rep['sequential']=sr
                    _,best_g,best_e,_=values()
            changed=best!=current
            history.append({'cycle':cycle,'phase':phase,'step_mm':step/MM,'attempted':attempted,'by_block':perblock,
                            'legal':legal,'electrically_guarded':guarded,'proxy_improvements':len(options),'trials':logs,
                            'accepted':changed,'score_before':score(cm),'score_after':score(best_m),
                            'metrics_before':cm,'metrics_after':best_m})
            print(f'Cycle {cycle} {phase} step={step/MM:g}: {len(options)} proxy gains, {len(logs)} routed, accepted={changed}, analog={best_m["analog"]["length_mm"]:.3f} mm',flush=True)
            if changed:
                current,cp,cm,cg,ce,current_report=best,best_p,best_m,best_g,best_e,best_rep
                independent_required=successes(best_rep['independent'])
                cycle_gain=True
        # Both phases are tested even if the first stalls. A fine-scale gain
        # reopens coarse search, so local convergence tests both scales.
        next_level=advance_search(level,len(steps),cycle_gain)
        if next_level is None:
            stop_reason='no_gain_both_phases';break
        level=next_level
    restore(model,current);p,g,e,n=values()
    if violations(model,meta,ko,gap) or any(a>b for a,b in zip(g,bg)) or any(a>b for a,b in zip(e,be)) or p!=cp or p>bp or current[len(meta):]!=initial[len(meta):]:
        raise RuntimeError('Final placement validation failed')
    final=evaluate(raw,model,cfg,routing,demands,independent_only=True)
    final['sequential'],_,_=passes(raw,model,cfg,routing,demands,retry_budget,current_report['sequential']['links'],retry_keys=set())
    if successes(final['sequential'])!=required or metrics(final['sequential'],final,bynet)!=cm or not guard_return(cm,bm) or not independent_required<=successes(final['independent']):
        raise RuntimeError('Final route validation failed')
    final['routing_portfolio']={'selected':'alternating_class_priority','order':demands,'retry_budget':retry_budget}
    changes=[{'id':m['id'],'ref':m['ref'],'layer':m['layer'],'before':{'x':initial[i][0]/MIL,'y':initial[i][1]/MIL,'rotation':(-initial[i][2])%360},'after':{'x':current[i][0]/MIL,'y':current[i][1]/MIL,'rotation':(-current[i][2])%360}} for i,m in enumerate(meta) if current[i]!=initial[i]]
    return {'schema':'placement-proposal-v46','board_modified':False,'units':'mil','coordinate_frame':'native_y_up',
            'status':'improved' if current!=base else 'retained_start','stop_reason':stop_reason,'cycles_completed':history[-1]['cycle'],
            'changes':changes,'changed_vs_start':[m['ref'] for i,m in enumerate(meta) if current[i]!=base[i]],
            'before':{'hpwl_mm':sum(inn.values())/MM},'start':{'hpwl_mm':sum(bn.values())/MM},'after':{'hpwl_mm':sum(n.values())/MM},
            'placement_class_mm':{label:dict(zip(CLASSES,[x/MM for x in v])) for label,v in [('initial',ip),('start',bp),('after',p)]},
            'route_class_metrics':{'start':bm,'after':cm},'electrical_metrics':elec.report(ie,be,e),
            'groups':[{'id':q[0],'initial_mm':a/MM,'start_mm':b/MM,'after_mm':c/MM} for q,a,b,c in zip(groups,ig,bg,g)],
            'route_initial':start['route_initial'],'route_start':report,'route_after':final,'iterations':history,'runtime_seconds':time.perf_counter()-t,
            'parallel_blocks':copy.deepcopy(start.get('parallel_blocks',[])),
            'warnings':['Bounded local search, not a global optimum. Fixed MST chord proxy. AGND excluded; no actual plane continuity or DRC.']}

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    names=('geometry','config','groups','electrical','routing','classes','blocks','proposal')
    for k in names:ap.add_argument(k,type=Path)
    ap.add_argument('--out',required=True,type=Path);ap.add_argument('--cycles',type=int,default=6)
    ap.add_argument('--block-trials',type=int,default=24);ap.add_argument('--local-trials',type=int,default=24)
    ap.add_argument('--retry-budget',type=int,default=60000);ap.add_argument('--no-fine',action='store_true');ap.add_argument('--start-fine',action='store_true')
    a=ap.parse_args();files=[getattr(a,k) for k in names]
    if a.out.resolve() in [f.resolve() for f in files] or not(1<=a.cycles<=30 and 1<=a.block_trials<=100 and 1<=a.local_trials<=100 and 15000<=a.retry_budget<=200000):
        ap.error('Invalid output or search bounds')
    bs=[f.read_bytes() for f in files];data=list(map(json.loads,bs));sha=lambda b:hashlib.sha256(b).hexdigest()
    for k,b in zip(names[:-1],bs):
        if data[-1].get(k+'_sha256')!=sha(b):ap.error('Start snapshot mismatch: '+k)
    o=refine(*data,cycles=a.cycles,block_trials=a.block_trials,local_trials=a.local_trials,retry_budget=a.retry_budget,fine=not a.no_fine,start_fine=a.start_fine)
    o.update({k+'_sha256':sha(b) for k,b in zip((*names[:-1],'start_proposal'),bs)})
    a.out.write_text(json.dumps(o,indent=2)+'\n')
    print(json.dumps({k:o[k] for k in ('status','stop_reason','cycles_completed','changed_vs_start','placement_class_mm','route_class_metrics','runtime_seconds')},indent=2))
if __name__=='__main__':main()
