"""Targeted multi-order recovery of a failed grid demand without board edits.

Rips up only blocking logic routes (and optionally related SD routes), freezes
every other path, tries deterministic order/cost variants, and retains only
solutions preserving all previous successes and all frozen route geometry.
"""
import argparse,copy,hashlib,itertools,json,random,time
from pathlib import Path
from optimize import build,snapshot,violations
from optimize_groups import load_start
from routing import Grid
from routing_iterative import key,successes,passes
from optimize_quality import classify,metrics,score
from optimize_placement_priority import guard_return

def blockers_for(raw,model,cfg,spec,seq,target,budget):
    grid=Grid(raw,model,cfg,spec);grid.max_expansions=budget
    pads={x[0]:x for x in grid.pads};n,a,b=target
    path,status=grid.search(pads[a],pads[b],n,False)
    if path is None:return [],status
    grid.mark(path,n);hits=[]
    for r in seq['links']:
        if r['status']!='ok' or r['net']==n:continue
        p=r['path_grid'];net=r['net']
        count=sum(not grid.free(z//grid.n,z%grid.n,net,True) for z in p)
        count+=sum(not grid.via(x%grid.n,net,True) for x,y in zip(p,p[1:]) if x//grid.n!=y//grid.n)
        if count:hits.append((count,key(r)))
    return sorted(hits,key=lambda h:(-h[0],h[1])),'ok'

def orders(keys,target,max_orders,seed=42):
    keys=tuple(dict.fromkeys(keys));seen=set()
    def distinct(o):
        o=tuple(o)
        if o in seen:return None
        seen.add(o);return o
    others=tuple(k for k in keys if k!=target)
    preferred=[(target,*others),(*others,target),(target,*reversed(others)),(*reversed(others),target)]
    for order in preferred:
        o=distinct(order)
        if o:yield o
        if len(seen)>=max_orders:return
    if len(keys)<=6:
        for order in itertools.permutations(keys):
            o=distinct(order)
            if o:yield o
            if len(seen)>=max_orders:return
    else:
        rng=random.Random(seed)
        for _ in range(max_orders*3):
            order=list(keys);rng.shuffle(order);o=distinct(order)
            if o:yield o
            if len(seen)>=max_orders:return

def repair(raw,model,cfg,spec,classes,report,net='SD-DAT1',budget=60000,max_trials=160):
    reference=[tuple(d) for d in report['reference_demands']];base=report['sequential']
    required=successes(base);bynet=classify(classes,raw,report)
    failed=[key(r) for r in base['links'] if r['status']!='ok' and r['net']==net]
    if len(failed)!=1:raise ValueError('Expected exactly one unresolved demand for the requested net')
    target=failed[0]
    if bynet[net]!='logic':raise ValueError('Target must be classified logic')
    base_metrics=metrics(base,report,bynet);records={key(r):r for r in base['links']}
    # Replay all retained paths once; inputs cannot be silently repaired.
    checked,_,_=passes(raw,model,cfg,spec,reference,budget,base['links'],retry_keys=set())
    if successes(checked)!=required:raise ValueError('Invalid baseline')
    hits,independent_status=blockers_for(raw,model,cfg,spec,base,target,budget)
    direct=[k for _,k in hits if bynet[k[0]]=='logic']
    # local neighborhood starts from the actual blocker set, and may expand
    # to the other SD data/CMD/CLK routes; analog/power never ripped up.
    related=[k for k in reference if k in required and bynet[k[0]]=='logic' and k[0].startswith('SD-')]
    subsets=[('target_only',[target]),('blockers',[target,*direct])]
    subsets.append(('blockers_plus_target_net',[target,*direct,*[k for k in related if k[0]==net]]))
    subsets.append(('sd_data_group',[target,*related]))
    unique=[];seen=set()
    for label,ks in subsets:
        kset=frozenset(ks)
        if kset not in seen:seen.add(kset);unique.append((label,list(dict.fromkeys(ks))))
    profiles=[('baseline',spec['via_penalty_mm'],spec.get('bottom_weight',1.3)),
              ('via_friendly',.5,1.15),('upper_friendly',2.5,1.8)]
    best=None;best_m=None;first_complete_m=None;logs=[]
    # Interleave variants to cover multiple neighborhoods under bounded budget.
    queues=[]
    for label,ks in unique:
        for pname,v,b in profiles:
            cost=dict(spec,via_penalty_mm=v,bottom_weight=b)
            queues.append((label,pname,ks,cost,iter(orders(ks,target,60))))
    for _ in range(60):
        for label,pname,ks,cost,it in queues:
            if len(logs)>=max_trials:break
            order=next(it,None)
            if order is None:continue
            ripped=set(ks);frozen=[r for r in base['links'] if key(r) not in ripped]
            seeds=frozen+[dict(net=n,a=a,b=b,status='budget') for n,a,b in order]
            cand,_,attempts=passes(raw,model,cfg,cost,reference,budget,seeds,retry_keys=ripped)
            got=successes(cand);cm=metrics(cand,report,bynet)
            # Exact frozen paths and analog/power metrics are invariant.
            keeps=required<=got and target in got
            other_ok=all(cm[c]==base_metrics[c] for c in ('analog','power'))
            if not other_ok:raise RuntimeError('Frozen class changed')
            if keeps and first_complete_m is None:first_complete_m=cm
            ret=first_complete_m is None or guard_return(cm,first_complete_m)
            take=keeps and ret and (best_m is None or score(cm)<score(best_m))
            logs.append({'subset':label,'profile':pname,'order':order,'coverage':cand['connected'],
                         'missing':[k for k in reference if k not in got],'metrics':cm,'attempts':attempts,'return_guard_ok':ret,'accepted_best':take})
            if take:
                best,best_m=cand,cm
                print(f'Full coverage at trial {len(logs)}: logic {cm["logic"]["length_mm"]} mm, vias {cm["logic"]["layer_transition_locations"]}',flush=True)
        if len(logs)>=max_trials:break
    final=best if best is not None else base
    replay,_,_=passes(raw,model,cfg,spec,reference,budget,final['links'],retry_keys=set())
    if successes(replay)!=successes(final) or metrics(replay,report,bynet)!=metrics(final,report,bynet):raise RuntimeError('Final replay failed')
    rep=dict(report,sequential=final)
    info={'target':target,'independent_status':independent_status,'direct_blockers':hits,'trials':logs,'status':'repaired' if best is not None else 'retained_start',
          'before':base_metrics,'first_complete_metrics':first_complete_m,'after':metrics(final,report,bynet)}
    rep['targeted_repair']=info
    return rep,info

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    for k in ('geometry','config','routing','classes','proposal'):ap.add_argument(k,type=Path)
    ap.add_argument('--out',required=True,type=Path);ap.add_argument('--net',default='SD-DAT1');ap.add_argument('--max-trials',type=int,default=160);ap.add_argument('--retry-budget',type=int,default=60000)
    a=ap.parse_args();names=('geometry','config','routing','classes','proposal');files=[getattr(a,k) for k in names]
    if a.out.resolve() in [x.resolve() for x in files] or not(1<=a.max_trials<=1000 and 15000<=a.retry_budget<=200000):ap.error('Invalid output or budget')
    bs=[x.read_bytes() for x in files];g,c,r,cl,q=map(json.loads,bs);sha=lambda b:hashlib.sha256(b).hexdigest()
    for k,b in zip(names[:-1],bs):
        if q.get(k+'_sha256')!=sha(b):ap.error('Snapshot mismatch: '+k)
    m,meta,ko,gap,raw=build(g,c);ini=snapshot(m);load_start(m,meta,q,ini)
    if violations(m,meta,ko,gap):ap.error('Invalid starting placement')
    state=snapshot(m);t=time.perf_counter();report,info=repair(raw,m,c,r,cl,q['route_after'],a.net,a.retry_budget,a.max_trials)
    if state!=snapshot(m):raise RuntimeError('Placement unexpectedly changed')
    q['route_after']=report;q['targeted_repair']=info;q['pre_repair_proposal_sha256']=sha(bs[-1]);q['repair_runtime_seconds']=time.perf_counter()-t
    q['route_class_metrics']['after']=info['after'];q['schema']='placement-proposal-v47'
    a.out.write_text(json.dumps(q,indent=2)+'\n')
    print(json.dumps({'status':info['status'],'trials':len(info['trials']),'before':info['before'],'after':info['after'],'seconds':q['repair_runtime_seconds']},indent=2))
if __name__=='__main__':main()
