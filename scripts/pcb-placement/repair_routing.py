"""Selective rip-up and retry of remaining failed grid demands."""
import argparse,hashlib,json,time
from pathlib import Path
from optimize import build,snapshot,restore,violations
from optimize_groups import load_start
from routing import Grid
from routing_iterative import key,successes,passes,route_score

def repair(raw,model,cfg,spec,report,retry_budget=60000,max_trials=8,max_blockers=8):
    reference=[tuple(x) for x in report['reference_demands']]
    best=report['sequential'];priority=spec['priority_nets'];logs=[]
    # Iterate over current failures, restart failure list after each accepted
    # attempt; keep all previously routed demands even after selective rip-up.
    attempted=set()
    while len(logs)<max_trials:
        failure=next((r for r in best['links'] if r['status']!='ok' and key(r) not in attempted),None)
        if failure is None:break
        target=key(failure);attempted.add(target)
        grid=Grid(raw,model,cfg,spec);grid.max_expansions=retry_budget;pads={p[0]:p for p in grid.pads}
        n,a,b=target
        path,status=grid.search(pads[a],pads[b],n,False)
        if path is None:
            logs.append({'target':target,'status':'independent_'+status,'accepted':False});continue
        # Reserve tentative independent path to identify successful routes
        # intersecting its inflated trace/via reservations (other networks).
        grid.mark(path,n);hits=[]
        for r in best['links']:
            if r['status']!='ok' or r['net']==n:continue
            p=r['path_grid'];net=r['net']
            score=sum(not grid.free(k//grid.n,k%grid.n,net,True) for k in p)
            score+=sum(not grid.via(x%grid.n,net,True) for x,y in zip(p,p[1:]) if x//grid.n!=y//grid.n)
            if score:hits.append((score,key(r)))
        hits.sort(key=lambda x:(-x[0],x[1]))
        if not hits:
            # No blocker on independent solution: retry target against current paths.
            variants=[[]]
        else:variants=[hits[:min(len(hits),max_blockers)]]
        for hit in variants:
            if len(logs)>=max_trials:break
            blockers={k for _,k in hit};records=[r for r in best['links'] if r['status']=='ok' and key(r) not in blockers]
            # Re-route target first then all ripped-up blocking paths, in original
            # successful order. Unrelated failures stay in their original status.
            records.append({'net':n,'a':a,'b':b,'status':'budget'})
            records += [{'net':r['net'],'a':r['a'],'b':r['b'],'status':'budget'} for r in best['links'] if key(r) in blockers]
            records += [r for r in best['links'] if r['status']!='ok' and key(r)!=target]
            candidate,_,attempts=passes(raw,model,cfg,spec,reference,retry_budget,records)
            keeps=successes(best)<=successes(candidate)
            better=route_score(candidate,priority)<route_score(best,priority)
            take=keeps and better
            logs.append({'target':target,'blockers':sorted(blockers),'blockers_detected':len(hits),'attempts':attempts,
                         'coverage':candidate['connected'],'score':route_score(candidate,priority),'keeps_coverage':keeps,'accepted':take})
            if take:best=candidate;attempted.clear()
    out=dict(report);out['sequential']=best;out['selective_repair']={'retry_budget':retry_budget,'max_blockers':max_blockers,'trials':logs}
    return out

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('geometry','config','routing','proposal'):p.add_argument(k,type=Path)
    p.add_argument('--out',type=Path,required=True);p.add_argument('--retry-budget',type=int,default=60000);p.add_argument('--max-trials',type=int,default=8);p.add_argument('--max-blockers',type=int,default=8)
    a=p.parse_args();files=[a.geometry,a.config,a.routing,a.proposal]
    if a.out.resolve() in [f.resolve() for f in files] or not(1<=a.max_trials<=20 and 1<=a.max_blockers<=20 and 1<=a.retry_budget<=200000):p.error('Invalid output or search budget')
    data=[x.read_bytes() for x in files];g,c,r,q=map(json.loads,data)
    for k,v in zip(('geometry','config','routing'),data):
        if q.get(k+'_sha256')!=hashlib.sha256(v).hexdigest():p.error('Snapshot mismatch: '+k)
    m,meta,ko,gap,raw=build(g,c);ini=snapshot(m);t=time.perf_counter()
    if violations(m,meta,ko,gap):p.error('Invalid initial geometry')
    q['route_initial']=repair(raw,m,c,r,q['route_initial'],a.retry_budget,a.max_trials,a.max_blockers)
    load_start(m,meta,q,ini)
    if violations(m,meta,ko,gap):p.error('Invalid proposed geometry')
    q['route_after']=repair(raw,m,c,r,q['route_after'],a.retry_budget,a.max_trials,a.max_blockers)
    q['repair_runtime_seconds']=time.perf_counter()-t;q['pre_repair_proposal_sha256']=hashlib.sha256(data[-1]).hexdigest()
    a.out.write_text(json.dumps(q,indent=2)+'\n')
    print(json.dumps({k:{'coverage':q[k]['sequential']['connected'],'repair':q[k]['selective_repair']} for k in ('route_initial','route_after')}))
if __name__=='__main__':main()
