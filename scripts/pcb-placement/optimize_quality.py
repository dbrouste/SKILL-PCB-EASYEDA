"""V4.3 lexicographic optimization of unique routed grid edges by net class.
No placement changes or EasyEDA writes. Coverage cannot decrease.
"""
import argparse,copy,hashlib,json,time
from pathlib import Path
from collections import defaultdict
from optimize import build,snapshot,restore,violations,MM
from optimize_groups import load_start
from routing import Grid
from routing_iterative import passes,successes,key

CLASSES=('analog','logic','power')
def classify(spec,raw,report):
    if spec.get('schema')!='placement-net-classes-v43':raise ValueError('Invalid class schema')
    bynet={}
    for name in (*CLASSES,'excluded'):
        for n in spec[name]:
            if n in bynet:raise ValueError('Duplicate classification: '+n)
            bynet[n]=name
    nets={p['net'] for c in raw['comps'] for p in c['pads'] if p.get('net')}
    if set(bynet)!=nets:raise ValueError('Missing/unknown net classification: '+str(nets^set(bynet)))
    if set(spec['excluded'])!=set(report['excluded_plane_nets']):raise ValueError('Excluded networks mismatch')
    if any(bynet[n]=='excluded' for n,a,b in report['reference_demands']):raise ValueError('Excluded demand')
    return bynet

def metrics(seq,report,bynet):
    nx,ny=report['grid'];n=nx*ny;pitch=report['pitch_nm']/MM
    edges=defaultdict(set);vias=defaultdict(set);success=defaultdict(int);total=defaultdict(int)
    for r in seq['links']:
        cl=bynet[r['net']];total[cl]+=1
        if r['status']!='ok':continue
        success[cl]+=1
        for a,b in zip(r['path_grid'],r['path_grid'][1:]):
            if a//n!=b//n:vias[cl].add((r['net'],a%n))
            else:edges[cl].add((r['net'],min(a,b),max(a,b)))
    result={}
    for c in CLASSES:
        top=sum(a//n==0 for _,a,b in edges[c]);btm=len(edges[c])-top
        result[c]={'demands':total[c],'connected':success[c],'edge_count':len(edges[c]),
                   'length_mm':round((top+btm)*pitch,6),'top_mm':round(top*pitch,6),'bottom_mm':round(btm*pitch,6),
                   'layer_transition_locations':len(vias[c])}
    return result

def score(m):
    # Exact integer grid-edge count gives deterministic lexicographic priority.
    return tuple(m[c]['edge_count'] for c in CLASSES)+(sum(m[c]['layer_transition_locations'] for c in CLASSES),round(sum(m[c]['bottom_mm'] for c in CLASSES),6))

def repair_quality(raw,model,cfg,routing,report,spec,*,rounds=2,max_trials=18,retry_budget=60000,guard_return=False):
    bynet=classify(spec,raw,report);demands=[tuple(x) for x in report['reference_demands']]
    best=report['sequential'];start_m=metrics(best,report,bynet);best_m=start_m
    reference_success=successes(best);history=[]
    # Higher search budget, lower via/bottom penalty for shortening actual
    # path. Geometry unchanged: only search weights and limit differ.
    route_cost=copy.deepcopy(routing)
    if not guard_return:
        route_cost['via_penalty_mm']=.127;route_cost['bottom_weight']=1.0
    route_cost['max_expansions']=min(retry_budget, routing['max_expansions'])
    priority={c:i for i,c in enumerate(CLASSES)}
    for roundno in range(rounds):
        # Try all analog candidates first, prioritized by potential detour.
        grid=Grid(raw,model,cfg,route_cost);pads={p[0]:p for p in grid.pads}
        def detour(r):
            a,b=pads[r['a']][2],pads[r['b']][2]
            return r['top_mm']+r['bottom_mm']-(abs(a[0]-b[0])+abs(a[1]-b[1]))/MM
        targets=sorted((r for r in best['links'] if r['status']=='ok'),key=lambda r:(priority[bynet[r['net']]],-detour(r),key(r)))
        # Allocate budget across classes, always process analog first.
        quota={c:max(1, max_trials//3) for c in CLASSES}
        quota['analog']+=max_trials-sum(quota.values())
        accepted=0
        for target in targets:
            cl=bynet[target['net']]
            if quota[cl]<=0:continue
            quota[cl]-=1
            k=key(target)
            # Use fresh current record (paths may have changed since target ordering).
            r=next(x for x in best['links'] if key(x)==k)
            # Remove a single demand; keep and replay every other successful route.
            records=[x for x in best['links'] if x['status']=='ok' and key(x)!=k]
            records.append({'net':k[0],'a':k[1],'b':k[2],'status':'budget'})
            records.extend(x for x in best['links'] if x['status']!='ok')
            candidate,_,_=passes(raw,model,cfg,route_cost,demands,retry_budget,records,retry_keys={k})
            m=metrics(candidate,report,bynet)
            keep=successes(best)<=successes(candidate) and reference_success<=successes(candidate)
            # Same demand coverage is mandatory for apples-to-apples length comparison.
            same=successes(candidate)==successes(best)
            # In optional ground-preserving mode, no class may consume
            # more bottom trace or transition locations than at the start.
            return_ok=not guard_return or all(m[c]["bottom_mm"]<=start_m[c]["bottom_mm"] and m[c]["layer_transition_locations"]<=start_m[c]["layer_transition_locations"] for c in CLASSES)
            take=keep and same and return_ok and score(m)<score(best_m)
            history.append({'round':roundno+1,'target':k,'class':cl,'length_before_mm':best_m[cl]['length_mm'],'length_after_mm':m[cl]['length_mm'],'score_before':score(best_m),'score_after':score(m),'keeps_coverage':keep,'same_coverage':same,'return_guard_ok':return_ok,'accepted':take})
            if take:best=candidate;best_m=m;accepted+=1
        if not accepted:break
    out=copy.deepcopy(report);out['sequential']=best;out['quality']={'before':start_m,'after':best_m,'score_before':score(start_m),'score_after':score(best_m),'trials':history,'search_cost':route_cost,'guard_return':guard_return}
    return out

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('geometry','config','routing','classes','proposal'):p.add_argument(k,type=Path)
    p.add_argument('--out',type=Path,required=True);p.add_argument('--rounds',type=int,default=2);p.add_argument('--max-trials',type=int,default=18);p.add_argument('--retry-budget',type=int,default=60000);p.add_argument('--guard-return',action='store_true')
    a=p.parse_args();files=[a.geometry,a.config,a.routing,a.classes,a.proposal]
    if a.out.resolve() in [f.resolve() for f in files] or not(1<=a.rounds<=5 and 3<=a.max_trials<=60 and 1<=a.retry_budget<=200000):p.error('Invalid output/search bounds')
    data=[x.read_bytes() for x in files];g,c,r,s,q=map(json.loads,data)
    for k,v in zip(('geometry','config','routing'),data[:3]):
        if q.get(k+'_sha256')!=hashlib.sha256(v).hexdigest():p.error('Snapshot mismatch: '+k)
    m,meta,ko,gap,raw=build(g,c);ini=snapshot(m);t=time.perf_counter()
    if violations(m,meta,ko,gap):p.error('Invalid initial geometry')
    q['route_initial']=repair_quality(raw,m,c,r,q['route_initial'],s,rounds=a.rounds,max_trials=a.max_trials,retry_budget=a.retry_budget,guard_return=a.guard_return)
    load_start(m,meta,q,ini)
    if violations(m,meta,ko,gap):p.error('Invalid placement')
    final=snapshot(m)
    q['route_after']=repair_quality(raw,m,c,r,q['route_after'],s,rounds=a.rounds,max_trials=a.max_trials,retry_budget=a.retry_budget,guard_return=a.guard_return)
    if snapshot(m)!=final:raise RuntimeError('Unexpected movement')
    q['schema']='placement-proposal-v43';q['quality_runtime_seconds']=time.perf_counter()-t
    q['classes_sha256']=hashlib.sha256(data[3]).hexdigest();q['pre_quality_proposal_sha256']=hashlib.sha256(data[4]).hexdigest()
    a.out.write_text(json.dumps(q,indent=2)+'\n')
    print(json.dumps({k:{'before':q[k]['quality']['before'],'after':q[k]['quality']['after'],'accepted':sum(x['accepted'] for x in q[k]['quality']['trials'])} for k in ('route_initial','route_after')}))
if __name__=='__main__':main()
