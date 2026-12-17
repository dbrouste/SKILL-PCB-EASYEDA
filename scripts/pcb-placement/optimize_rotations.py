"""V4.8: fixed-centre final orthogonal rotation pass on a validated proposal.

Exhaustively scores singles and all sixteen relative orientations per nearby
pair of eligible passives. Reroutes geometric finalists; preserves coverage,
electrical and return guards, accepts equal route score only for a strict
local same-net improvement. No modification of live PCB or plane-net policy.
"""
import argparse
import copy
import hashlib
import itertools
import json
import re
import time
from pathlib import Path

from optimize import build, snapshot, restore, violations, MM, MIL
from optimize_groups import compile_groups, distances, positions, net_values, load_start
from electrical import Electrical
from routing import evaluate
from routing_iterative import passes, successes
from optimize_quality import CLASSES, classify, metrics, score
from optimize_placement_priority import pad_index, placement_score, guard_return, reroute
from parallel_passives import protected_pairs

ANGLES = (0, -90, -180, -270)

def neighbor_pairs(raw, meta, pose, radius_mm):
    """Same-side, explicitly mobile two-terminal R/C/L/FB passives."""
    ix = [i for i,m in enumerate(meta) if m['mobile']
          and re.fullmatch(r'(?:R|C|L|FB)\d+',m['ref'],re.I)
          and len(raw['comps'][i]['pads']) == 2
          and all(p['l']==m['layer'] and p.get('hole') is None for p in raw['comps'][i]['pads'])]
    radius=round(radius_mm*MM)
    pairs=[(i,j) for i,j in itertools.combinations(ix,2)
           if meta[i]['layer']==meta[j]['layer']
           and (pose[i][0]-pose[j][0])**2+(pose[i][1]-pose[j][1])**2<=radius**2]
    return ix,pairs

def variants(indices, pose):
    """Includes the current orientation; centres are immutable."""
    for angles in itertools.product(ANGLES, repeat=len(indices)):
        yield tuple((i,(*pose[i][:2],r)) for i,r in zip(indices,angles))

def local_edges(raw, pairs, bynet):
    """Fixed local same-net pad pairs; excluded plane nets stay excluded."""
    edges=[]
    for i,j in pairs:
        for a,p in enumerate(raw['comps'][i]['pads']):
            for b,q in enumerate(raw['comps'][j]['pads']):
                n=p.get('net')
                if n and n==q.get('net') and bynet.get(n) in CLASSES:
                    edges.append((bynet[n],(i,a),(j,b)))
    return edges

def local_score(pos, edges):
    totals=dict.fromkeys(CLASSES,0)
    for cls,a,b in edges:
        x,y=pos[a],pos[b]
        totals[cls]+=abs(x[0]-y[0])+abs(x[1]-y[1])
    return tuple(totals[c] for c in CLASSES)

def improves(route, local, base_route, base_local):
    return route < base_route or (route == base_route and local < base_local)

def refine(raw,cfg,gs,es,routing,classes,start,*,radius_mm=3.5,rounds=3,retry_budget=60000):
    t=time.perf_counter()
    model,meta,ko,gap,raw=build(raw,cfg); initial=snapshot(model)
    if raw['vias'] or violations(model,meta,ko,gap):raise ValueError('Require legal unrouted snapshot')
    groups=compile_groups(raw,model,meta,gs); elec=Electrical(raw,model,meta,es)
    ids=pad_index(raw); report=start['route_after']; demands=report['reference_demands']
    bynet=classify(classes,raw,report)
    ipos=positions(model); ip=placement_score(ipos,demands,ids,bynet)
    ig=distances(groups,ipos); ie=elec.values(ipos.__getitem__); inn=net_values(model,ipos)
    load_start(model,meta,start,initial); base=snapshot(model)
    if violations(model,meta,ko,gap):raise ValueError('Illegal starting pose')
    eligible,pairs=neighbor_pairs(raw,meta,base,radius_mm)
    frozen={i for pair in protected_pairs(meta,start) for i in pair[:2]}
    eligible=[i for i in eligible if i not in frozen]
    pairs=[(i,j) for i,j in pairs if i not in frozen and j not in frozen]
    edges=local_edges(raw,pairs,bynet)
    blocks=[(i,) for i in eligible]+pairs
    def values():
        p=positions(model)
        return placement_score(p,demands,ids,bynet),local_score(p,edges),distances(groups,p),elec.values(p.__getitem__)
    bp,bl,bg,be=values(); bn=net_values(model,positions(model))
    seq,_,_=passes(raw,model,cfg,routing,demands,retry_budget,report['sequential']['links'],retry_keys=set())
    required=successes(report['sequential'])
    if successes(seq)!=required or metrics(seq,report,bynet)!=metrics(report['sequential'],report,bynet):raise ValueError('Baseline route mismatch')
    bm=metrics(seq,report,bynet); cm=bm; cp=bp; cl=bl; cg=bg; ce=be
    current=base; current_report=copy.deepcopy(report);current_report['sequential']=seq
    independent_required=successes(report['independent'])
    history=[]; stop='round_budget'
    for rnd in range(1,rounds+1):
        # All combinations are evaluated; deduplicate equivalent single rotations
        # reached through several pairs before the expensive routing stage.
        options={}; diagnostics=[]; attempted=0
        for block in blocks:
            refs=[meta[i]['ref'] for i in block]; records=[]
            for updates in variants(block,current):
                attempted+=1; restore(model,current)
                changed=tuple((i,p) for i,p in updates if p!=current[i])
                for i,p in changed:model.footprints[i].set_angle(p[2])
                rec={'angles':[(-p[2])%360 for i,p in updates]}
                if not changed:rec['status']='current'
                elif violations(model,meta,ko,gap):rec['status']='geometry'
                else:
                    p,l,g,e=values();rec.update(proxy_nm=p,local_nm=l)
                    if any(a>b for a,b in zip(g,cg)) or any(a>b for a,b in zip(e,ce)):
                        rec['status']='electrical_guard'
                    elif not (p<cp or l<cl):
                        rec['status']='no_geometric_gain'
                    else:
                        rec['status']='finalist';options[changed]=(p,l,g,e)
                records.append(rec)
            diagnostics.append({'refs':refs,'combinations':records})
        restore(model,current)
        best=current; best_metrics=cm; best_local=cl; best_proxy=cp; best_g=cg;best_e=ce; best_report=current_report
        routed=[]
        for updates,(p,l,g,e) in sorted(options.items(),key=lambda q:(q[1][0],q[1][1],q[0])):
            restore(model,current)
            for i,pose in updates:model.footprints[i].set_angle(pose[2])
            moved={meta[i]['ref'] for i,_ in updates}
            sr,nredo=reroute(raw,model,cfg,routing,current_report,bynet,moved,retry_budget)
            m=metrics(sr,report,bynet); keep=successes(sr)==required; ret=guard_return(m,cm)
            take=keep and ret and improves(score(m),l,score(best_metrics),best_local)
            ind_ok=None
            if take:
                ind=evaluate(raw,model,cfg,routing,demands,independent_only=True)
                ind_ok=independent_required<=successes(ind['independent']);take=ind_ok
            routed.append({'refs':sorted(moved),'angles':{meta[i]['ref']:(-pose[2])%360 for i,pose in updates},
                           'score':score(m),'local_nm':l,'coverage_preserved':keep,'return_guard_ok':ret,
                           'independent_guard_ok':ind_ok,'accepted_best':take,'rerouted_demands':nredo})
            if take:
                best=snapshot(model);best_metrics=m;best_local=l;best_proxy=p;best_g=g;best_e=e
                best_report=ind;best_report['sequential']=sr
        history.append({'round':rnd,'attempted':attempted,'pairs':len(pairs),'diagnostics':diagnostics,
                        'finalists':len(options),'routed':routed,'accepted':best!=current,
                        'score_before':score(cm),'score_after':score(best_metrics),'local_before_nm':cl,'local_after_nm':best_local})
        print(f'Round {rnd}: {len(pairs)} pairs, {attempted} combinations, {len(options)} routed, accepted={best!=current}',flush=True)
        if best==current:stop='no_gain';break
        current,cm,cl,cp,cg,ce,current_report=best,best_metrics,best_local,best_proxy,best_g,best_e,best_report
        independent_required=successes(best_report['independent'])
    restore(model,current); p,l,g,e=values()
    if (any(x[:2]!=y[:2] for x,y in zip(current,base)) or violations(model,meta,ko,gap)
        or any(a>b for a,b in zip(g,bg)) or any(a>b for a,b in zip(e,be))
        or (score(cm),l)>(score(bm),bl) or l!=cl or p!=cp):raise RuntimeError('Final pose guard failed')
    final=evaluate(raw,model,cfg,routing,demands,independent_only=True)
    final['sequential'],_,_=passes(raw,model,cfg,routing,demands,retry_budget,current_report['sequential']['links'],retry_keys=set())
    if (successes(final['sequential'])!=required or metrics(final['sequential'],final,bynet)!=cm
        or not guard_return(cm,bm) or not independent_required<=successes(final['independent'])):raise RuntimeError('Final routing guard failed')
    final['routing_portfolio']={'selected':'final_rotation_pass','order':demands,'retry_budget':retry_budget}
    changes=[{'id':m['id'],'ref':m['ref'],'layer':m['layer'],'before':{'x':initial[i][0]/MIL,'y':initial[i][1]/MIL,'rotation':(-initial[i][2])%360},
              'after':{'x':current[i][0]/MIL,'y':current[i][1]/MIL,'rotation':(-current[i][2])%360}}
             for i,m in enumerate(meta) if current[i]!=initial[i]]
    rotations=[{'ref':m['ref'],'before':(-base[i][2])%360,'after':(-current[i][2])%360} for i,m in enumerate(meta) if current[i]!=base[i]]
    return {'schema':'placement-proposal-v48','board_modified':False,'units':'mil','coordinate_frame':'native_y_up',
            'status':'improved' if rotations else 'retained_start','stop_reason':stop,'changes':changes,'rotations':rotations,
            'changed_vs_start':[x['ref'] for x in rotations],'before':{'hpwl_mm':sum(inn.values())/MM},
            'start':{'hpwl_mm':sum(bn.values())/MM},'after':{'hpwl_mm':sum(net_values(model,positions(model)).values())/MM},
            'placement_class_mm':{k:dict(zip(CLASSES,[x/MM for x in v])) for k,v in [('initial',ip),('start',bp),('after',p)]},
            'local_class_mm':{k:dict(zip(CLASSES,[x/MM for x in v])) for k,v in [('start',bl),('after',l)]},
            'eligible_passives':[meta[i]['ref'] for i in eligible],'neighbor_radius_mm':radius_mm,'neighbor_pairs':len(pairs),
            'route_class_metrics':{'start':bm,'after':cm},'electrical_metrics':elec.report(ie,be,e),
            'groups':[{'id':q[0],'initial_mm':a/MM,'start_mm':b/MM,'after_mm':c/MM} for q,a,b,c in zip(groups,ig,bg,g)],
            'route_initial':start['route_initial'],'route_start':report,'route_after':final,'iterations':history,
            'runtime_seconds':time.perf_counter()-t,'parallel_blocks':copy.deepcopy(start.get('parallel_blocks',[])),
            'warnings':['Local paired same-net chord proxy; excludes plane nets. Geometric prefilter before rerouting. No live PCB edits or DRC.']}

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    names=('geometry','config','groups','electrical','routing','classes','proposal')
    for k in names:ap.add_argument(k,type=Path)
    ap.add_argument('--out',required=True,type=Path);ap.add_argument('--rounds',type=int,default=3)
    ap.add_argument('--radius-mm',type=float,default=3.5);ap.add_argument('--retry-budget',type=int,default=60000)
    a=ap.parse_args();files=[getattr(a,k) for k in names]
    if a.out.resolve() in [f.resolve() for f in files] or not(1<=a.rounds<=10 and 0<a.radius_mm<=10 and 15000<=a.retry_budget<=200000):
        ap.error('Invalid output or bounds')
    bs=[f.read_bytes() for f in files];data=list(map(json.loads,bs));sha=lambda b:hashlib.sha256(b).hexdigest()
    for k,b in zip(names[:-1],bs):
        if data[-1].get(k+'_sha256')!=sha(b):ap.error('Start snapshot mismatch: '+k)
    o=refine(*data,radius_mm=a.radius_mm,rounds=a.rounds,retry_budget=a.retry_budget)
    o.update({k+'_sha256':sha(b) for k,b in zip((*names[:-1],'start_proposal'),bs)})
    if 'blocks_sha256' in data[-1]:o['blocks_sha256']=data[-1]['blocks_sha256']
    a.out.write_text(json.dumps(o,indent=2)+'\n')
    print(json.dumps({k:o[k] for k in ('status','stop_reason','rotations','local_class_mm','runtime_seconds')},indent=2))
if __name__=='__main__':main()
