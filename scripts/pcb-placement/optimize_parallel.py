"""V4.9: detect parallel passives at initial placement; form and optimize
aligned rigid two-component blocks, with existing priority/route guards."""
import argparse,copy,hashlib,json,time
from pathlib import Path
from optimize import build,snapshot,restore,violations,MM,MIL
from optimize_groups import compile_groups,distances,positions,net_values,load_start
from electrical import Electrical
from routing import evaluate,pad_geometry,mst_edges
from routing_iterative import passes,successes
from optimize_quality import CLASSES,classify,metrics,score
from optimize_placement_priority import pad_index,placement_score,guard_return,reroute
from parallel_passives import discover,aligned,pair_distance,formation_candidates,rigid_candidates

def refine(raw,cfg,gs,es,routing,classes,start=None,*,rounds=2,trials=12,radius_mm=3.5,retry_budget=60000):
    t=time.perf_counter();model,meta,ko,gap,raw=build(raw,cfg);initial=snapshot(model)
    if raw['vias'] or violations(model,meta,ko,gap):raise ValueError('Require legal unrouted baseline')
    groups=compile_groups(raw,model,meta,gs);elec=Electrical(raw,model,meta,es);ids=pad_index(raw)
    if start:
        report=start['route_after'];demands=report['reference_demands'];bynet=classify(classes,raw,report)
    else:
        nets={}
        for p in pad_geometry(raw,model):
            if p[1] and p[1] not in routing['plane_nets']:nets.setdefault(p[1],[]).append(p)
        demands=[(n,a[0],b[0]) for n,ps in sorted(nets.items()) for a,b in mst_edges(ps)]
        bynet=classify(classes,raw,{'excluded_plane_nets':routing['plane_nets'],'reference_demands':demands})
    def values():
        p=positions(model)
        return placement_score(p,demands,ids,bynet),distances(groups,p),elec.values(p.__getitem__),net_values(model,p)
    ip,ig,ie,inn=values()
    if start:load_start(model,meta,start,initial)
    base=snapshot(model)
    if violations(model,meta,ko,gap):raise ValueError('Illegal start')
    bp,bg,be,bn=values();cp,cg,ce=bp,bg,be
    pairs,discovered=discover(raw,meta,base,radius_mm)
    current=base;history=[]
    if start:
        seq,_,_=passes(raw,model,cfg,routing,demands,retry_budget,report['sequential']['links'],retry_keys=set())
        required=successes(report['sequential']);bm=metrics(seq,report,bynet);cm=bm
        if successes(seq)!=required or bm!=metrics(report['sequential'],report,bynet):raise ValueError('Baseline route mismatch')
        current_report=copy.deepcopy(report);current_report['sequential']=seq
        independent_required=successes(report['independent'])
    else:cm=bm=None
    def apply(updates):
        for i,(x,y,a) in updates:
            f=model.footprints[i];f.x=x;f.y=y;f.set_angle(a)
    def quality(pair):
        # Prefer same-net aligned rows; compactness includes both net terminals
        # as a local geometric tie-break, not a new global plane routing metric.
        return (not aligned(raw,model,pair),pair_distance(raw,model,pair))
    for rnd in range(rounds):
        gain=False
        for pair in pairs:
            restore(model,current);initial_local=quality(pair);phase='rigid' if not initial_local[0] else 'form'
            # Generators can inspect model state and restore it; materialize before evaluation.
            cand=list(rigid_candidates(current,pair) if phase=='rigid' else formation_candidates(raw,model,pair,current,gap))
            options=[];count=0
            for updates in cand:
                restore(model,current);apply(updates)
                if violations(model,meta,ko,gap) or not aligned(raw,model,pair):continue
                p,g,e,_=values()
                if any(a>b for a,b in zip(g,cg)) or any(a>b for a,b in zip(e,ce)):continue
                local=quality(pair)
                # Initial preview uses placement proxy as global criterion.
                # For routed formation, allow proxy-worse candidates because
                # measured route score is authoritative.
                if not start and (p,local)>=(cp,initial_local):continue
                if phase=='rigid' and p>=cp:continue
                count+=1
                dist=sum(abs(x-current[i][0])+abs(y-current[i][1]) for i,(x,y,a) in updates)
                options.append((p,local,dist,updates,g,e))
            # Diverse shortlist: half by proxy, half by aligned compactness and displacement.
            # Include candidates closest to the initial pair spacing as well.
            options.sort(key=lambda x:x[:3])
            select=[];seen=set()
            def add(seq,limit):
                for x in seq:
                    if x[3] not in seen:select.append(x);seen.add(x[3])
                    if len(select)>=limit:break
            add(options,max(1,trials//3))
            add(sorted(options,key=lambda x:(x[1],x[0],x[2])),max(2,2*trials//3))
            add(sorted(options,key=lambda x:(x[2],x[0],x[1])),trials)
            best=current;best_p=cp;best_g=cg;best_e=ce;best_local=initial_local;best_m=cm
            if start:best_rep=current_report
            trial_logs=[]
            for p,l,dist,updates,g,e in select:
                restore(model,current);apply(updates)
                if start:
                    moved={meta[i]['ref'] for i,_ in updates}
                    sr,nredo=reroute(raw,model,cfg,routing,current_report,bynet,moved,retry_budget)
                    m=metrics(sr,report,bynet);take=successes(sr)==required and guard_return(m,cm) and (score(m),l)<(score(best_m),best_local)
                    if take:
                        ind=evaluate(raw,model,cfg,routing,demands,independent_only=True)
                        take=independent_required<=successes(ind['independent'])
                    trial_logs.append({'score':score(m),'local':l,'accepted_best':take})
                else:take=(p,l)<(best_p,best_local)
                if take:
                    best=snapshot(model);best_p=p;best_local=l;best_g=g;best_e=e
                    if start:best_m=m;best_rep=ind;best_rep['sequential']=sr
            accepted=best!=current
            history.append({'round':rnd+1,'pair':[meta[i]['ref'] for i in pair[:2]],'phase':phase,'attempted':len(cand),
                            'legal_guarded':count,'finalists':len(select),'accepted':accepted,'local_before':initial_local,'local_after':best_local,'trials':trial_logs})
            if accepted:
                current,cp,cg,ce=best,best_p,best_g,best_e;gain=True
                if start:cm,current_report=best_m,best_rep;independent_required=successes(best_rep['independent'])
        print(f'Round {rnd+1}: {len(pairs)} pairs, gain={gain}',flush=True)
        if not gain:break
    restore(model,current);p,g,e,n=values()
    if violations(model,meta,ko,gap) or any(a>b for a,b in zip(g,bg)) or any(a>b for a,b in zip(e,be)):raise RuntimeError('Final guards failed')
    if start:
        final=evaluate(raw,model,cfg,routing,demands,independent_only=True)
        final['sequential'],_,_=passes(raw,model,cfg,routing,demands,retry_budget,current_report['sequential']['links'],retry_keys=set())
        if (successes(final['sequential'])!=required or metrics(final['sequential'],final,bynet)!=cm or score(cm)>score(bm)
            or not guard_return(cm,bm) or not independent_required<=successes(final['independent'])):raise RuntimeError('Final route guard failed')
        final['routing_portfolio']={'selected':'parallel_passive_blocks','order':demands,'retry_budget':retry_budget}
    changes=[{'id':m['id'],'ref':m['ref'],'layer':m['layer'],'before':{'x':initial[i][0]/MIL,'y':initial[i][1]/MIL,'rotation':(-initial[i][2])%360},
              'after':{'x':current[i][0]/MIL,'y':current[i][1]/MIL,'rotation':(-current[i][2])%360}} for i,m in enumerate(meta) if current[i]!=initial[i]]
    status=[{'refs':[meta[i]['ref'] for i in pair[:2]],'nets':pair[2],'aligned':aligned(raw,model,pair),'distance_mm':pair_distance(raw,model,pair)/MM} for pair in pairs]
    result={'schema':'placement-proposal-v49' if start else 'placement-parallel-preview-v49','board_modified':False,'units':'mil','coordinate_frame':'native_y_up',
            'status':'improved' if current!=base else 'retained_start','changes':changes,'changed_vs_start':[m['ref'] for i,m in enumerate(meta) if current[i]!=base[i]],
            'parallel_groups':discovered,'parallel_blocks':status,'iterations':history,'runtime_seconds':time.perf_counter()-t,
            'before':{'hpwl_mm':sum(inn.values())/MM},'start':{'hpwl_mm':sum(bn.values())/MM},'after':{'hpwl_mm':sum(n.values())/MM},
            'placement_class_mm':{k:dict(zip(CLASSES,[v/MM for v in z])) for k,z in [('initial',ip),('start',bp),('after',p)]},
            'groups':[{'id':q[0],'initial_mm':a/MM,'start_mm':b/MM,'after_mm':c/MM} for q,a,b,c in zip(groups,ig,bg,g)],
            'electrical_metrics':elec.report(ie,be,e),'warnings':['Bounded pair search; unresolved pairs stay unchanged. No live DRC or plane validation; global AGND policy unchanged.']}
    if start:result.update(route_class_metrics={'start':bm,'after':cm},route_initial=start['route_initial'],route_start=report,route_after=final)
    return result

def main():
    ap=argparse.ArgumentParser(description=__doc__);names=('geometry','config','groups','electrical','routing','classes')
    for k in names:ap.add_argument(k,type=Path)
    ap.add_argument('proposal',type=Path,nargs='?');ap.add_argument('--out',type=Path,required=True);ap.add_argument('--rounds',type=int,default=2);ap.add_argument('--trials',type=int,default=12);ap.add_argument('--radius-mm',type=float,default=3.5)
    a=ap.parse_args();files=[getattr(a,k) for k in names]+([a.proposal] if a.proposal else [])
    if a.out.resolve() in [f.resolve() for f in files] or not(1<=a.rounds<=6 and 3<=a.trials<=60 and 0<a.radius_mm<=10):ap.error('Invalid output or bounds')
    bs=[f.read_bytes() for f in files];data=list(map(json.loads,bs));sha=lambda b:hashlib.sha256(b).hexdigest()
    if a.proposal:
        for k,b in zip(names,bs):
            if data[-1].get(k+'_sha256')!=sha(b):ap.error('Start snapshot mismatch: '+k)
    o=refine(*data,rounds=a.rounds,trials=a.trials,radius_mm=a.radius_mm)
    o.update({k+'_sha256':sha(b) for k,b in zip((*names,'start_proposal'),bs)})
    if a.proposal and 'blocks_sha256' in data[-1]:o['blocks_sha256']=data[-1]['blocks_sha256']
    a.out.write_text(json.dumps(o,indent=2)+'\n')
    print(json.dumps({k:o[k] for k in ('status','changed_vs_start','parallel_blocks','runtime_seconds')},indent=2))
if __name__=='__main__':main()
