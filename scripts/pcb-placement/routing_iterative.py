"""Deterministic multi-order routing with retries and full rip-up/replay.
No board editing, all vias remain hypothetical.
"""
from collections import Counter,defaultdict
from routing import Grid,evaluate

def key(r):return (r['net'],r['a'],r['b'])

def successes(s):return {key(r) for r in s['links'] if r['status']=='ok'}

def summarize(records,grid):
    usage=[defaultdict(set),defaultdict(set)]
    for r in records:
        for k in r.get('path_grid',[]):
            l,c=divmod(k,grid.n);usage[l][c].add(r['net'])
    totals={k:round(sum(r.get(k,0) for r in records),6) for k in ('top_mm','bottom_mm','new_via_transitions','existing_transitions')}
    return dict(totals,demands=len(records),connected=sum(r['status']=='ok' for r in records),
                failures=dict(Counter(r['status'] for r in records if r['status']!='ok')),
                shared_center_cells=sum(len(v)>1 for u in usage for v in u.values()),
                peak_center_demand=max((len(v) for u in usage for v in u.values()),default=0),links=records)

def route_score(s,priority):
    # Prioritize the named critical networks, then coverage; only compare
    # lengths after coverage and via count.
    return (sum(r['status']!='ok' and r['net'] in priority for r in s['links']),
            -s['connected'],s['new_via_transitions'],s['bottom_mm'],s['top_mm']+s['bottom_mm'])

def passes(raw,model,cfg,spec,order,retry_budget,seed_records=None,retry_keys=None):
    """Route a full order, optionally replay accepted paths then retry failures."""
    if retry_budget<spec['max_expansions']:raise ValueError('Retry budget must not be smaller than first budget')
    if len(set(map(tuple,order)))!=len(order):raise ValueError('Duplicate reference demand')
    grid=Grid(raw,model,cfg,spec);pads={p[0]:p for p in grid.pads}
    records=[];failed=[];attempts=0
    def attempt(k):
        nonlocal attempts
        n,a,b=k
        if pads[a][1]!=n or pads[b][1]!=n:raise ValueError('Demand net mismatch')
        path,status=grid.search(pads[a],pads[b],n,True);attempts+=1
        r={'net':n,'a':a,'b':b,'status':status}
        if path is not None:
            r.update(grid.details(path,n));r['path_grid']=path;grid.mark(path,n)
        return r
    if seed_records is None:
        for k in order:
            r=attempt(k)
            (records if r['status']=='ok' else failed).append(r)
    else:
        # Preserve all successful existing routes exactly, revalidate against
        # current grid; only used with unchanged placement.
        if len(seed_records)!=len(order) or set(map(key,seed_records))!=set(map(tuple,order)):raise ValueError('Seed demand set mismatch')
        for r in seed_records:
            if r['status']!='ok':failed.append(r);continue
            path=r['path_grid'];n=r['net']
            if pads[r['a']][1]!=n or pads[r['b']][1]!=n:raise ValueError('Seed net mismatch')
            if not path or path[0] not in grid.padcells[r['a']] or path[-1] not in grid.padcells[r['b']]:raise ValueError('Seed endpoints invalid')
            if any(not 0<=k<2*grid.n or not grid.free(k//grid.n,k%grid.n,n,True) for k in path):raise ValueError('Seed path invalid')
            for a,b in zip(path,path[1:]):
                l,c=divmod(a,grid.n);ll,cc=divmod(b,grid.n)
                if l==ll:
                    if abs(c%grid.nx-cc%grid.nx)+abs(c//grid.nx-cc//grid.nx)!=1:raise ValueError('Seed path not adjacent')
                elif c!=cc or not grid.via(c,n,True):raise ValueError('Seed transition invalid')
            if any(r.get(k)!=v for k,v in grid.details(path,n).items()):raise ValueError('Seed metrics mismatch')
            grid.mark(path,n);records.append(r)
    first=summarize(records+failed,grid)
    # A no_path failure with all reservations cannot become feasible by
    # adding more reservations, so retry only budget-exhausted searches.
    grid.max_expansions=retry_budget
    remaining=[]
    for r in failed:
        if r['status']=='budget' and (retry_keys is None or key(r) in retry_keys):
            z=attempt(key(r))
            (records if z['status']=='ok' else remaining).append(z)
        else:remaining.append(r)
    return summarize(records+remaining,grid),first,attempts

def orders(reference,centers,priority,failed=()):
    ref=[tuple(d) for d in reference];rank={n:i for i,n in enumerate(priority)}
    def length(k):
        a,b=centers[k[1]],centers[k[2]]
        return abs(a[0]-b[0])+abs(a[1]-b[1])
    def pr(k):return rank.get(k[0],len(rank))
    bad=set(failed)
    # Critical order always preserved as a class; vary noncritical ordering.
    return [('reference',ref),
            ('long_first',sorted(ref,key=lambda k:(pr(k),-length(k),k))),
            ('short_first',sorted(ref,key=lambda k:(pr(k),length(k),k))),
            ('failed_first',sorted(ref,key=lambda k:(pr(k),k not in bad,-length(k),k)))]

def portfolio(raw,model,cfg,spec,demands,retry_budget,*,seed_report=None,limit=4):
    reference=[tuple(d) for d in demands];priority=spec['priority_nets']
    grid=Grid(raw,model,cfg,spec);centers={p[0]:p[2] for p in grid.pads}
    old=seed_report['sequential'] if seed_report is not None else None
    if old is None:
        base=evaluate(raw,model,cfg,spec,reference);old=base['sequential']
    else:base=seed_report
    required=successes(old)
    best,first,a=passes(raw,model,cfg,spec,reference,retry_budget,old['links'])
    selected='preserve_retry';history=[{'order':selected,'before_retry':first['connected'],'after_retry':best['connected'],'score':route_score(best,priority),'keeps_reference':True,'accepted':True,'attempts':a}]
    best_order=reference;seen={tuple(reference)} # original order already replayed
    failing={key(r) for r in best['links'] if r['status']!='ok'}
    for label,order in orders(reference,centers,priority,failing):
        if len(history)>=limit or tuple(order) in seen:continue
        seen.add(tuple(order))
        candidate,first,a=passes(raw,model,cfg,spec,order,retry_budget)
        keep=required<=successes(candidate) and successes(best)<=successes(candidate)
        take=keep and route_score(candidate,priority)<route_score(best,priority)
        history.append({'order':label,'before_retry':first['connected'],'after_retry':candidate['connected'],'score':route_score(candidate,priority),'keeps_reference':keep,'accepted':take,'attempts':a})
        if take:best=candidate;selected=label;best_order=order
    out=dict(base);out['sequential']=best
    out['routing_portfolio']={'selected':selected,'order':best_order,'retry_budget':retry_budget,'trials':history}
    return out
