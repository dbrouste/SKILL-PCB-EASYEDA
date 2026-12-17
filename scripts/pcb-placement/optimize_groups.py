"""V2: deterministic joint local placement refinement over explicit same-net links.
No PCB writes. Local Manhattan pad distances are proxies, not routed loop areas.
"""
import argparse,hashlib,itertools,json,math,time
from pathlib import Path
from optimize import build,snapshot,restore,violations,overlap,MM,MIL

def net_extents(points):
    if not points:return None
    return min(x for x,y in points),min(y for x,y in points),max(x for x,y in points),max(y for x,y in points)

def hp(b):return 0 if b is None else b[2]-b[0]+b[3]-b[1]

def combine(b,points):
    q=net_extents(points)
    if b is None:return q
    if q is None:return b
    return min(b[0],q[0]),min(b[1],q[1]),max(b[2],q[2]),max(b[3],q[3])

def positions(model):
    return {(i,j):p.abs_position(f.x,f.y,f.angle_deg) for i,f in enumerate(model.footprints) for j,p in enumerate(f.pads)}

def compile_groups(raw,model,meta,spec):
    if spec.get('schema')!='placement-groups-v2':raise ValueError('Invalid group schema')
    refs={m['ref']:i for i,m in enumerate(meta)}
    pad_ids={}
    for i,c in enumerate(raw['comps']):
        for j,p in enumerate(c['pads']):pad_ids.setdefault((c['d'],str(p['n'])),[]).append((i,j))
    out=[];seen=set()
    for g in spec['groups']:
        key=g['id']; members=g['members']
        if not isinstance(key,str) or not key or key in seen or not 1<=len(members)<=3 or len(set(members))!=len(members):raise ValueError('Group IDs unique; 1–3 different members')
        seen.add(key);ix=tuple(refs[r] for r in members)
        if any(not meta[i]['mobile'] for i in ix):raise ValueError(f'{key}: non-mobile group member')
        links=[]
        for a,n,b,m in g['links']:
            p=pad_ids[(a,str(n))];q=pad_ids[(b,str(m))]
            if len(p)!=1 or len(q)!=1:raise ValueError(f'{key}: ambiguous pad')
            u,v=p[0],q[0]
            if u==v or not (u[0] in ix or v[0] in ix):raise ValueError(f'{key}: irrelevant link')
            nu=model.footprints[u[0]].pads[u[1]].net_code;nv=model.footprints[v[0]].pads[v[1]].net_code
            if not nu or nu!=nv:raise ValueError(f'{key}: link does not share a net')
            if (u,v) in links or (v,u) in links:raise ValueError(f'{key}: duplicate link')
            links.append((u,v))
        if not links:raise ValueError(f'{key}: no links')
        out.append((key,ix,links))
    if not out:raise ValueError('No groups')
    return out

def distances(groups,pos):
    return [sum(abs(pos[u][0]-pos[v][0])+abs(pos[u][1]-pos[v][1]) for u,v in links) for _,_,links in groups]

def net_values(model,pos):
    return {k:hp(net_extents([pos[p] for p in n.pad_refs])) for k,n in model.nets.items()}

def load_start(model,meta,proposal,initial):
    if not proposal:return
    if proposal.get('board_modified') is not False or proposal.get('units')!='mil' or proposal.get('coordinate_frame')!='native_y_up':raise ValueError('Unexpected start proposal')
    byref={m['ref']:i for i,m in enumerate(meta)};seen=set()
    for q in proposal['changes']:
        i=byref[q['ref']];m=meta[i];f=model.footprints[i]
        if i in seen or not m['mobile'] or q['id']!=m['id'] or q['layer']!=m['layer']:raise ValueError('Invalid start change identity')
        seen.add(i); b=q['before'];a=q['after']
        if abs(b['x']*MIL-initial[i][0])>1 or abs(b['y']*MIL-initial[i][1])>1 or abs((b['rotation']+initial[i][2])%360)>1e-7:raise ValueError('Start initial pose mismatch')
        if not all(math.isfinite(a[k]) for k in ('x','y','rotation')) or a['rotation']%90:raise ValueError('Invalid start pose')
        f.x=round(a['x']*MIL);f.y=round(a['y']*MIL);f.set_angle(-a['rotation'])

def refine(raw,cfg,spec,start=None,electrical_spec=None):
    model,meta,ko,gap,raw=build(raw,cfg);initial=snapshot(model)
    if violations(model,meta,ko,gap):raise ValueError('Initial geometry invalid')
    groups=compile_groups(raw,model,meta,spec)
    from electrical import Electrical
    elec=Electrical(raw,model,meta,electrical_spec) if electrical_spec is not None else None
    step=round(float(spec.get('step_mm',.2))*MM);passes=spec.get('passes',3)
    if not 0<step<=MM or type(passes) is not int or not 1<=passes<=10:raise ValueError('Invalid step or passes')
    init_pos=positions(model);init_g=distances(groups,init_pos);init_n=net_values(model,init_pos)
    init_e=elec.values(init_pos.__getitem__) if elec else []
    load_start(model,meta,start,initial)
    if violations(model,meta,ko,gap):raise ValueError('Start geometry invalid')
    start_pos=positions(model);start_g=distances(groups,start_pos);start_n=net_values(model,start_pos)
    if any(start_n[k]>init_n[k]+2 for k in init_n):raise ValueError('Start increases a net HPWL versus original')
    start_e=elec.values(start_pos.__getitem__) if elec else []
    current_e=start_e[:]
    # Normalise group lengths by their initial lengths; weights equal by group.
    scale=[max(MM,x) for x in init_g];limit_total=sum(start_n.values());t0=time.perf_counter()
    weights={k:n.weight for k,n in model.nets.items()}
    def weighted(n):return sum(n[k]*weights[k] for k in n)
    limit_weighted=weighted(start_n)
    current_g=start_g[:];current_n=start_n.copy();stats=[];evaluated=0;legal=0
    # A sum of direct pad-link distances; debt is the excess over original.
    # Monotonic group guard: no group may worsen versus current. Allow global
    # HPWL tradeoffs within the starting total and each net's original cap.
    def score(g,n,e):return ((elec.score(e,init_e) if elec else 0),sum(max(0,a-b)/s for a,b,s in zip(g,init_g,scale)),sum(a/s for a,s in zip(g,scale)),weighted(n),sum(n.values()))
    bounds=(model.outline_xmin,model.outline_ymin,model.outline_xmax,model.outline_ymax)
    for passno in range(passes):
        accepted=0
        for key,ids,_ in groups:
            ids_set=set(ids);fps=[model.footprints[i] for i in ids];base=[(f.x,f.y,f.angle_deg) for f in fps]
            pos=positions(model);affected={k for f in fps for k in f.net_codes}
            static={k:net_extents([pos[p] for p in model.nets[k].pad_refs if p[0] not in ids_set]) for k in affected}
            group_pads={k:[p for p in model.nets[k].pad_refs if p[0] in ids_set] for k in affected}
            relevant=[j for j,(_,_,links) in enumerate(groups) if any(u[0] in ids_set or v[0] in ids_set for u,v in links)]
            obstacles=[(m['layer'],model.footprints[i].bbox,m['th_world']) for i,m in enumerate(meta) if i not in ids_set]
            affected_e=elec.affected(ids_set) if elec else []
            best=score(current_g,current_n,current_e);best_state=base;best_g=current_g;best_n=current_n;best_e=current_e
            old_best=best;counts=[0,0]
            def check(poses):
                nonlocal evaluated,legal,best,best_state,best_g,best_n,best_e
                evaluated+=1;counts[0]+=1
                for f,(x,y,r) in zip(fps,poses):f.x=x;f.y=y;f.set_angle(r)
                boxes=[f.bbox for f in fps]
                for i,b in zip(ids,boxes):
                    if b[0]<bounds[0] or b[1]<bounds[1] or b[2]>bounds[2] or b[3]>bounds[3] or any(overlap(b,k) for k in ko):return
                    for layer,box,th in obstacles:
                        if (layer==meta[i]['layer'] and overlap(b,box,gap)) or (layer!=meta[i]['layer'] and any(overlap(b,r,gap) for r in th)):return
                for a,b in itertools.combinations(range(len(ids)),2):
                    if meta[ids[a]]['layer']==meta[ids[b]]['layer'] and overlap(boxes[a],boxes[b],gap):return
                legal+=1;counts[1]+=1
                changed={(i,j):p.abs_position(f.x,f.y,f.angle_deg) for i,f in zip(ids,fps) for j,p in enumerate(f.pads)}
                def at(p):return changed[p] if p in changed else pos[p]
                gs=current_g[:]
                for j in relevant:
                    gs[j]=sum(abs(at(u)[0]-at(v)[0])+abs(at(u)[1]-at(v)[1]) for u,v in groups[j][2])
                    if gs[j]>current_g[j]:return
                ns=current_n.copy()
                for k in affected:
                    ns[k]=hp(combine(static[k],[changed[p] for p in group_pads[k]]))
                    if ns[k]>init_n[k]+2:return
                if sum(ns.values())>limit_total+2 or weighted(ns)>limit_weighted+2:return
                es=current_e[:]
                for j in affected_e:
                    es[j]=elec.metrics[j][3](at)
                    if es[j]>current_e[j]:return
                val=score(gs,ns,es)
                if val<best:
                    best=val;best_state=list(poses);best_g=gs;best_n=ns;best_e=es
            # Exhaust all orthogonal angle combinations at the original group
            # positions, then search translations around those same positions.
            # For pairs, combine all angle/translation choices (400); for triples,
            # do all 64 rotations then joint translations around best rotations.
            centers=[p[:2] for p in base];angles=list(itertools.product((0,-90,-180,-270),repeat=len(ids)))
            for seq in angles:check([(*xy,r) for xy,r in zip(centers,seq)])
            # Joint translation offsets on a 5-point cross, plus center swaps.
            offsets=[(0,0),(step,0),(-step,0),(0,step),(0,-step)]
            # Full combinations of angles + translations for one/two member groups.
            # Three-member search uses all 64 rotations above and a local joint
            # translation pass at the best orientation (bounded, not exhaustive).
            test_angles=angles if len(ids)<=2 else [tuple(p[2] for p in best_state)]
            for shift in itertools.product(offsets,repeat=len(ids)):
                if not any(dx or dy for dx,dy in shift):continue
                for seq in test_angles:
                    check([(x+dx,y+dy,r) for (x,y),(dx,dy),r in zip(centers,shift,seq)])
            for a,b in itertools.combinations(range(len(ids)),2):
                if meta[ids[a]]['layer']!=meta[ids[b]]['layer']:continue
                sw=centers[:];sw[a],sw[b]=sw[b],sw[a]
                for seq in angles:check([(*xy,r) for xy,r in zip(sw,seq)])
            for f,(x,y,r) in zip(fps,best_state):f.x=x;f.y=y;f.set_angle(r)
            current_g=best_g;current_n=best_n;current_e=best_e
            if best<old_best:accepted+=1
            stats.append({'pass':passno+1,'group':key,'evaluated':counts[0],'geometry_legal':counts[1],'accepted':best<old_best})
        if not accepted:break
    final=snapshot(model);bad=violations(model,meta,ko,gap)
    if bad or final[len(meta):]!=initial[len(meta):]:raise RuntimeError('Final placement invalid: '+str(bad))
    actual_pos=positions(model);actual_g=distances(groups,actual_pos);actual_n=net_values(model,actual_pos)
    actual_e=elec.values(actual_pos.__getitem__) if elec else []
    if actual_e!=current_e or any(a>b for a,b in zip(actual_e,start_e)):raise RuntimeError("Electrical metric guard failed")
    if actual_g!=current_g or actual_n!=current_n:raise RuntimeError('Incremental metric mismatch')
    if any(a>b for a,b in zip(actual_g,start_g)) or any(actual_n[k]>init_n[k]+2 for k in init_n) or sum(actual_n.values())>limit_total+2 or weighted(actual_n)>limit_weighted+2:
        raise RuntimeError('Final metric guard failed')
    changes=[{'id':m['id'],'ref':m['ref'],'layer':m['layer'],'before':{'x':initial[i][0]/MIL,'y':initial[i][1]/MIL,'rotation':(-initial[i][2])%360},'after':{'x':final[i][0]/MIL,'y':final[i][1]/MIL,'rotation':(-final[i][2])%360}} for i,m in enumerate(meta) if final[i]!=initial[i] and m['mobile']]
    return {'schema':'placement-proposal-v3' if elec else 'placement-proposal-v2','adapter_version':'0.3.0' if elec else '0.2.0','units':'mil','coordinate_frame':'native_y_up','board_modified':False,
            'status':'improved' if score(actual_g,actual_n,actual_e)<score(start_g,start_n,start_e) else 'retained_start',
            'before':{'hpwl_mm':sum(init_n.values())/MM,'weighted_hpwl_mm':weighted(init_n)/MM},'start':{'hpwl_mm':sum(start_n.values())/MM,'weighted_hpwl_mm':weighted(start_n)/MM},'after':{'hpwl_mm':sum(actual_n.values())/MM,'weighted_hpwl_mm':weighted(actual_n)/MM},
            'separation_distances':elec.separation_report(init_pos.__getitem__,start_pos.__getitem__,actual_pos.__getitem__) if elec else [],
            'electrical_metrics':elec.report(init_e,start_e,actual_e) if elec else [],
            'electrical_score':{'initial':elec.score(init_e,init_e),'start':elec.score(start_e,init_e),'after':elec.score(actual_e,init_e)} if elec else None,
            'groups':[{'id':g[0],'members':[meta[i]['ref'] for i in g[1]],'initial_mm':a/MM,'start_mm':b/MM,'after_mm':c/MM} for g,a,b,c in zip(groups,init_g,start_g,actual_g)],
            'net_hpwl':[{'net':model.nets[k].net_name,'initial_mm':init_n[k]/MM,'start_mm':start_n[k]/MM,'after_mm':actual_n[k]/MM} for k in init_n],
            'remaining_group_regressions':[g[0] for g,a,b in zip(groups,init_g,actual_g) if b>a],
            'evaluated':evaluated,'geometry_legal':legal,'group_passes':stats,'passes_completed':passno+1,'stabilized':accepted==0,'step_mm':step/MM,'runtime_seconds':time.perf_counter()-t0,'changes':changes,'candidate_violations':bad,
            'warnings':(['Electrical metrics are placement proxies: convex pad envelopes, straight chord spacing and nearest existing via distance; no return continuity, copper clearance or verified noise improvement.'] if elec else [])+['Explicit same-net Manhattan link sums are local geometric proxies, not actual traces, loop area, return paths or DRC.','Existing copper is not rerouted. No board changes.','Only configured groups are searched; no global optimum guarantee.']}

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('geometry',type=Path);p.add_argument('config',type=Path);p.add_argument('groups',type=Path);p.add_argument('--start-proposal',type=Path);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    inputs=[a.geometry,a.config,a.groups]+([a.start_proposal] if a.start_proposal else [])
    if a.out.resolve() in [x.resolve() for x in inputs]:p.error('Output must be separate')
    gb=a.geometry.read_bytes();cb=a.config.read_bytes();sb=a.groups.read_bytes();start=json.loads(a.start_proposal.read_bytes()) if a.start_proposal else None
    if start and (start.get('geometry_sha256')!=hashlib.sha256(gb).hexdigest() or start.get('config_sha256')!=hashlib.sha256(cb).hexdigest()):p.error('Start proposal snapshot hash mismatch')
    o=refine(json.loads(gb),json.loads(cb),json.loads(sb),start);o.update(geometry_sha256=hashlib.sha256(gb).hexdigest(),config_sha256=hashlib.sha256(cb).hexdigest(),groups_sha256=hashlib.sha256(sb).hexdigest());a.out.write_text(json.dumps(o,indent=2)+'\n');print(json.dumps({k:o[k] for k in ('status','before','start','after','evaluated','geometry_legal','runtime_seconds','remaining_group_regressions')}))
if __name__=='__main__':main()
