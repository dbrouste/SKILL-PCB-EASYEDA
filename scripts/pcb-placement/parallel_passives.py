"""Parallel two-terminal passive discovery and aligned rigid pair candidates."""
import itertools, re
from collections import defaultdict
from optimize import MM, snapshot, restore
from placement_blocks import rigid_pose

def discover(raw,meta,pose,radius_mm=3.5):
    """Group by unordered pair of distinct nets; greedily pair local neighbours.
    Shared rail groups are intentionally not made into one remote rigid block.
    """
    groups=defaultdict(list)
    for i,(c,m) in enumerate(zip(raw['comps'],meta)):
        pads=c['pads']
        if (not m['mobile'] or not re.fullmatch(r'(?:C|R|L|FB)\d+',m['ref'],re.I)
            or len(pads)!=2 or any(p['l']!=m['layer'] or p.get('hole') is not None for p in pads)):continue
        nets=tuple(sorted(p.get('net') or '' for p in pads))
        if not nets[0] or nets[0]==nets[1]:continue
        groups[(m['layer'],nets)].append(i)
    discovered=[];pairs=[]
    for (layer,nets),ids in sorted(groups.items()):
        if len(ids)<2:continue
        candidates=sorted((sum((pose[i][k]-pose[j][k])**2 for k in (0,1)),i,j)
                          for i,j in itertools.combinations(ids,2))
        used=set();selected=[]
        for d,i,j in candidates:
            if d>(radius_mm*MM)**2 or i in used or j in used:continue
            used.update((i,j));selected.append((i,j));pairs.append((i,j,nets))
        discovered.append({'layer':layer,'nets':nets,'members':[meta[i]['ref'] for i in ids],
                           'pairs':[[meta[i]['ref'],meta[j]['ref']] for i,j in selected],
                           'unpaired':[meta[i]['ref'] for i in ids if i not in used]})
    return pairs,discovered

def net_positions(raw,model,i):
    f=model.footprints[i]
    return {p['net']:f.pads[k].abs_position(f.x,f.y,f.angle_deg) for k,p in enumerate(raw['comps'][i]['pads'])}

def axis(p,nets):
    return tuple(p[nets[1]][k]-p[nets[0]][k] for k in (0,1))

def midpoint(p,nets):
    return tuple(round((p[nets[0]][k]+p[nets[1]][k])/2) for k in (0,1))

def aligned(raw,model,pair,tolerance_nm=2):
    i,j,nets=pair
    a,b=net_positions(raw,model,i),net_positions(raw,model,j)
    u,v=axis(a,nets),axis(b,nets)
    if u[0]*v[1]-u[1]*v[0] or u[0]*v[0]+u[1]*v[1]<=0:return False
    k=0 if abs(u[0])>=abs(u[1]) else 1
    if u[1-k] or v[1-k]:return False
    return abs(midpoint(a,nets)[k]-midpoint(b,nets)[k])<=tolerance_nm

def pair_distance(raw,model,pair):
    i,j,nets=pair;a,b=net_positions(raw,model,i),net_positions(raw,model,j)
    return sum(abs(a[n][k]-b[n][k]) for n in nets for k in (0,1))

def formation_candidates(raw,model,pair,current,gap,step_mm=.05,max_shift_mm=.5):
    """Both polarities are matched by net labels, not pad numbers. Generate
    compact parallel placements plus existing spacing, with local offsets."""
    i,j,nets=pair;step=round(step_mm*MM);span=round(max_shift_mm*MM/step)
    seen=set()
    # Keep same centres where possible, or align pad midpoints around the old average.
    centre=tuple(round((current[i][k]+current[j][k])/2) for k in (0,1))
    offsets=set(itertools.product((-2*step,-step,0,step,2*step),repeat=2))
    for d in range(-span,span+1):
        for e in (-step,0,step):
            offsets.add((d*step,e));offsets.add((e,d*step))
    for ri,rj in itertools.product((0,-90,-180,-270),repeat=2):
        restore(model,current);fi,fj=model.footprints[i],model.footprints[j]
        fi.set_angle(ri);fj.set_angle(rj)
        a,b=net_positions(raw,model,i),net_positions(raw,model,j);u,v=axis(a,nets),axis(b,nets)
        if u[0]*v[1]-u[1]*v[0] or u[0]*v[0]+u[1]*v[1]<=0:continue
        k=0 if abs(u[0])>=abs(u[1]) else 1;h=1-k
        if u[h] or v[h]:continue
        ai,aj=midpoint(a,nets),midpoint(b,nets)
        oi=tuple(ai[t]-current[i][t] for t in (0,1));oj=tuple(aj[t]-current[j][t] for t in (0,1))
        for sign in (-1,1):
            left,right=(fi,fj) if sign==1 else (fj,fi)
            # spacing between pad midpoints from opposing physical envelope edges.
            lm,rm=(ai,aj) if sign==1 else (aj,ai)
            minsep=(left.bbox[h+2]-lm[h])+(rm[h]-right.bbox[h])+gap
            existing=abs(ai[h]-aj[h])
            for sep in {max(1,minsep),max(1,minsep,existing)}:
                for dx,dy in sorted(offsets):
                    mid=(centre[0]+dx,centre[1]+dy)
                    pi=list(mid);pj=list(mid);pi[h]-=sign*(sep//2);pj[h]+=sign*(sep-sep//2)
                    poses=((i,(pi[0]-oi[0],pi[1]-oi[1],ri)),(j,(pj[0]-oj[0],pj[1]-oj[1],rj)))
                    # Bound per-component centre translations. The compacting/reorientation
                    # can move individual centres more than the block offset.
                    if any(sum((v[t]-current[n][t])**2 for t in (0,1))>(max_shift_mm*MM+abs(existing)+abs(minsep))**2 for n,v in poses):continue
                    if poses not in seen:seen.add(poses);yield poses
    restore(model,current)

def rigid_candidates(current,pair,step_mm=.05,max_shift_mm=.5):
    i,j,_=pair;step=round(step_mm*MM);span=round(max_shift_mm*MM/step)
    offsets={(0,0)}
    for d in range(-span,span+1):
        offsets.update(((d*step,0),(0,d*step),(d*step,d*step),(d*step,-d*step)))
    for dx,dy in sorted(offsets):
        for quarter in range(4):
            u=rigid_pose(current,i,(i,j),dx,dy,quarter)
            if u:yield u

def protected_pairs(meta,proposal):
    """Restore only verified aligned pairs declared by a V4.9 proposal."""
    byref={m['ref']:i for i,m in enumerate(meta)};out=[];used=set()
    for b in proposal.get('parallel_blocks',[]):
        if not b.get('aligned'):continue
        i,j=(byref[r] for r in b['refs'])
        if i==j or i in used or j in used or not all(meta[t]['mobile'] for t in (i,j)):
            raise ValueError('Invalid protected parallel block')
        used.update((i,j));out.append((i,j,tuple(b['nets'])))
    return out

def preserves_rigid_pair(current,candidate,pair):
    i,j,_=pair;a,b=current[i],current[j];x,y=candidate[i],candidate[j]
    q=((a[2]-x[2])%360)/90
    if abs(q-round(q))>1e-8 or (b[2]-y[2])%360!=(a[2]-x[2])%360:return False
    dx,dy=b[0]-a[0],b[1]-a[1]
    rotated=((dx,dy),(-dy,dx),(-dx,-dy),(dy,-dx))[round(q)%4]
    return (y[0]-x[0],y[1]-x[1])==rotated
