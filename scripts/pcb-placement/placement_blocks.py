"""Explicit, rigid analog-block moves, in native Y-up / engine-angle coordinates."""
import copy
from itertools import product
from optimize import MM

def extend_config(cfg,spec):
    if spec.get('schema')!='placement-blocks-v45':raise ValueError('Invalid block schema')
    added=spec['additional_movable_refs']
    if not isinstance(added,list) or len(set(added))!=len(added) or any(not isinstance(r,str) or not r for r in added):
        raise ValueError('Invalid additional movable refs')
    if set(added)&set(cfg['movable_refs']):raise ValueError('Additional refs must be distinct from baseline mobile refs')
    out=copy.deepcopy(cfg);out['movable_refs']+=added
    return out

def compile_blocks(meta,spec):
    refs={m['ref']:i for i,m in enumerate(meta)};out=[];names=set()
    for b in spec['blocks']:
        name=b['id'];members=b['members'];anchor=b['anchor']
        if not isinstance(name,str) or not name or name in names or not 2<=len(members)<=30 or len(set(members))!=len(members) or anchor not in members:
            raise ValueError('Invalid block identity/membership')
        names.add(name)
        ids=tuple(sorted(refs[r] for r in members))
        if any(not meta[i]['mobile'] for i in ids) or len({meta[i]['layer'] for i in ids})!=1:
            raise ValueError('Block contains fixed or mixed-side components')
        out.append((name,refs[anchor],ids))
    if not out or not set(spec['additional_movable_refs'])<= {meta[i]['ref'] for _,_,ids in out for i in ids}:
        raise ValueError('Block definition missing newly mobile refs')
    return out

def rigid_pose(current,anchor,members,dx,dy,quarter):
    """Rotate counterclockwise in native coordinates; engine angle is clockwise."""
    ax,ay,_=current[anchor];updates=[]
    for i in members:
        x,y,r=current[i];x-=ax;y-=ay
        xx,yy=((x,y),(-y,x),(-x,-y),(y,-x))[quarter%4]
        pose=(ax+xx+dx,ay+yy+dy,-((-r+90*quarter)%360))
        if pose!=current[i]:updates.append((i,pose))
    return tuple(updates)

def block_poses(current,blocks,step):
    if not 0<step<=MM:raise ValueError('Invalid block step')
    # Dense local cross plus diagonal steps, larger translations,
    # orthogonal rigid rotations about the declared anchor.
    shifts={(0,0)}
    shifts.update(product((-2*step,-step,0,step,2*step),repeat=2))
    shifts.update((d*step,0) for d in (-8,-6,-4,4,6,8))
    shifts.update((0,d*step) for d in (-8,-6,-4,4,6,8))
    seen=set()
    for name,anchor,members in blocks:
        for dx,dy in sorted(shifts):
            for q in range(4):
                updates=rigid_pose(current,anchor,members,dx,dy,q)
                if updates and updates not in seen:
                    seen.add(updates);yield name,updates
