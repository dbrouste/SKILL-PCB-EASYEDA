"""Electrical placement proxies only: no copper reconstruction or field simulation."""
import math
from functools import lru_cache
from optimize import MIL,MM

def cross(a,b,c):
    return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])

def hull_area(points):
    """Convex envelope area (nm²); no signed cancellation on crossed paths."""
    pts=sorted(set(points))
    if len(pts)<3:return 0
    lower=[];upper=[]
    for hull,seq in ((lower,pts),(upper,reversed(pts))):
        for p in seq:
            while len(hull)>=2 and cross(hull[-2],hull[-1],p)<=0:hull.pop()
            hull.append(p)
    h=lower[:-1]+upper[:-1]
    return abs(sum(a[0]*b[1]-a[1]*b[0] for a,b in zip(h,h[1:]+h[:1])))/2

def point_segment(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    t=max(0,min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy))) if a!=b else 0
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)

def segment_distance(a,b,c,d):
    x,y,z,w=cross(a,b,c),cross(a,b,d),cross(c,d,a),cross(c,d,b)
    if x*y<0 and z*w<0:return 0.
    return min(point_segment(a,c,d),point_segment(b,c,d),point_segment(c,a,b),point_segment(d,a,b))

class Electrical:
    def __init__(self,raw,model,meta,spec):
        if spec.get('schema')!='placement-electrical-v3':raise ValueError('Invalid electrical schema')
        self.metrics=[];self.ids=set();self.meta=meta;self.separation_info=[]
        pads={}
        for i,c in enumerate(raw['comps']):
            for j,p in enumerate(c['pads']):pads.setdefault((c['d'],str(p['n'])),[]).append((i,j))
        def pad(p):
            refs=pads.get((p[0],str(p[1])),[])
            if len(refs)!=1:raise ValueError('Unknown or ambiguous electrical pad '+str(p))
            return refs[0]
        def net(p):return model.footprints[p[0]].pads[p[1]].net_code
        def edge(pair):
            a,b=map(pad,pair)
            if a==b or not net(a) or net(a)!=net(b):raise ValueError('Electrical edge must join distinct same-net pads')
            return a,b
        def add(m,kind,deps,fn,unit,scale):
            name=m['id'];weight=float(m.get('weight',1))
            if not name or name in self.ids or not math.isfinite(weight) or weight<=0:raise ValueError('Electrical metric IDs/weights invalid')
            if not any(meta[p[0]]['mobile'] for p in deps):raise ValueError('Metric must include an allowed mobile pad')
            self.ids.add(name); self.metrics.append((name,kind,set(deps),fn,unit,scale,weight))
        for m in spec.get('loops',[]):
            ps=tuple(map(pad,m['pads']))
            # A loop alternates external same-net connections and internal devices.
            # Require explicit sequence with only same-net or same-device edges.
            if len(ps)<4 or len(set(ps))!=len(ps):raise ValueError('Loop needs at least 4 distinct pads')
            for a,b in zip(ps,ps[1:]+ps[:1]):
                if a[0]!=b[0] and (not net(a) or net(a)!=net(b)):raise ValueError('Loop crosses nets outside component')
            add(m,'loop_envelope',ps,lambda at,ps=ps:hull_area([at(p) for p in ps]),'mm2',MM*MM)
        for m in spec.get('critical_links',[]):
            a,b=edge(m['pads'])
            add(m,'critical_link',(a,b),lambda at,a=a,b=b:abs(at(a)[0]-at(b)[0])+abs(at(a)[1]-at(b)[1]),'mm',MM)
        for m in spec.get('return_access',[]):
            p=pad(m['pad']);name=m['net']
            if not net(p) or model.nets[net(p)].net_name!=name:raise ValueError('Return pad net mismatch')
            via=tuple((round(v['x']*MIL),round(v['y']*MIL)) for v in raw.get('vias',[]) if v['net']==name)
            if not via:raise ValueError('No existing same-net via for '+m['id'])
            # Coordinates use the native editor frame.
            @lru_cache(maxsize=8192)
            def nearest(xy,via=via):
                return min(abs(xy[0]-x)+abs(xy[1]-y) for x,y in via)
            add(m,'return_via_access',(p,),lambda at,p=p,nearest=nearest:nearest(at(p)),'mm',MM)
        for m in spec.get('separation',[]):
            a,b=edge(m['sensitive']);other=tuple(edge(e) for e in m['aggressors'])
            if not other or any(net(a)==net(c) for c,d in other):raise ValueError('Separation needs other-net aggressors')
            target=float(m['target_mm'])*MM
            if not math.isfinite(target) or target<=0:raise ValueError('Invalid separation target')
            def distance(at,a=a,b=b,other=other):
                return min(segment_distance(at(a),at(b),at(c),at(d)) for c,d in other)
            def deficit(at,distance=distance,target=target):
                return max(0.,target-distance(at))
            self.separation_info.append((m['id'],target,distance))
            add(m,'separation_deficit',(a,b)+tuple(p for e in other for p in e),deficit,'mm',MM)
        if not self.metrics:raise ValueError('No electrical metrics')
    def values(self,at):
        return [m[3](at) for m in self.metrics]
    def affected(self,ids):return [j for j,m in enumerate(self.metrics) if any(p[0] in ids for p in m[2])]
    def score(self,values,baseline):
        return sum(m[6]*v/max(m[5],b) for m,v,b in zip(self.metrics,values,baseline))
    def report(self,initial,start,after):
        return [{'id':m[0],'kind':m[1],'unit':m[4],'weight':m[6],'initial':a/m[5],'start':b/m[5],'after':c/m[5]} for m,a,b,c in zip(self.metrics,initial,start,after)]

    def separation_report(self,initial,start,after):
        return [{"id":name,"target_mm":target/MM,"initial_mm":fn(initial)/MM,
                 "start_mm":fn(start)/MM,"after_mm":fn(after)/MM}
                for name,target,fn in self.separation_info]
