"""Grid routing preview; no EasyEDA writes, no fabrication claim."""
import heapq,math,itertools
from collections import defaultdict,Counter
from optimize import MIL,MM,rect,nm
from optimize_groups import positions

def rotate_xy(x,y,angle):
    r=round(angle/90)%4
    return ((x,y),(-y,x),(-x,-y),(y,-x))[r]

def pad_geometry(raw,model):
    """Match via number + position + layer (duplicate EP pad numbers allowed)."""
    result=[]
    for i,c in enumerate(raw['comps']):
        f=model.footprints[i]; boxes=c.get('physical_geometry',{}).get('padBoxes')
        if boxes is None:raise ValueError('V4 requires measured pad boxes: '+c['d'])
        delta=(-f.angle_deg-float(c['r']))%360 if abs(float(c['r'])/90-round(float(c['r'])/90))<1e-8 else 0
        for j,p in enumerate(c['pads']):
            matches=[b for b in boxes if str(b['n'])==str(p['n']) and abs(b['x']-p['x'])<.001 and abs(b['y']-p['y'])<.001 and b['l']==p['l']]
            if len(matches)!=1:raise ValueError('Pad box mismatch: '+c['d']+' '+str(p['n']))
            box=matches[0]['bbox']
            x,y=f.pads[j].abs_position(f.x,f.y,f.angle_deg)
            pts=[rotate_xy(nm(a)-nm(p['x']),nm(b)-nm(p['y']),delta) for a,b in itertools.product((box[0],box[2]),(box[1],box[3]))]
            bb=(x+min(a for a,b in pts),y+min(b for a,b in pts),x+max(a for a,b in pts),y+max(b for a,b in pts))
            layers=(0,1) if p['l']==12 or p.get('hole') is not None else (p['l']-1,)
            result.append((str(c['d'])+':'+str(p['n'])+':'+str(j),p.get('net') or '',(x,y),bb,layers))
    return result

def mst_edges(pads):
    """Deterministic Manhattan Prim tree on terminal centers."""
    if len(pads)<2:return []
    seen={0};edges=[]
    while len(seen)<len(pads):
        _,i,j=min((abs(pads[i][2][0]-pads[j][2][0])+abs(pads[i][2][1]-pads[j][2][1]),i,j) for i in seen for j in range(len(pads)) if j not in seen)
        seen.add(j);edges.append((pads[i],pads[j]))
    return edges

class Grid:
    def __init__(self,raw,model,cfg,spec):
        if spec.get('schema')!='placement-routing-v4':raise ValueError('Invalid routing schema')
        self.pitch=round(float(spec['pitch_mm'])*MM)
        self.width=round(float(spec['trace_width_mm'])*MM)
        self.clear=round(float(spec['clearance_mm'])*MM)
        self.via_d=round(float(spec['via_diameter_mm'])*MM)
        self.via_penalty=float(spec['via_penalty_mm'])*MM/self.pitch
        self.bottom_weight=float(spec.get('bottom_weight',1.3))
        self.max_expansions=int(spec.get('max_expansions',30000))
        if not (50000<=self.pitch<=500000 and 0<self.width and 0<=self.clear and self.via_d>=self.width and self.via_penalty>0 and 1<=self.bottom_weight<=5 and self.max_expansions>0):raise ValueError('Invalid routing dimensions or bounds')
        self.origin=(model.outline_xmin,model.outline_ymin)
        self.nx=(model.outline_xmax-self.origin[0])//self.pitch+1;self.ny=(model.outline_ymax-self.origin[1])//self.pitch+1
        self.n=self.nx*self.ny
        if self.n>500000:raise ValueError('Grid exceeds size limit')
        self.block=[defaultdict(set),defaultdict(set)]
        self.vblock=set();self.bridges=defaultdict(set);self.pads=pad_geometry(raw,model)
        self.padcells={}
        self.reserve=[defaultdict(set),defaultdict(set)]
        self.vreserve=defaultdict(set)
        grow=self.width/2+self.clear+self.pitch/2
        vgrow=self.via_d/2+self.clear+self.pitch/2
        # Pad obstacles on copper layers, not mechanical body: tracks may pass under SMD bodies.
        for pid,net,xy,bb,layers in self.pads:
            occupied=self.cells(bb,0)
            self.padcells[pid]=tuple(l*self.n+c for l in layers for c in occupied)
            self.add_obstacle(bb,layers,net,grow,vgrow)
            if len(layers)==2 and net:
                for c in occupied:self.bridges[c].add(net)
        for v in raw['vias']:
            dia=nm(v['dia']);x,y=nm(v['x']),nm(v['y']);r=dia/2
            bb=(x-r,y-r,x+r,y+r);net=v.get('net') or ''
            self.add_obstacle(bb,(0,1),net,grow,vgrow)
            # Reuse of existing via only at grid nodes inside circular copper.
            if net:
                for c in self.cells(bb,0):
                    xx,yy=self.xy(c)
                    if (xx-x)**2+(yy-y)**2<=r*r:self.bridges[c].add(net)
        for b in cfg['keepouts_mil']:
            self.add_obstacle(rect(b),(0,1),'',grow,vgrow)
        self.margin=math.ceil((self.width/2+self.pitch/2)/self.pitch)
        self.vmargin=math.ceil((self.via_d/2+self.pitch/2)/self.pitch)
    def xy(self,c):return self.origin[0]+c%self.nx*self.pitch,self.origin[1]+c//self.nx*self.pitch
    def cells(self,bb,expand):
        x0,y0=self.origin;p=self.pitch
        a=max(0,math.ceil((bb[0]-expand-x0)/p));b=min(self.nx-1,math.floor((bb[2]+expand-x0)/p))
        c=max(0,math.ceil((bb[1]-expand-y0)/p));d=min(self.ny-1,math.floor((bb[3]+expand-y0)/p))
        return [y*self.nx+x for y in range(c,d+1) for x in range(a,b+1)]
    def add_obstacle(self,bb,layers,net,grow,vgrow):
        for c in self.cells(bb,grow):
            for l in layers:self.block[l][c].add(net)
        self.vblock.update(self.cells(bb,vgrow))
    def interior(self,c,margin):
        x,y=c%self.nx,c//self.nx
        return margin<=x<self.nx-margin and margin<=y<self.ny-margin
    def free(self,l,c,net,include_reserve=True):
        return self.interior(c,self.margin) and not (self.block[l].get(c,set())-{net}) and (not include_reserve or not (self.reserve[l].get(c,set())-{net}))
    def via(self,c,net,include_reserve=True):
        if net in self.bridges.get(c,()) and self.free(0,c,net,include_reserve) and self.free(1,c,net,include_reserve):return 'existing'
        if not self.interior(c,self.vmargin) or c in self.vblock:return None
        if include_reserve and self.vreserve.get(c,set())-{net}:return None
        if self.free(0,c,net,include_reserve) and self.free(1,c,net,include_reserve):return 'new'
        return None
    def search(self,a,b,net,reserved=True):
        starts=[k for k in self.padcells[a[0]] if self.free(k//self.n,k%self.n,net,reserved)]
        goals={k for k in self.padcells[b[0]] if self.free(k//self.n,k%self.n,net,reserved)}
        if not starts or not goals:return None,'pad_access'
        # Goal bounding rectangle ignoring layer is an admissible lower bound.
        gx=[(q%self.n)%self.nx for q in goals];gy=[(q%self.n)//self.nx for q in goals]
        xmin,xmax,ymin,ymax=min(gx),max(gx),min(gy),max(gy)
        def h(c):
            x,y=c%self.nx,c//self.nx
            return max(0,xmin-x,x-xmax)+max(0,ymin-y,y-ymax)
        dist={k:0 for k in starts};prev={};heap=[(h(k%self.n),0,k) for k in starts];heapq.heapify(heap);count=0
        while heap:
            _,g,u=heapq.heappop(heap)
            if g!=dist[u]:continue
            if u in goals:
                path=[u]
                while u in prev:u=prev[u];path.append(u)
                return path[::-1],'ok'
            count+=1
            if count>=self.max_expansions:return None,'budget'
            l,c=divmod(u,self.n);x,y=c%self.nx,c//self.nx
            candidates=[]
            if x>0:candidates.append((l,c-1,1))
            if x+1<self.nx:candidates.append((l,c+1,1))
            if y>0:candidates.append((l,c-self.nx,1))
            if y+1<self.ny:candidates.append((l,c+self.nx,1))
            via=self.via(c,net,reserved)
            if via:candidates.append((1-l,c,0.15 if via=='existing' else self.via_penalty))
            for ll,cc,w in candidates:
                if not self.free(ll,cc,net,reserved):continue
                if ll==l and l==1:w*=self.bottom_weight
                v=ll*self.n+cc;ng=g+w
                if ng<dist.get(v,math.inf):
                    dist[v]=ng;prev[v]=u;heapq.heappush(heap,(ng+h(cc),ng,v))
        return None,'no_path'
    def mark(self,path,net):
        # Square conservative reservations (trace/trace and trace/via).
        for k in path:
            l,c=divmod(k,self.n);x,y=self.xy(c);bb=(x,y,x,y)
            for q in self.cells(bb,self.width+self.clear+self.pitch/2):self.reserve[l][q].add(net)
            for q in self.cells(bb,(self.width+self.via_d)/2+self.clear+self.pitch/2):self.vreserve[q].add(net)
        for a,b in zip(path,path[1:]):
            if a//self.n!=b//self.n and self.via(a%self.n,net,False)=='new':
                x,y=self.xy(a%self.n);bb=(x,y,x,y)
                for q in self.cells(bb,(self.width+self.via_d)/2+self.clear+self.pitch/2):
                    for l in (0,1):self.reserve[l][q].add(net)
                for q in self.cells(bb,self.via_d+self.clear+self.pitch/2):self.vreserve[q].add(net)
    def details(self,path,net):
        top=bottom=new=existing=0
        for a,b in zip(path,path[1:]):
            if a//self.n!=b//self.n:
                if self.via(a%self.n,net,False)=='existing':existing+=1
                else:new+=1
            elif a//self.n==0:top+=1
            else:bottom+=1
        return {'top_mm':top*self.pitch/MM,'bottom_mm':bottom*self.pitch/MM,'new_via_transitions':new,'existing_transitions':existing}

def proper_cross(a,b,c,d):
    def cross(p,q,r):return (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
    return cross(a,b,c)*cross(a,b,d)<0 and cross(c,d,a)*cross(c,d,b)<0

def evaluate(raw,model,cfg,spec,reference_demands=None,independent_only=False):
    grid=Grid(raw,model,cfg,spec)
    bynet=defaultdict(list)
    for p in grid.pads:
        if p[1]:bynet[p[1]].append(p)
    exclude=set(spec.get('plane_nets',[]))
    if exclude-set(bynet):raise ValueError('Unknown excluded plane net')
    priorities=spec.get('priority_nets',[])
    if len(set(priorities))!=len(priorities) or set(priorities)-set(bynet):raise ValueError('Invalid priority list')
    ordered=sorted((n for n in bynet if n not in exclude),key=lambda n:(priorities.index(n) if n in priorities else len(priorities),n))
    if reference_demands is None:
        edges=[(n,a,b) for n in ordered for a,b in mst_edges(bynet[n])]
    else:
        padmap={p[0]:p for p in grid.pads}
        edges=[(n,padmap[a],padmap[b]) for n,a,b in reference_demands]
        if any(a[1]!=n or b[1]!=n for n,a,b in edges):raise ValueError('Demand net mismatch')
    crossings=sum(proper_cross(a[2],b[2],c[2],d[2]) for (n,a,b),(m,c,d) in itertools.combinations(edges,2) if n!=m and set(a[4])&set(b[4])&set(c[4])&set(d[4]))
    # All selected pad-to-pad demands attempt routing independently, then
    # sequentially with reservations. Each run on the same ordered edges.
    unique_pads={p[0]:p for _,a,b in edges for p in (a,b)}
    blocked_pads=[pid for pid,p in unique_pads.items() if not any(grid.free(k//grid.n,k%grid.n,p[1],False) for k in grid.padcells[pid])]
    def run(reserved):
        records=[];usage=[defaultdict(set),defaultdict(set)]
        for n,a,b in edges:
            path,status=grid.search(a,b,n,reserved)
            r={'net':n,'a':a[0],'b':b[0],'status':status}
            if path is not None:
                r.update(grid.details(path,n))
                r['path_grid']=path
                for k in path:
                    l,c=divmod(k,grid.n)
                    usage[l][c].add(n)
                if reserved:grid.mark(path,n)
            records.append(r)
        totals={k:round(sum(r.get(k,0) for r in records),6) for k in ('top_mm','bottom_mm','new_via_transitions','existing_transitions')}
        return dict(totals,demands=len(records),connected=sum(r['status']=='ok' for r in records),failures=dict(Counter(r['status'] for r in records if r['status']!='ok')),shared_center_cells=sum(len(v)>1 for u in usage for v in u.values()),peak_center_demand=max((len(v) for u in usage for v in u.values()),default=0),links=records)
    independent=run(False);sequential=None if independent_only else run(True)
    return {'crossings_projected':crossings,'independent':independent,'sequential':sequential,'excluded_plane_nets':sorted(exclude),
            'reference_demands':[(n,a[0],b[0]) for n,a,b in edges],'blocked_pads':blocked_pads,'grid_origin_nm':grid.origin,'pitch_nm':grid.pitch,'grid':[grid.nx,grid.ny],'pad_count':len(grid.pads),'board_modified':False,
            'plane_continuity':'not_evaluated: copper polygons unavailable; no plane routing model',
            'existing_copper':'rip-up preview: original tracks/arcs ignored, existing vias fixed'}

def pad_via_proximity(raw,model,clearance_mm):
    """Potential overlap/clearance flags: measured pad rectangle vs via disc.
    Not DRC: exported via layer spans, exact pad curves and copper are absent.
    """
    limit=clearance_mm*MM;out=[]
    for pid,net,xy,b,layers in pad_geometry(raw,model):
        for v in raw['vias']:
            if net and net==v.get('net'):continue
            x,y=nm(v['x']),nm(v['y']);r=nm(v['dia'])/2
            d=math.hypot(max(b[0]-x,x-b[2],0),max(b[1]-y,y-b[3],0))-r
            if d<limit:out.append({'pad':pid,'pad_net':net,'via':v['id'],'via_net':v.get('net'),'bbox_disc_gap_mm':d/MM,'potential_overlap':d<0})
    return out
