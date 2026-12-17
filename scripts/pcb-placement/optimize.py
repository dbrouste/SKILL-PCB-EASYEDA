"""EasyEDA Pro placement adapter V1.2: read-only optimization proposals."""
import argparse
import contextlib
import hashlib
import io
import json
import math
import sys
import time
from pathlib import Path
from itertools import combinations
from enrich_geometry import validate_component
from cadmust.board_model import BoardModel, Footprint, Pad, Net, KeepOut
from cadmust.cost_function import CostState
from cadmust.annealer import SAConfig, run_sa

MIL = 25400  # nanometers
MM = 1000000

def number(x, label):
    if isinstance(x, bool) or not isinstance(x,(float,int)) or not math.isfinite(x):
        raise ValueError(f"{label}: finite number required")
    return x

def nm(x):
    return round(number(x,"coordinate")*MIL)

def rect(v):
    if not isinstance(v,list) or len(v)!=4:
        raise ValueError("Expected [xmin,ymin,xmax,ymax] in native mil")
    b=tuple(nm(x) for x in v)
    if b[0]>=b[2] or b[1]>=b[3]:
        raise ValueError("Invalid rectangle")
    return b

def bbox_local(b,x,y,r):
    # coords remain Y-up; CadMust stores angle=-native rotation.
    u,v=math.cos(math.radians(-r)),math.sin(math.radians(-r))
    pts=[((a-x)*u-(d-y)*v,(a-x)*v+(d-y)*u) for a,d in ((b[0],b[1]),(b[0],b[3]),(b[2],b[1]),(b[2],b[3]))]
    return (round(min(a for a,_ in pts)),round(min(b for _,b in pts)),
            round(max(a for a,_ in pts)),round(max(b for _,b in pts)))

def unwrap(raw):
    if "ok" in raw:
        if raw["ok"] is not True: raise ValueError("EasyEDA CLI export failed")
        raw=raw["value"]
    elif "success" in raw:
        if raw["success"] is not True: raise ValueError("Bridge export failed")
        raw=raw["result"]
    if raw.get("schema")!="easyeda-placement-v1" or raw.get("units")!="mil" or raw.get("coordinate_frame")!="native_y_up":
        raise ValueError("Expected easyeda-placement-v1 mil/native_y_up export")
    for k in ("comps","tracks","arcs","vias","pours"):
        if not isinstance(raw.get(k),list): raise ValueError(f"Missing list {k}")
    return raw

def build(raw, cfg):
    raw=unwrap(raw)
    if cfg.get("schema")!="placement-config-v1": raise ValueError("Invalid config schema")
    board=rect(cfg["board_bounds_mil"])
    ko=[rect(b) for b in cfg["keepouts_mil"]]
    mobile=cfg["movable_refs"]
    if not isinstance(mobile,list) or not mobile or any(not isinstance(x,str) for x in mobile) or len(set(mobile))!=len(mobile):
        raise ValueError("movable_refs must be a non-empty explicit list without duplicates")
    if (raw["tracks"] or raw["arcs"]) and cfg.get("allow_routed_preview") is not True:
        raise ValueError("Existing tracks/arcs: V1 refuses unless allow_routed_preview=true (proposals only)")
    gap=round(number(cfg["component_gap_mm"],"gap")*MM)
    edge=round(number(cfg["edge_clearance_mm"],"edge")*MM)
    if min(gap,edge)<0: raise ValueError("Negative clearance")
    bounds=(board[0]+edge,board[1]+edge,board[2]-edge,board[3]-edge)
    if bounds[0]>=bounds[2] or bounds[1]>=bounds[3]: raise ValueError("Edge clearance erases board")
    weights=cfg.get("net_weights",{})
    if not isinstance(weights,dict): raise ValueError("net_weights must be object")
    for k,w in weights.items():
        if number(w,k)<0: raise ValueError("Negative net weight")
    fps=[]; meta=[]; nets={}; codes={}; refs=set(); ids=set()
    def addpad(pads, name, px,py, idx):
        name=name or ""
        if not isinstance(name,str): raise ValueError("Non-string net")
        if name and name not in codes:
            k=len(codes)+1; codes[name]=k
            nets[k]=Net(k,name,[],False,float(weights.get(name,1)))
        nc=codes.get(name,0)
        if nc: nets[nc].pad_refs.append((idx,len(pads)))
        pads.append(Pad(nc,name,px,py))
    for c in raw["comps"]:
        ref=c["d"]; ident=c["id"]
        if not isinstance(ref,str) or not ref or ref in refs or not isinstance(ident,str) or not ident or ident in ids:
            raise ValueError("Missing or duplicate component reference/ID")
        refs.add(ref); ids.add(ident)
        if c["l"] not in (1,2): raise ValueError(f"{ref}: unsupported component side")
        x,y=nm(c["x"]),nm(c["y"]); orig=float(number(c["r"],"rotation"))%360
        orth=abs(orig/90-round(orig/90))<1e-8
        moving=ref in mobile
        if moving and (c.get("locked") not in (False,0) or type(c.get("locked")) not in (bool,int)):
            raise ValueError(f"{ref}: locked or unknown lock state")
        pins=c["pads"]
        if not isinstance(pins,list): raise ValueError(f"{ref}: pads missing")
        if any(p.get("l") not in (1,2,12) for p in pins):
            raise ValueError(f"{ref}: unknown pad layer")
        through_pins=[p for p in pins if p.get("l")==12 or p.get("hole") is not None]
        physical=c.get("physical_geometry")
        multi=[]
        if physical is not None:
            physical=validate_component(c,physical)
            multi=[q["bbox"] for q in physical["physical"] if q["layer"]==12]
        elif cfg.get("require_physical_geometry") is True:
            raise ValueError(f"{ref}: missing physical geometry; export with V1.2")
        through=bool(through_pins or multi)
        if moving and (not orth or through or not pins or any(p.get("l")!=c["l"] for p in pins)):
            raise ValueError(f"{ref}: V1 moves only orthogonal SMD footprints with known same-side pads")
        rot=orig if orth else 0.0 # fixed nonorthogonal footprint stays untouched; retain world bbox/pads
        if physical is not None:
            # Conservative union envelope of the actual body, leads and copper
            # on the mounting face. Do not include silkscreen, text or paste.
            pieces=[rect(q["bbox"]) for q in physical["physical"]+physical["padBoxes"]]
            b=(min(q[0] for q in pieces),min(q[1] for q in pieces),
               max(q[2] for q in pieces),max(q[3] for q in pieces))
        else:
            b=rect(c["bbox"])
        local=bbox_local(b,x,y,rot)
        rad=math.radians(-rot); cs,sn=math.cos(rad),math.sin(rad)
        pads=[]; idx=len(fps)
        for p in pins:
            dx,dy=nm(p["x"])-x,nm(p["y"])-y
            addpad(pads,p.get("net"),round(dx*cs-dy*sn),round(dx*sn+dy*cs),idx)
        f=Footprint(ref,idx,x,y,-rot,local[2]-local[0],local[3]-local[1],not moving,
                    pads,{p.net_code for p in pads if p.net_code},
                    cx_offset=(local[0]+local[2])//2,cy_offset=(local[1]+local[3])//2,
                    uuid_str=ident,is_front=c["l"]==1,clearance=gap,clearance_side=c["l"]==1)
        # Only through-pad envelopes occupy the opposite side. The API bbox
        # is authoritative: pad/hole tuple dimensions may not use consistent units.
        # The engine has no separate TH clearance ring, so inflate each rect once.
        th_world=[]
        for p in through_pins:
            if p.get("bbox") is None:
                raise ValueError(f"{ref} pad {p.get('n')}: missing through-pad bbox; re-export with V1.1")
            pb=rect(p["bbox"])
            if not pb[0]<=nm(p["x"])<=pb[2] or not pb[1]<=nm(p["y"])<=pb[3]:
                raise ValueError(f"{ref} pad {p.get('n')}: bbox not in absolute pad coordinates")
            th_world.append(pb)
        # Multi-layer shapes (e.g. mounting cut-outs) are also protected
        # across both faces rather than silently dropped from the model.
        th_world.extend(rect(q) for q in multi)
        for pb in th_world:
            inflated=(pb[0]-gap,pb[1]-gap,pb[2]+gap,pb[3]+gap)
            f.th_rects.append(bbox_local(inflated,x,y,rot))
        fps.append(f);meta.append({"id":ident,"ref":ref,"layer":c["l"],"x":x,"y":y,"rotation":orig,"engine_angle":f.angle_deg,"mobile":moving,"through":through,"th_world":th_world})
    unknown=set(mobile)-refs
    if unknown: raise ValueError(f"Unknown movable references: {sorted(unknown)}")
    # Vias are fixed electrical anchors, not mechanical components.
    via_ids=set()
    for v in raw["vias"]:
        ident=v["id"]
        if not isinstance(ident,str) or not ident or ident in via_ids: raise ValueError("Missing/duplicate via ID")
        via_ids.add(ident)
        if not v.get("net"): continue
        pads=[]; idx=len(fps)
        addpad(pads,v["net"],0,0,idx)
        fps.append(Footprint(f"@via:{ident}",idx,nm(v["x"]),nm(v["y"]),0,0,0,True,pads,{pads[0].net_code}))
    unknown_weights=set(weights)-set(codes)
    if unknown_weights: raise ValueError(f"Unknown net weights: {sorted(unknown_weights)}")
    model=BoardModel(fps,nets,*bounds,keepouts=[KeepOut(*b) for b in ko],
                     moveable_indices=[i for i,m in enumerate(meta) if m["mobile"]])
    return model,meta,ko,gap,raw

def overlap(a,b,gap=0):
    return min(a[2]+gap,b[2])>max(a[0]-gap,b[0]) and min(a[3]+gap,b[3])>max(a[1]-gap,b[1])

def violations(model,meta,ko,gap):
    bounds=(model.outline_xmin,model.outline_ymin,model.outline_xmax,model.outline_ymax)
    bad=[]
    for i,m in enumerate(meta):
        f=model.footprints[i]; b=f.bbox
        if not m["mobile"]:
            if (f.x,f.y,f.angle_deg)!=(m["x"],m["y"],m["engine_angle"]): bad.append(f"fixed:{m['ref']}")
            continue
        if b[0]<bounds[0] or b[1]<bounds[1] or b[2]>bounds[2] or b[3]>bounds[3]: bad.append(f"edge:{m['ref']}")
        if any(overlap(b,k) for k in ko): bad.append(f"keepout:{m['ref']}")
        if f.is_front!=(m["layer"]==1): bad.append(f"side:{m['ref']}")
        if abs(f.angle_deg/90-round(f.angle_deg/90))>1e-8: bad.append(f"rotation:{m['ref']}")
    for i,j in combinations(range(len(meta)),2):
        a,b=meta[i],meta[j]
        if not (a["mobile"] or b["mobile"]): continue
        bi,bj=model.footprints[i].bbox,model.footprints[j].bbox
        if a["layer"]==b["layer"]:
            conflict=overlap(bi,bj,gap)
        else:
            # Through-hole parts are fixed; independently test their measured
            # world pad rects, rather than their complete opposite-side body.
            conflict=(any(overlap(r,bj,gap) for r in a["th_world"]) or
                      any(overlap(bi,r,gap) for r in b["th_world"]))
        if conflict: bad.append(f"gap:{a['ref']}:{b['ref']}")
    return bad

def metrics(model):
    c=CostState(model,quiet=True)
    return {"hpwl_mm":c.hpwl/MM,"weighted_hpwl_mm":c.weighted_hpwl/MM}

def snapshot(model): return [(f.x,f.y,f.angle_deg) for f in model.footprints]

def restore(model,states):
    for f,(x,y,r) in zip(model.footprints,states): f.x=x; f.y=y; f.set_angle(r)

def optimize(raw,cfg,seed=42,iterations=100,starts=1):
    model,meta,ko,gap,raw=build(raw,cfg)
    initial=snapshot(model); before=metrics(model)
    bad=violations(model,meta,ko,gap)
    if bad: raise ValueError("Initial placement fails V1 model checks: "+", ".join(bad))
    t=time.perf_counter()
    with contextlib.redirect_stdout(io.StringIO()):
        result=run_sa(model,SAConfig(seed=seed,max_iterations=iterations,num_starts=starts,reheat_count=1))
    elapsed=time.perf_counter()-t
    proposed=metrics(model); bad=violations(model,meta,ko,gap)
    final_states=snapshot(model)
    for i in range(len(meta),len(model.footprints)):
        if final_states[i]!=initial[i]: bad.append(f"fixed_anchor:{model.footprints[i].reference}")
    # Keep initial as an admissible reference; never report regression as improvement.
    accepted=not bad and proposed["weighted_hpwl_mm"] < before["weighted_hpwl_mm"]-1e-6
    if not accepted: restore(model,initial)
    after=metrics(model)
    changes=[]
    for i,m in enumerate(meta):
        if not m["mobile"]: continue
        f=model.footprints[i]
        if (f.x,f.y,f.angle_deg)==initial[i]: continue
        changes.append({"id":m["id"],"ref":m["ref"],"layer":m["layer"],
                        "before":{"x":m["x"]/MIL,"y":m["y"]/MIL,"rotation":m["rotation"]},
                        "after":{"x":f.x/MIL,"y":f.y/MIL,"rotation":(-f.angle_deg)%360}})
    return {"schema":"placement-proposal-v1","adapter_version":"0.1.2","units":"mil","coordinate_frame":"native_y_up",
            "status":"improved" if accepted else "retained_initial","board_modified":False,
            "seed":seed,"iterations":iterations,"starts":starts,"moves_evaluated":result.total_moves,
            "runtime_seconds":round(elapsed,6),"before":before,"after":after,
            "candidate_before_rejection":proposed if not accepted else None,"candidate_violations":bad,
            "changes":changes,"existing_copper_preview":bool(raw["tracks"] or raw["arcs"]),
            "warnings":["HPWL estimates only; no DRC, copper clearance, routability, or actual loop validation.",
                        "Vias are fixed HPWL anchors; planes are not modeled. Existing copper may need rerouting.",
                        "Rectangular board/keepouts; physical body/lead/pad union envelopes when provided, otherwise original component bbox. Silkscreen not an assembly obstacle; no silkscreen DRC. Through-pad and multilayer boxes protected; no side changes."],
            "physical_geometry_count":sum(c.get("physical_geometry") is not None for c in raw["comps"]),
            "net_weights":cfg.get("net_weights",{})}

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("geometry",type=Path);ap.add_argument("config",type=Path)
    ap.add_argument("--out",type=Path,required=True);ap.add_argument("--seed",type=int,default=42)
    ap.add_argument("--iterations",type=int,default=100);ap.add_argument("--starts",type=int,default=1)
    a=ap.parse_args()
    if not 1<=a.iterations<=500 or not 1<=a.starts<=5: ap.error("iterations 1..500; starts 1..5")
    if a.out.suffix.lower()!=".json": ap.error("output must be a .json file")
    if a.out.resolve() in {a.geometry.resolve(),a.config.resolve()}: ap.error("output must not overwrite input")
    try:
        geo=a.geometry.read_bytes(); cfg=a.config.read_bytes()
        out=optimize(json.loads(geo.decode("utf-8-sig")),json.loads(cfg.decode("utf-8-sig")),a.seed,a.iterations,a.starts)
        out["geometry_sha256"]=hashlib.sha256(geo).hexdigest()
        out["config_sha256"]=hashlib.sha256(cfg).hexdigest()
        a.out.write_text(json.dumps(out,indent=2,ensure_ascii=False)+"\n",encoding="utf-8")
    except (ValueError,KeyError,TypeError,OSError) as e:
        print(f"ERROR: {e}",file=sys.stderr); return 2
    print(json.dumps({"status":out["status"],"before":out["before"],"after":out["after"],"changes":len(out["changes"]),"moves":out["moves_evaluated"],"runtime_s":out["runtime_seconds"]}))
    return 0

if __name__=="__main__": sys.exit(main())
