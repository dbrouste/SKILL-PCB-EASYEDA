"""Combine same-pose read-only PCB and physical-primitive snapshots (no edits)."""
import argparse,json,math
from pathlib import Path
from collections import Counter

def valid_bbox(b):
    if not isinstance(b,list) or len(b)!=4 or any(isinstance(x,bool) or not isinstance(x,(float,int)) or not math.isfinite(x) for x in b) or b[0]>=b[2] or b[1]>=b[3]:
        raise ValueError("Invalid measured bbox")
    return b

def close(a,b,tol=0.01):
    return abs(a-b)<=tol

def same_bbox(a,b):
    return all(close(x,y) for x,y in zip(valid_bbox(a),valid_bbox(b)))

def validate_component(c,p):
    ref=c["d"]
    if p.get("error"):raise ValueError(f"{ref}: {p['error']}")
    if p["id"]!=c["id"] or p["ref"]!=ref or p["l"]!=c["l"] or p["locked"]!=c["locked"] or not all(close(p[k],c[k]) for k in ("x","y","r")) or not same_bbox(p["full_bbox"],c["bbox"]):
        raise ValueError(f"{ref}: physical snapshot pose differs")
    def fingerprint(q):return (q["n"],q["l"],round(q["x"],2),round(q["y"],2))
    if Counter(map(fingerprint,p["padBoxes"]))!=Counter(map(fingerprint,c["pads"])):raise ValueError(f"{ref}: pad coordinates mismatch")
    ids=[q["id"] for q in p["physical"]+p["padBoxes"]]
    if len(ids)!=len(set(ids)) or any(not i.startswith(c["id"]) for i in ids):raise ValueError(f"{ref}: primitive identity mismatch")
    for q in p["padBoxes"]:
        b=valid_bbox(q["bbox"])
        if not (b[0]<=q["x"]<=b[2] and b[1]<=q["y"]<=b[3]):raise ValueError(f"{ref}: invalid pad bbox")
    for q in c["pads"]:
        if q.get("l")==12 or q.get("hole") is not None:
            matches=[z for z in p["padBoxes"] if fingerprint(z)==fingerprint(q)]
            if q.get("bbox") is None or not any(same_bbox(q["bbox"],z["bbox"]) for z in matches):
                raise ValueError(f"{ref}: through-pad bbox differs; re-export PCB")
    if not any(q["layer"]==48 for q in p["physical"]):raise ValueError(f"{ref}: no measured body")
    for q in p["physical"]:
        valid_bbox(q["bbox"])
        if q["layer"] not in (1,2,12,48,50,51,71):raise ValueError(f"{ref}: unknown physical layer")
    return p

def merge(g,rows):
    if not isinstance(rows,list):raise ValueError("Expected physical export list")
    by_id={r["id"]:r for r in rows}
    if len(by_id)!=len(rows) or set(by_id)!={c["id"] for c in g["comps"]}:raise ValueError("Component identity mismatch")
    for c in g["comps"]:
        c["physical_geometry"]=validate_component(c,by_id[c["id"]])
    return g

if __name__=="__main__":
    a=argparse.ArgumentParser(description=__doc__);a.add_argument("geometry",type=Path);a.add_argument("physical",type=Path);a.add_argument("--out",type=Path,required=True);v=a.parse_args()
    if v.out.resolve() in (v.geometry.resolve(),v.physical.resolve()):a.error("cannot overwrite input")
    g=json.loads(v.geometry.read_text(encoding="utf-8-sig"));p=json.loads(v.physical.read_text(encoding="utf-8-sig"))
    v.out.write_text(json.dumps(merge(g,p),separators=(",",":")),encoding="utf-8")
