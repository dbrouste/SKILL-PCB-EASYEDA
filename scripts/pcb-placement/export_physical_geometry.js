// Read-only physical primitive bbox enrichment for EasyEDA Pro 4.1+.
// Source records identify body/lead/copper primitive IDs. The PCB editor returns
// their absolute world bboxes; no hand-computed mirror/rotation or unit guesses.
const C=eda.pcb_PrimitiveComponent, P=eda.pcb_Primitive;
const cache=new Map();
const finite=b=>b && [b.minX,b.minY,b.maxX,b.maxY].every(Number.isFinite) && b.minX<b.maxX && b.minY<b.maxY;
const arr=b=>[b.minX,b.minY,b.maxX,b.maxY];
const out=[];
for(const id of await C.getAllPrimitiveId()){
  const c=await C.get(id), pins=await C.getAllPinsByPrimitiveId(id), f=c.getState_Footprint();
  try{
    if(!f?.uuid || !f?.libraryUuid) throw Error("missing footprint identity");
    const key=f.libraryUuid+":"+f.uuid;
    if(!cache.has(key)){
      const src=await eda.lib_Footprint.getDocumentSource(f.uuid,f.libraryUuid);
      if(!src) throw Error("missing footprint source");
      const rows=src.split(/\r?\n/).filter(Boolean).map(line=>{
        const i=line.indexOf("||");if(i<0)throw Error("unsupported source");
        return {head:JSON.parse(line.slice(0,i)),body:JSON.parse(line.slice(i+2).replace(/\|$/,""))};
      });
      cache.set(key,rows);
    }
    const rows=cache.get(key), shapeTypes=new Set(["FILL","POLY","LINE","ARC","REGION","RECT"]);
    // Extra geometry on physical layers not covered by the selected primitive
    // types is not silently dropped. Source pad IDs must match the actual pins.
    const padIds=new Set(rows.filter(r=>r.head.type==="PAD").map(r=>id+r.head.id));
    if(pins.length!==padIds.size || pins.some(p=>!padIds.has(p.primitiveId)))throw Error("footprint source/placed pad IDs differ");
    const physical=[], multi=[];
    for(const r of rows){
      const l=r.body.layerId,t=r.head.type;
      if(t==="PAD" || t==="ACTIVE_LAYER" || t==="ATTR" || t==="LAYER" || t==="LAYER_PHYS")continue;
      if(![1,2,12,48,50,51,71,11,14,47,52,53,54,55].includes(l))continue;
      if(!shapeTypes.has(t))throw Error("unsupported physical primitive "+t+" layer "+l);
      // Unclassified mechanical/model/outline layers require conservative fallback.
      if(![1,2,12,48,50,51,71].includes(l))throw Error("unclassified mechanical primitive on layer "+l);
      if(l===1||l===2){
        if(l===2)throw Error("mixed-face library copper requires explicit support");
      }
      const pid=id+r.head.id;
      const b=await P.getPrimitivesBBox([pid]);
      if(!finite(b))throw Error("missing physical primitive "+pid);
      const q={id:pid,layer:l,bbox:arr(b)};
      physical.push(q);if(l===12)multi.push(q.bbox);
    }
    if(!physical.some(q=>q.layer===48))throw Error("no component shape layer body");
    const padBoxes=[];
    for(const p of pins){
      const b=await P.getPrimitivesBBox([p.primitiveId]);
      if(!finite(b))throw Error("missing pad bbox "+p.primitiveId);
      const q=arr(b);
      if(p.x<q[0]||p.x>q[2]||p.y<q[1]||p.y>q[3])throw Error("pad bbox coordinates mismatch");
      padBoxes.push({n:p.padNumber,id:p.primitiveId,x:p.x,y:p.y,l:p.layer,bbox:q});
    }
    const full=await P.getPrimitivesBBox([id]);
    if(!finite(full))throw Error("missing original component bbox");
    out.push({id,ref:c.designator,footprint:f.name,footprint_uuid:f.uuid,x:c.x,y:c.y,r:c.rotation,l:c.layer,locked:c.primitiveLock,full_bbox:arr(full),physical,padBoxes,multi});
  }catch(e){out.push({id,ref:c.designator,footprint:f?.name,error:String(e)})}
}
return out;
