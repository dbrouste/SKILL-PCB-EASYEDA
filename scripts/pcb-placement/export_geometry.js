// Read-only EasyEDA Pro API export, adapted from lceda-pcb-automation (MIT).
// Run in an active PCB, not a schematic. Native coordinates: mil, Y up.
// No document writes, no pour rebuild. Return result to JSON file.
const C = eda.pcb_PrimitiveComponent;
const out = {schema:"easyeda-placement-v1",units:"mil",coordinate_frame:"native_y_up",comps:[],tracks:[],arcs:[],vias:[],pours:[]};
for (const id of await C.getAllPrimitiveId()) {
  const c = await C.get(id);
  const pins = await C.getAllPinsByPrimitiveId(id);
  const b = await eda.pcb_Primitive.getPrimitivesBBox([id]);
  if (!b || !pins) throw new Error("Missing footprint geometry: "+id);
  const pads=[];
  for (const p of pins) {
    const q={n:p.padNumber,net:p.net,x:p.x,y:p.y,l:p.layer,rot:p.rotation,pad:p.pad,hole:p.hole};
    if(p.layer===12 || p.hole!=null){
      if(!p.primitiveId) throw new Error("Missing through-pad ID: "+id+"/"+p.padNumber);
      const pb=await eda.pcb_Primitive.getPrimitivesBBox([p.primitiveId]);
      if(!pb || ![pb.minX,pb.minY,pb.maxX,pb.maxY].every(Number.isFinite) || pb.minX>=pb.maxX || pb.minY>=pb.maxY)
        throw new Error("Missing through-pad bbox: "+id+"/"+p.padNumber);
      q.bbox=[pb.minX,pb.minY,pb.maxX,pb.maxY];
    }
    pads.push(q);
  }
  out.comps.push({id,d:c.designator,l:c.layer,x:c.x,y:c.y,r:c.rotation,locked:c.primitiveLock,
    bbox:[b.minX,b.minY,b.maxX,b.maxY],pads});
}
for (const [api,key] of [[eda.pcb_PrimitiveLine,"tracks"],[eda.pcb_PrimitiveArc,"arcs"]]) {
  for (const id of await api.getAllPrimitiveId()) {
    const t=await api.get(id);
    out[key].push({id,net:t.net,l:t.layer,x1:t.startX,y1:t.startY,x2:t.endX,y2:t.endY,w:t.lineWidth});
  }
}
for (const id of await eda.pcb_PrimitiveVia.getAllPrimitiveId()) {
  const v=await eda.pcb_PrimitiveVia.get(id);
  out.vias.push({id,net:v.net,x:v.x,y:v.y,hole:v.holeDiameter,dia:v.diameter});
}
for (const id of await eda.pcb_PrimitivePour.getAllPrimitiveId()) {
  const p=await eda.pcb_PrimitivePour.get(id);
  out.pours.push({id,net:p.net,l:p.layer});
}
return out;
