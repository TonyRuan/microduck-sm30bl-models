  // Printed material as a collection of uniformly weighted line segments,
  // arc length parametric exact first and second moments. Excludes supports.
  const box=[[Infinity,Infinity,Infinity],[-Infinity,-Infinity,-Infinity]];
  for(let tr=0;tr<bytes.readUInt32LE(80);tr++) for(let n=0;n<3;n++) for(let j=0;j<3;j++){
     const a=bytes.readFloatLE(84+tr*50+12+n*12+4*j);
     box[0][j]=Math.min(box[0][j],a); box[1][j]=Math.max(box[1][j],a);
  }
  const center=[110-(box[0][0]+box[1][0])/2,110-(box[0][1]+box[1][1])/2,-box[0][2]];
  const vmin=[Infinity,Infinity,Infinity],vmax=[-Infinity,-Infinity,-Infinity],pos=[0,0,0],u=[0,0,0],S=Array.from(u,()=>[0,0,0]);
  let w=0,segments=0,te=0,rel=false,active=false,kind;
  for(const ln of commands.split("\n")){
    if(ln.startsWith(';LAYER:'))active=true;
    if(ln.startsWith(';TYPE:'))kind=ln.slice(6).trim();
    if(ln.startsWith('M82'))rel=false;
    if(ln.startsWith('M83'))rel=true;
    if(ln.startsWith('G91'))throw Error("Relative xyz not supported");
    if(!/^(G0 |G1 |G92 )/.test(ln))continue;
    const prev=pos.slice();let de=0;
    for(const hit of ln.matchAll(/\b([XYZE])(-?[0-9.]+)/g)){
      const j="XYZE".indexOf(hit[1]),x=Number(hit[2]);
      if(j===3){de=rel?x:x-te;te=ln.startsWith("G92")||!rel?x:te+x;}
      else pos[j]=x-center[j]-(j===2?.5*trial.layer_height:0);
    }
    if(!active||de<=0||!(/ [XY][-0-9]/.test(ln))||ln.startsWith('G92')||!(/^(WALL-INNER|WALL-OUTER|SKIN|FILL|GAP-FILL|IRONING)$/.test(kind)))continue;
    w+=de;segments++;
    for(let j=0;j<3;j++){
      vmin[j]=Math.min(vmin[j],pos[j],prev[j]);vmax[j]=Math.max(vmax[j],pos[j],prev[j]);u[j]+=de*(pos[j]+prev[j])/2;
      for(let k=0;k<3;k++)S[j][k]+=de*((pos[j]+prev[j])*(pos[k]+prev[k])*.25+(pos[j]-prev[j])*(pos[k]-prev[k])/12);
    }
  }
  if(Math.abs(w-partLength)>1e-5)throw Error('Mismatch in deposited mass');
  const centroid_mm=u.map(x=>x/w),C=S.map((row,j)=>row.map((v,k)=>v/w-centroid_mm[j]*centroid_mm[k])),trace=C[0][0]+C[1][1]+C[2][2];
  const unit_inertia_m2=C.map((row,j)=>row.map((v,k)=>((j===k?trace:0)-v)*1e-6));
  const boundErr=box[0].map((x,i)=>Math.round(1000*((vmax[i]+vmin[i]-x-box[1][i])/2))/1000);
  result.moments={centroid_mm,unit_inertia_m2,segments,box,depositionBounds:[vmin,vmax],boundErr,filament_mm:w};
