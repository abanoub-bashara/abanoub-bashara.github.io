// Separate the transparent shell from its mechanism, so each can hide its own
// rear edges without the enclosure hiding the actuator. The input is the
// existing STEP export in fishMeshes.js, stored as triangulated edge pairs.
function buildFishWire(lines) {
  const alignment=-.011, ca=Math.cos(alignment), sa=Math.sin(alignment);
  function layer(start,end,outer){
    const ids=new Map(), xyz=[], adj=[];
    function vertex(x,y,z){
      // Coordinates are integers between -5000 and 5000.
      const key=(x*16384+y)*16384+z;
      let i=ids.get(key);
      if(i===undefined){
        i=adj.length;
        ids.set(key,i);
        // Align the body to the reference profile, then use Z as the vertical
        // direction for the camera. This keeps the controls upright at home.
        xyz.push(x*ca+z*sa, z*ca-x*sa, -y);
        adj.push([]);
      }
      return i;
    }
    for(let i=start;i<end;i++){
      const l=lines[i], a=vertex(l[0],l[1],l[2]), b=vertex(l[3],l[4],l[5]);
      if(a!==b && !adj[a].includes(b)){adj[a].push(b);adj[b].push(a)}
    }
    const pts=new Float32Array(xyz), faces=[], edges=[];
    // Adjacent triangles share two endpoints. A smooth edge is needed only
    // when the triangles fall on the same side of it in the current projection.
    for(let a=0;a<adj.length;a++){
      for(const b of adj[a]){
        if(b<=a)continue;
        const ax=pts[3*a],ay=pts[3*a+1],az=pts[3*a+2];
        const dx=pts[3*b]-ax,dy=pts[3*b+1]-ay,dz=pts[3*b+2]-az;
        let first=-1,second=-1,nx,ny,nz,score=Infinity;
        for(const c of adj[a]){
          if(!adj[b].includes(c))continue;
          if(c>b) faces.push(a,b,c);
          const ux=pts[3*c]-ax,uy=pts[3*c+1]-ay,uz=pts[3*c+2]-az;
          const x=dy*uz-dz*uy, y=dz*ux-dx*uz, z=dx*uy-dy*ux;
          const norm=Math.sqrt(x*x+y*y+z*z);
          if(!norm)continue;
          if(first<0){first=c;nx=x/norm;ny=y/norm;nz=z/norm}
          else{
            const dot=(nx*x+ny*y+nz*z)/norm;
            if(dot<score){second=c;score=dot}
          }
        }
        const len=Math.sqrt(dx*dx+dy*dy+dz*dz);
        if(!outer&&len<19)continue;
        // Keep folds over ~35° on the shell and ~41° on the denser drives.
        const crease=score > (outer ? -.819 : -.755);
        edges.push(a,b,first,second,crease?1:0);
      }
    }
    return {pts,view:new Float32Array(pts.length),faces:Uint32Array.from(faces),edges:Int32Array.from(edges),outer};
  }
  // The export stores shell hardware first, the two drives next, then the tail flange.
  const driveStart=20680, flangeStart=136083;
  const layers=[
    layer(driveStart,flangeStart,false),
    layer(0,driveStart,true),
    layer(flangeStart,lines.length,true)
  ];
  return buildWireRenderer(layers);
}

// Lightweight display surface. The 16-bit data contains a vertex count,
// normalized XYZ coordinates in viewing order, then indexed triangles.
function buildUmeWire(buffer) {
  const count=new DataView(buffer).getUint16(0,true);
  const pts=Float32Array.from(new Int16Array(buffer,2,3*count));
  const faces=new Uint16Array(buffer,2+6*count);
  const map=new Map(),edges=[];
  function connect(a,b,c){
    if(a>b){const tmp=a;a=b;b=tmp}
    const key=a*count+b, k=map.get(key);
    if(k===undefined){
      map.set(key,edges.length);
      edges.push(a,b,c,-1,1);
      return;
    }
    const p=3*a,q=3*b,s=3*edges[k+2],t=3*c;
    const dx=pts[q]-pts[p],dy=pts[q+1]-pts[p+1],dz=pts[q+2]-pts[p+2];
    const x=pts[s]-pts[p],y=pts[s+1]-pts[p+1],z=pts[s+2]-pts[p+2];
    const u=pts[t]-pts[p],v=pts[t+1]-pts[p+1],w=pts[t+2]-pts[p+2];
    const nx=dy*z-dz*y,ny=dz*x-dx*z,nz=dx*y-dy*x;
    const mx=dy*w-dz*v,my=dz*u-dx*w,mz=dx*v-dy*u;
    const len=Math.sqrt((nx*nx+ny*ny+nz*nz)*(mx*mx+my*my+mz*mz));
    edges[k+3]=c;
    edges[k+4]=(nx*mx+ny*my+nz*mz)>-.64*len?1:0;
  }
  for(let i=0;i<faces.length;i+=3){
    const a=faces[i],b=faces[i+1],c=faces[i+2];
    connect(a,b,c);connect(b,c,a);connect(c,a,b);
  }
  return buildWireRenderer([{pts,view:new Float32Array(pts.length),faces,edges:Int32Array.from(edges),outer:true}],true);
}

function buildWireRenderer(layers,exo=false){
  let depth=new Float32Array(0);
  function draw(ctx,width,height,yaw,pitch,zoom){
    const cy=Math.cos(yaw),sy=Math.sin(yaw),cp=Math.cos(pitch),sp=Math.sin(pitch);
    let xmin=Infinity,ymin=Infinity,xmax=-Infinity,ymax=-Infinity;
    for(const {pts,view} of layers){
      for(let i=0;i<pts.length;i+=3){
        const x=pts[i],y=pts[i+1],z=pts[i+2],rx=x*cy+z*sy,rz=z*cy-x*sy,ry=rz*sp-y*cp;
        view[i]=rx;view[i+1]=ry;view[i+2]=y*sp+rz*cp;
        xmin=Math.min(xmin,rx);xmax=Math.max(xmax,rx);
        ymin=Math.min(ymin,ry);ymax=Math.max(ymax,ry);
      }
    }
    const scale=Math.min(width*.82/(xmax-xmin),height*.78/(ymax-ymin))*zoom;
    const ox=(width-(xmin+xmax)*scale)/2,oy=(height-(ymin+ymax)*scale)/2;
    const w=Math.ceil(width),h=Math.ceil(height);
    if(depth.length<w*h)depth=new Float32Array(w*h);
    for(const layer of layers){
      const {view,faces,edges,outer}=layer;
      for(let i=0;i<view.length;i+=3){
        view[i]=ox+scale*view[i];view[i+1]=oy+scale*view[i+1];view[i+2]*=scale;
      }
      depth.fill(-Infinity,0,w*h);
      fillDepth(view,faces,w,h,depth);
      strokeEdges(ctx,view,edges,w,h,depth,outer,scale);
    }
  }
  // Scan-convert the faces into a depth buffer only. No faces are painted.
  function fillDepth(v,f,w,h,depth){
    for(let i=0;i<f.length;i+=3){
      let a=f[i]*3,b=f[i+1]*3,c=f[i+2]*3,tmp;
      if(v[a+1]>v[b+1]){tmp=a;a=b;b=tmp}
      if(v[b+1]>v[c+1]){tmp=b;b=c;c=tmp}
      if(v[a+1]>v[b+1]){tmp=a;a=b;b=tmp}
      const top=v[a+1],bot=v[c+1],mid=v[b+1];
      const start=Math.max(0,Math.ceil(top)),stop=Math.min(h,Math.ceil(bot));
      if(start>=stop)continue;
      const dx=(v[c]-v[a])/(bot-top),dz=(v[c+2]-v[a+2])/(bot-top);
      const span=v[b]-v[a]-dx*(mid-top);
      if(Math.abs(span)<1e-6)continue;
      const slope=(v[b+2]-v[a+2]-dz*(mid-top))/span;
      for(let y=start;y<stop;y++){
        const x0=v[a]+dx*(y-top), z0=v[a+2]+dz*(y-top);
        const x1=x0+span*(y<mid?(y-top)/(mid-top):(bot-y)/(bot-mid));
        const left=Math.max(0,Math.ceil(Math.min(x0,x1))),right=Math.min(w,Math.ceil(Math.max(x0,x1)));
        let z=z0+slope*(left-x0);
        for(let k=y*w+left, end=y*w+right;k<end;k++,z+=slope)if(z>depth[k])depth[k]=z;
      }
    }
  }
  function strokeEdges(ctx,v,edges,w,h,depth,outer,scale){
    const paths=[new Path2D(),new Path2D()],ghost=new Path2D();
    const bias=outer ? Math.max(1.25,17*scale) : 1;
    for(let i=0;i<edges.length;i+=5){
      const a=edges[i]*3,b=edges[i+1]*3,c=edges[i+2]*3,d=edges[i+3]*3;
      const x=v[a],y=v[a+1],z=v[a+2],dx=v[b]-x,dy=v[b+1]-y,dz=v[b+2]-z;
      const contour=d>=0 && (dx*(v[c+1]-y)-dy*(v[c]-x))*(dx*(v[d+1]-y)-dy*(v[d]-x))>0;
      if(!contour&&!edges[i+4])continue;
      // Quiet short bevels and small perforations at the default exoskeleton scale.
      if(exo&&!contour&&dx*dx+dy*dy+dz*dz<5.3)continue;
      const length=Math.sqrt(dx*dx+dy*dy);
      if(length<(outer ? .04 : 1.7))continue;
      if((x<0&&v[b]<0)||(y<0&&v[b+1]<0)||(x>=w&&v[b]>=w)||(y>=h&&v[b+1]>=h))continue;
      const n=Math.ceil(length),path=paths[contour?1:0];
      if(outer && (contour || length>12)){
        ghost.moveTo(x,y);ghost.lineTo(x+dx,y+dy);
      }
      // Test the four surrounding samples so a steep edge isn't lost to
      // rounding. Merge consecutive visible samples into a single stroke.
      let from=-1;
      for(let j=0;j<n;j++){
        const t=(j+.5)/n,px=Math.floor(x+t*dx),py=Math.floor(y+t*dy);
        const k=py*w+px,near=z+t*dz+bias;
        const visible=px>=0&&px<w-1&&py>=0&&py<h-1&&
          (near>=depth[k]||near>=depth[k+1]||near>=depth[k+w]||near>=depth[k+w+1]);
        if(visible && from<0)from=j/n;
        if(from>=0&&(!visible||j===n-1)){
          const to=visible?1:j/n;
          path.moveTo(x+dx*from,y+dy*from);path.lineTo(x+dx*to,y+dy*to);from=-1;
        }
      }
    }
    ctx.lineCap='round';ctx.lineJoin='round';
    ctx.lineWidth=.8;ctx.strokeStyle=exo?'rgba(231,231,224,.18)':'rgba(231,231,224,.125)';ctx.stroke(ghost);
    ctx.lineWidth=exo ? .84 : outer ? .95 : .84;ctx.strokeStyle=outer?'#b5b5b1':'#767672';ctx.stroke(paths[0]);
    ctx.lineWidth=exo ? 1.08 : outer?1.25:1;ctx.strokeStyle=outer?'#eaeae5':'#a2a29f';ctx.stroke(paths[1]);
  }
  return draw;
}
