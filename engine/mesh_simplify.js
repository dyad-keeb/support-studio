
function ptTriDist2(px,py,pz, ax,ay,az, bx,by,bz, cx,cy,cz){
  const abx=bx-ax, aby=by-ay, abz=bz-az, acx=cx-ax, acy=cy-ay, acz=cz-az, apx=px-ax, apy=py-ay, apz=pz-az;
  const d1=abx*apx+aby*apy+abz*apz, d2=acx*apx+acy*apy+acz*apz;
  let qx,qy,qz;
  if(d1<=0&&d2<=0){qx=ax;qy=ay;qz=az;}
  else{
    const bpx=px-bx,bpy=py-by,bpz=pz-bz; const d3=abx*bpx+aby*bpy+abz*bpz, d4=acx*bpx+acy*bpy+acz*bpz;
    if(d3>=0&&d4<=d3){qx=bx;qy=by;qz=bz;}
    else{
      const vc=d1*d4-d3*d2;
      if(vc<=0&&d1>=0&&d3<=0){const t=d1/(d1-d3); qx=ax+t*abx;qy=ay+t*aby;qz=az+t*abz;}
      else{
        const cpx=px-cx,cpy=py-cy,cpz=pz-cz; const d5=abx*cpx+aby*cpy+abz*cpz, d6=acx*cpx+acy*cpy+acz*cpz;
        if(d6>=0&&d5<=d6){qx=cx;qy=cy;qz=cz;}
        else{
          const vb=d5*d2-d1*d6;
          if(vb<=0&&d2>=0&&d6<=0){const t=d2/(d2-d6); qx=ax+t*acx;qy=ay+t*acy;qz=az+t*acz;}
          else{
            const va=d3*d6-d5*d4;
            if(va<=0&&(d4-d3)>=0&&(d5-d6)>=0){const t=(d4-d3)/((d4-d3)+(d5-d6)); qx=bx+t*(cx-bx);qy=by+t*(cy-by);qz=bz+t*(cz-bz);}
            else{const den=1/(va+vb+vc); const vv=vb*den, ww=vc*den; qx=ax+abx*vv+acx*ww; qy=ay+aby*vv+acy*ww; qz=az+abz*vv+acz*ww;}
          }
        }
      }
    }
  }
  const dx=px-qx,dy=py-qy,dz=pz-qz; return dx*dx+dy*dy+dz*dz;
}

export function buildField(v, h, bt) {
  const n = v.length/9;
  const mn=[1e9,1e9,1e9], mx=[-1e9,-1e9,-1e9];
  for(let i=0;i<v.length;i+=3) for(let d=0;d<3;d++){mn[d]=Math.min(mn[d],v[i+d]); mx[d]=Math.max(mx[d],v[i+d]);}
  const pad=3;
  const org=mn.map(x=>x-pad*h);
  const [nx,ny,nz]=mx.map((x,d)=>Math.ceil((x-mn[d])/h)+2*pad+1);
  const idx=(i,j,k)=>(k*ny+j)*nx+i;
  const dist=new Float32Array(nx*ny*nz).fill(Infinity);
  const R = 1.3*h;
  for(let t=0;t<n;t++){
    const b=t*9;
    const ax=v[b],ay=v[b+1],az=v[b+2],bx=v[b+3],by=v[b+4],bz=v[b+5],cx=v[b+6],cy=v[b+7],cz=v[b+8];
    const i0=Math.max(0,Math.floor((Math.min(ax,bx,cx)-R-org[0])/h)), i1=Math.min(nx-1,Math.ceil((Math.max(ax,bx,cx)+R-org[0])/h));
    const j0=Math.max(0,Math.floor((Math.min(ay,by,cy)-R-org[1])/h)), j1=Math.min(ny-1,Math.ceil((Math.max(ay,by,cy)+R-org[1])/h));
    const k0=Math.max(0,Math.floor((Math.min(az,bz,cz)-R-org[2])/h)), k1=Math.min(nz-1,Math.ceil((Math.max(az,bz,cz)+R-org[2])/h));
    for(let k=k0;k<=k1;k++){const pz=org[2]+k*h;
      for(let j=j0;j<=j1;j++){const py=org[1]+j*h;
        for(let i=i0;i<=i1;i++){const px=org[0]+i*h;
          const d2=ptTriDist2(px,py,pz,ax,ay,az,bx,by,bz,cx,cy,cz);
          const o=idx(i,j,k); if(d2<dist[o]) dist[o]=d2;
        }}}
  }
  for(let o=0;o<dist.length;o++) dist[o]=Math.sqrt(dist[o]);
  const blocked=new Uint8Array(nx*ny*nz);
  for(let o=0;o<blocked.length;o++) if(dist[o] < bt*h) blocked[o]=1;
  const outside=new Uint8Array(nx*ny*nz);
  const stack=[0]; outside[0]=1;
  while(stack.length){
    const o=stack.pop();
    const i=o%nx, j=Math.floor(o/nx)%ny, k=Math.floor(o/(nx*ny));
    if(i>0 && !outside[o-1] && !blocked[o-1]){outside[o-1]=1; stack.push(o-1);}
    if(i<nx-1 && !outside[o+1] && !blocked[o+1]){outside[o+1]=1; stack.push(o+1);}
    if(j>0 && !outside[o-nx] && !blocked[o-nx]){outside[o-nx]=1; stack.push(o-nx);}
    if(j<ny-1 && !outside[o+nx] && !blocked[o+nx]){outside[o+nx]=1; stack.push(o+nx);}
    if(k>0 && !outside[o-nx*ny] && !blocked[o-nx*ny]){outside[o-nx*ny]=1; stack.push(o-nx*ny);}
    if(k<nz-1 && !outside[o+nx*ny] && !blocked[o+nx*ny]){outside[o+nx*ny]=1; stack.push(o+nx*ny);}
  }
  const f=new Float32Array(nx*ny*nz);
  for(let o=0;o<f.length;o++){ let d=dist[o]; if(!isFinite(d)) d=3*h; f[o]= outside[o] ? Math.max(d,1e-4) : -Math.max(d,1e-4); }
  return { f, nx, ny, nz, org, h };
}

// Naive surface nets
export function surfaceNets(F){
  const {f,nx,ny,nz,org,h}=F;
  const idx=(i,j,k)=>(k*ny+j)*nx+i;
  const corner=[[0,0,0],[1,0,0],[1,1,0],[0,1,0],[0,0,1],[1,0,1],[1,1,1],[0,1,1]];
  const cubeEdges=[[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]];
  const cidx=(i,j,k)=>(k*(ny-1)+j)*(nx-1)+i;
  const cellVert=new Int32Array((nx-1)*(ny-1)*(nz-1)).fill(-1);
  const verts=[];
  for(let k=0;k<nz-1;k++) for(let j=0;j<ny-1;j++) for(let i=0;i<nx-1;i++){
    let mask=0; const fv=[];
    for(let c=0;c<8;c++){const val=f[idx(i+corner[c][0],j+corner[c][1],k+corner[c][2])]; fv.push(val); if(val<0) mask|=1<<c;}
    if(mask===0||mask===255) continue;
    let sx=0,sy=0,sz=0,cnt=0;
    for(const [a,b] of cubeEdges){
      if((fv[a]<0)===(fv[b]<0)) continue;
      let t=(0-fv[a])/(fv[b]-fv[a]); t=Math.max(0,Math.min(1,t));
      sx+=corner[a][0]+(corner[b][0]-corner[a][0])*t; sy+=corner[a][1]+(corner[b][1]-corner[a][1])*t; sz+=corner[a][2]+(corner[b][2]-corner[a][2])*t; cnt++;
    }
    cellVert[cidx(i,j,k)]=verts.length/3;
    verts.push(org[0]+(i+sx/cnt)*h, org[1]+(j+sy/cnt)*h, org[2]+(k+sz/cnt)*h);
  }
  const out=[];
  const quad=(a,b,c,d,flip)=>{ if(a<0||b<0||c<0||d<0) return; const P=(q)=>[verts[q*3],verts[q*3+1],verts[q*3+2]];
    const ps=flip?[P(a),P(d),P(c),P(b)]:[P(a),P(b),P(c),P(d)];
    out.push(...ps[0],...ps[1],...ps[2], ...ps[0],...ps[2],...ps[3]); };
  // For each grid edge between nodes, if sign changes, the 4 cells around it form a quad.
  for(let k=0;k<nz;k++) for(let j=0;j<ny;j++) for(let i=0;i<nx;i++){
    const s0=f[idx(i,j,k)]<0;
    // x edge
    if(i<nx-1 && j>0 && j<ny-1 && k>0 && k<nz-1){ const s1=f[idx(i+1,j,k)]<0; if(s0!==s1){
      quad(cellVert[cidx(i,j-1,k-1)], cellVert[cidx(i,j,k-1)], cellVert[cidx(i,j,k)], cellVert[cidx(i,j-1,k)], !s0); } }
    // y edge
    if(j<ny-1 && i>0 && i<nx-1 && k>0 && k<nz-1){ const s1=f[idx(i,j+1,k)]<0; if(s0!==s1){
      quad(cellVert[cidx(i-1,j,k-1)], cellVert[cidx(i,j,k-1)], cellVert[cidx(i,j,k)], cellVert[cidx(i-1,j,k)], s0); } }
    // z edge
    if(k<nz-1 && i>0 && i<nx-1 && j>0 && j<ny-1){ const s1=f[idx(i,j,k+1)]<0; if(s0!==s1){
      quad(cellVert[cidx(i-1,j-1,k)], cellVert[cidx(i,j-1,k)], cellVert[cidx(i,j,k)], cellVert[cidx(i-1,j,k)], !s0); } }
  }
  return Float32Array.from(out);
}

export function stats(v){
  const n=v.length/9; const edges=new Map(); const key=(i)=>Math.round(v[i]*1e4)+','+Math.round(v[i+1]*1e4)+','+Math.round(v[i+2]*1e4);
  let vol=0; const mn=[1e9,1e9,1e9], mx=[-1e9,-1e9,-1e9];
  for(let t=0;t<n;t++){const b=t*9; const ks=[key(b),key(b+3),key(b+6)];
    for(let q=0;q<9;q+=3) for(let d=0;d<3;d++){mn[d]=Math.min(mn[d],v[b+q+d]); mx[d]=Math.max(mx[d],v[b+q+d]);}
    for(let k=0;k<3;k++){const a=ks[k],c=ks[(k+1)%3];const e=a<c?a+'|'+c:c+'|'+a;edges.set(e,(edges.get(e)||0)+1);}
    vol += (v[b]*(v[b+4]*v[b+8]-v[b+5]*v[b+7]) - v[b+1]*(v[b+3]*v[b+8]-v[b+5]*v[b+6]) + v[b+2]*(v[b+3]*v[b+7]-v[b+4]*v[b+6]))/6;
  }
  let bnd=0,nm=0; for(const c of edges.values()){ if(c===1)bnd++; else if(c>2)nm++; }
  return {tris:n, bnd, nm, vol: vol.toFixed(1), bbox: mx.map((x,d)=>(x-mn[d]).toFixed(2)).join('x')};
}
// mesh_simplify.js - solve-time simplification for very dense (micro-textured) meshes.
//
// A mesh whose triangles are far smaller than a support tip carries detail no support can follow.
// For those meshes the solve runs on a simplified working copy: a signed distance field is sampled
// on a grid whose spacing is the feature scale (well below the tip diameter), the inside/outside
// sign comes from a flood fill around the surface band, and the surface is extracted with naive
// surface nets. Features below the grid spacing disappear, edges and silhouettes at or above it
// stay, and the result is closed. The viewport and the export keep the original mesh; contact tips
// are snapped back onto the original surface after the solve.

export const SIMPLIFY_MIN_TRIS = 150000;
export const SIMPLIFY_MIN_TRIS_PER_MM2 = 250;
export const SIMPLIFY_FEATURE_MM = 0.2;
const BAND_FRACTION = 0.5;
// Outward offset (mm) of the working surface, so supports built on it reach the outer envelope of
// the texture instead of its mid-surface.
export const SIMPLIFY_OUTSET_MM = 0.1;

export function meshSurfaceAreaMm2(v) {
  let area = 0;
  for (let b = 0; b + 8 < v.length; b += 9) {
    const ux = v[b + 3] - v[b], uy = v[b + 4] - v[b + 1], uz = v[b + 5] - v[b + 2];
    const wx = v[b + 6] - v[b], wy = v[b + 7] - v[b + 1], wz = v[b + 8] - v[b + 2];
    const cx = uy * wz - uz * wy, cy = uz * wx - ux * wz, cz = ux * wy - uy * wx;
    area += 0.5 * Math.sqrt(cx * cx + cy * cy + cz * cz);
  }
  return area;
}

/** Decide whether a mesh is dense enough to solve on a simplified copy. */
export function denseMeshInfo(v, opts = {}) {
  const tris = Math.floor((v ? v.length : 0) / 9);
  const minTris = opts.minTris ?? SIMPLIFY_MIN_TRIS;
  if (tris < minTris) return { dense: false, tris, trisPerMm2: null };
  const area = meshSurfaceAreaMm2(v);
  const dens = area > 0 ? tris / area : 0;
  return { dense: dens >= (opts.minTrisPerMm2 ?? SIMPLIFY_MIN_TRIS_PER_MM2), tris, trisPerMm2: dens, areaMm2: area };
}

/** Simplified closed working copy of a dense mesh. */
export function simplifyDenseMesh(v, opts = {}) {
  const h = opts.featureMm ?? SIMPLIFY_FEATURE_MM;
  const F = buildField(v, h, opts.bandFraction ?? BAND_FRACTION);
  const outset = opts.outsetMm ?? SIMPLIFY_OUTSET_MM;
  if (outset) for (let i = 0; i < F.f.length; i++) F.f[i] -= outset;
  return surfaceNets(F);
}
