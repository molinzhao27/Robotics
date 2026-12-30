// Orthographic fallback for embedded file viewers without a GPU context.
// It uses the identical scene graph, indexed triangles, normals and joint transforms.
import { Matrix4, Vector3 } from 'three';

export function softwareRenderer(floor) {
  const canvas=document.createElement('canvas');
  const ctx=canvas.getContext('2d');
  const plane=document.createElement('canvas'), pixels=plane.getContext('2d');
  const view=new Matrix4(), projected=new Vector3();
  let frame, depth, scratch=new Float32Array(0), width=0,height=0;
  let targetWidth=0,targetHeight=0;
  function setSize(w,h) {
    targetWidth=w;targetHeight=h;
    canvas.style.width=w+'px';
    canvas.style.height=h+'px';
  }
  function allocate(fast) {
    const r=Math.min(fast?1:2,Math.sqrt((fast?340000:1700000)/(targetWidth*targetHeight)));
    const w=Math.max(2,Math.floor(targetWidth*r)), h=Math.max(2,Math.floor(targetHeight*r));
    if(width===w && height===h)return;
    width=canvas.width=plane.width=w;
    height=canvas.height=plane.height=h;
    frame=pixels.createImageData(width,height);
    depth=new Float32Array(width*height);
  }
  function render(scene,camera,fast=false) {
    if(!targetWidth||!targetHeight)return;
    allocate(fast);
    camera.updateMatrixWorld();
    scene.updateMatrixWorld();
    depth.fill(-1e8);
    const rgba=frame.data;
    rgba.fill(0);
    const scale=width*camera.zoom/(camera.right-camera.left);
    const cx=width/2-.5, cy=height/2-.5;
    scene.traverseVisible(obj=>{
      if(!obj.isMesh || obj===floor) return;
      const geo=obj.geometry;
      const vertices=geo.attributes.position.array;
      const normals=geo.attributes.normal.array;
      const idx=geo.index?.array, len=idx?idx.length:vertices.length/3;
      const m=view.multiplyMatrices(camera.matrixWorldInverse,obj.matrixWorld).elements;
      const e=obj.matrixWorld.elements;
      // Desk thickness uses a scaled box. Normalize its orthogonal basis
      // so changing the dimensions doesn't saturate the lighting.
      const sx=1/Math.hypot(e[0],e[1],e[2]),sy=1/Math.hypot(e[4],e[5],e[6]),sz=1/Math.hypot(e[8],e[9],e[10]);
      const n=vertices.length/3;
      if(scratch.length<n*4)scratch=new Float32Array(n*4);
      const v=scratch;
      const color=obj.material.color.getHex();
      const red=color>>16, green=(color>>8)&255, blue=color&255;
      for(let i=0,k=0;i<vertices.length;i+=3,k+=4){
        const x=vertices[i], y=vertices[i+1], z=vertices[i+2];
        v[k]=cx+scale*(m[0]*x+m[4]*y+m[8]*z+m[12]);
        v[k+1]=cy-scale*(m[1]*x+m[5]*y+m[9]*z+m[13]);
        v[k+2]=m[2]*x+m[6]*y+m[10]*z+m[14];
        const a=normals[i]*sx, b=normals[i+1]*sy, c=normals[i+2]*sz;
        const nx=e[0]*a+e[4]*b+e[8]*c, ny=e[1]*a+e[5]*b+e[9]*c, nz=e[2]*a+e[6]*b+e[10]*c;
        const rim=1-Math.max(0,m[2]*a+m[6]*b+m[10]*c);
        v[k+3]=.63+.155*nz+.235*Math.max(-.38*nx-.56*ny+.74*nz,0)
          +.16*Math.max(.66*nx+.65*ny+.31*nz,0)
          +.115*Math.max(.94*nx-.32*ny,0)+.076*rim*rim*rim*rim;
      }
      for(let i=0;i<len;i+=3) {
        const a=(idx?idx[i]:i)*4, b=(idx?idx[i+1]:i+1)*4, c=(idx?idx[i+2]:i+2)*4;
        const x0=v[a], y0=v[a+1], x1=v[b],y1=v[b+1], x2=v[c],y2=v[c+1];
        const dx=x1-x0,dy=y1-y0,ex=x2-x0,ey=y2-y0;
        const det=dx*ey-dy*ex;
        if(det>=-.000001)continue;
        const left=Math.max(0,Math.ceil(Math.min(x0,x1,x2))),right=Math.min(width-1,Math.floor(Math.max(x0,x1,x2)));
        const top=Math.max(0,Math.ceil(Math.min(y0,y1,y2))),bottom=Math.min(height-1,Math.floor(Math.max(y0,y1,y2)));
        if(left>right || top>bottom)continue;
        const px=ey/det, py=-ex/det, qx=-dy/det, qy=dx/det;
        const z=v[a+2], dz=v[b+2]-z, ez=v[c+2]-z;
        const lum=v[a+3], dl=v[b+3]-lum, el=v[c+3]-lum;
        const firstP=px*(left-x0), firstQ=qx*(left-x0);
        for(let y=top;y<=bottom;y++) {
          let p=firstP+py*(y-y0),q=firstQ+qy*(y-y0),k=y*width+left;
          for(let x=left;x<=right;x++,k++,p+=px,q+=qx) {
            if(p<-.00001 || q<-.00001 || p+q>1.00001)continue;
            const here=z+dz*p+ez*q;
            if(here<=depth[k])continue;
            depth[k]=here;
            const l=lum+dl*p+el*q;
            const j=k*4;
            rgba[j]=red*l;rgba[j+1]=green*l;rgba[j+2]=blue*l;rgba[j+3]=255;
          }
        }
      }
    });
    // Small screen-space contact shadows in creases and under the inlays.
    if(!fast){
      const offsets=[2,2*width,4+4*width,5-5*width,11,11*width];
      for(let i=0;i<depth.length;i++) {
        const z=depth[i];
        if(z<=-1e8)continue;
        let value=1.;
        for(let j=0;j<offsets.length;j++){
          const left=depth[i-offsets[j]]-z, right=depth[i+offsets[j]]-z;
          if(Math.max(left,right)<30 && (left+right)*scale>.98)value-=.036;
        }
        if(value<1){
          rgba[i*4]*=value;rgba[i*4+1]*=value;rgba[i*4+2]*=value;
        }
      }
    }
    ctx.clearRect(0,0,width,height);
    if(floor.visible && camera.position.z>0) {
      projected.set(-14,0,0).project(camera);
      ctx.save();
      ctx.translate((1+projected.x)*width/2,(1-projected.y)*height/2);
      ctx.scale(132*scale,119*scale*Math.max(.08,Math.abs(camera.matrixWorld.elements[10])));
      const gradient=ctx.createRadialGradient(0,0,0,0,0,1);
      gradient.addColorStop(0,'rgba(0,0,0,.5)');gradient.addColorStop(.52,'rgba(0,0,0,.27)');
      gradient.addColorStop(1,'rgba(0,0,0,0)');
      ctx.fillStyle=gradient;
      ctx.fillRect(-1,-1,2,2);
      ctx.restore();
    }
    pixels.putImageData(frame,0,0);
    ctx.drawImage(plane,0,0);
  }
  return {setSize,render,domElement:canvas};
}
