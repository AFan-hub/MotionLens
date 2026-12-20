// Orthographic rendering in sensor coordinates. +Z points out of the PCB.
const colors = ['#ef5368','#09ab87','#3979fa'];
function surface(canvas) {
  const w = canvas.clientWidth, h = canvas.clientHeight, d = devicePixelRatio || 1;
  if (canvas.width !== Math.round(w*d) || canvas.height !== Math.round(h*d)) {
    canvas.width = Math.round(w*d); canvas.height = Math.round(h*d);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(d,0,0,d,0,0);
  ctx.clearRect(0,0,w,h);
  return [ctx,w,h];
}

function boardView(canvas) {
  let az = .56, el = .69, matrix, drag;
  canvas.onpointerdown = e => {
    canvas.setPointerCapture(e.pointerId);
    drag = [e.clientX,e.clientY,az,el];
  };
  canvas.onlostpointercapture = () => drag = null;
  canvas.onpointermove = e => {
    if (!drag) return;
    az = drag[2] + (e.clientX-drag[0])*.01;
    el = Math.max(-1.5, Math.min(1.5,drag[3]+(e.clientY-drag[1])*.01));
    draw(matrix);
  };
  document.getElementById('orbit').onclick = () => { az=.56; el=.69; draw(matrix); };

  function draw(m) {
    if (!m) return;
    matrix = m;
    const [c,w,h] = surface(canvas);
    const unit = Math.min(w/4.5,h/2.96), cx=w/2, cy=h*.545;
    const a=Math.cos(az), b=Math.sin(az), d=Math.sin(el), f=Math.cos(el);
    function project(x,y,z) {
      const r=a*y-b*x;
      return [cx+unit*(a*x+b*y),cy-unit*(d*r+f*z),d*z-f*r];
    }
    function point(x,y,z) {
      return project(m[0]*x+m[1]*y+m[2]*z,m[3]*x+m[4]*y+m[5]*z,m[6]*x+m[7]*y+m[8]*z);
    }
    function path(points,fill,line,width=1) {
      c.beginPath();
      for (const p of points) c.lineTo(p[0],p[1]);
      if (fill) { c.closePath(); c.fillStyle=fill; c.fill(); }
      if (line) { c.strokeStyle=line; c.lineWidth=width; c.stroke(); }
    }
    const grid=c.createRadialGradient(cx,cy,0,cx,cy,w*.55);
    grid.addColorStop(0,'#9aadd37a'); grid.addColorStop(1,'#a4b6e000');
    if (Math.abs(d)>.1) for (let i=-30;i<=30;i++) {
      const v=i*.36;
      path([project(v,-14,-.33),project(v,14,-.33)],null,grid,.7);
      path([project(-14,v,-.33),project(14,v,-.33)],null,grid,.7);
    }
    c.save(); c.translate(cx,cy+unit*.57); c.scale(1,.32);
    const shadow=c.createRadialGradient(0,0,0,0,0,unit*1.55);
    shadow.addColorStop(0,'#253b808c');shadow.addColorStop(1,'#43599200');
    c.fillStyle=shadow;c.fillRect(-w,-w,w*2,w*2);c.restore();

    // Draw visible faces of an extruded board and its surface components.
    const top = point(0,0,1)[2] >= 0;
    function box(x,y,z,l,k,t,face,side,edge) {
      const L=x-l/2,R=x+l/2,F=y-k/2,B=y+k/2;
      const corners=[[L,F],[R,F],[R,B],[L,B]];
      const base=corners.map(p=>point(...p,z)), cap=corners.map(p=>point(...p,z+t));
      for (let i=0;i<4;i++) {
        const j=(i+1)%4, mid=point(x,y,z);
        if (base[i][2]+base[j][2] > 2*mid[2])
          path([base[i],base[j],cap[j],cap[i]],side,edge,.85);
      }
      path(top?cap:base,face,edge,1);
    }
    box(0,0,-.075,2.35,1.46,.15,'#2348af','#142964','#456fd8');
    // Print the solder mask, contacts and labels in the projected surface plane.
    const p=point(0,0,top?.075:-.075),u=point(1,0,top?.075:-.075),v=point(0,top?-1:1,top?.075:-.075);
    function plane() {
      c.save(); c.transform((u[0]-p[0])/100,(u[1]-p[1])/100,(v[0]-p[0])/100,(v[1]-p[1])/100,p[0],p[1]);
    }
    plane();
    const mask=c.createLinearGradient(-80,-90,50,90);
    mask.addColorStop(0,'#5f90fc');mask.addColorStop(.46,'#315ce1');mask.addColorStop(1,'#1a3dac');
    c.fillStyle=mask;c.fillRect(-117,-72,234,144);
    c.strokeStyle='#94bdffad';c.lineWidth=1.4;c.strokeRect(-112,-67,224,134);
    for(let i=-3;i<=3;i++){
      const y=i*11;
      path([[-94,y*1.55],[-66,y*1.55],[-48,y],[-20,y]],null,'#80a7ff88',2);
      path([[28,y],[60,y],[74,y*1.4],[100,y*1.4]],null,'#80a7ff88',2);
    }
    function ring(x,y,r,color) {
      c.beginPath(); c.arc(x,y,r,0,2*Math.PI);c.fillStyle=color;c.fill();
      c.beginPath(); c.arc(x,y,r*.57,0,2*Math.PI);c.fillStyle='#152d6c';c.fill();
    }
    for (const y of [-51,51]) for(const x of [-96,96])ring(x,y,10,'#f5d58c');
    for(let i=0;i<8;i++)ring(-70+i*20,-54,5.5,'#ffe19c');
    c.fillStyle='white';c.textAlign='center';c.font='bold 12px Arial';c.fillText('MotionLens',0,58);
    if(top){
      for(let i=0;i<8;i++)for(const sign of [-1,1]){
        c.fillStyle='#e3e9ff';c.fillRect(-26+i*7,sign*32-6,4,12);c.fillRect(sign*32-6,-26+i*7,12,4);
      }
      for(const x of [-78,-54,54,78]){
        for(let j=-1;j<=1;j++){
          c.fillStyle='#dadfed';c.fillRect(x-7,21*j-5,14,10);
          c.fillStyle=j===0?'#263552':'#cca67a';c.fillRect(x-4,21*j-5,8,10);
        }
      }
    }
    c.restore();
    if(top){
      box(0,0,.075,.59,.59,.092,'#26354e','#101d37','#536584');
      plane(); const chip=point(0,0,.167);
      c.restore();c.save();c.transform((u[0]-p[0])/100,(u[1]-p[1])/100,(v[0]-p[0])/100,(v[1]-p[1])/100,chip[0],chip[1]);
      c.fillStyle='#e0eaff';c.textAlign='center';c.font='bold 12px Arial';c.fillText('IMU',0,4);
      c.fillRect(-23,-23,4,4);c.restore();
    }
    // Body-fixed axes and arrowheads.
    for(let i=0;i<3;i++){
      function axis(r) {return point(i===0?r:0,i===1?r:0,i===2?r:0)}
      const end=axis([1.68,1.28,1.42][i]), start=axis([1.17,.73,.17][i]);
      const angle=Math.atan2(end[1]-start[1],end[0]-start[0]);
      const dx=Math.cos(angle),dy=Math.sin(angle);
      const line=colors[i];
      path([start,end],null,line,2.5);
      c.save();c.translate(end[0],end[1]);c.rotate(angle);
      path([[2,0],[-8,-5],[-8,5]],line);c.restore();
      c.fillStyle=line;c.textAlign='center';c.textBaseline='middle';c.font='bold 14px Arial';
      c.fillText('XYZ'[i],end[0]+dx*13,end[1]+dy*13);
    }
  }
  return draw;
}
