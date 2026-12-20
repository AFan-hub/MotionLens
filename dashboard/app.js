const $ = id => document.getElementById(id);
const icons = {
  chip:'M5 5h14v14H5z M9 9h6v6H9z M9 2v3m6-3v3M9 19v3m6-3v3M2 9h3m-3 6h3m14-6h3m-3 6h3',
  pause:'M8 5v14 M16 5v14', play:'M6 4l13 8-13 8z',
  target:'M12 2v4m0 12v4M2 12h4m12 0h4 M20 12a8 8 0 1 1-16 0 8 8 0 1 1 16 0 M14 12a2 2 0 1 1-4 0 2 2 0 1 1 4 0',
  camera:'M4 5h10q2 0 2 2v10q0 2-2 2H4q-2 0-2-2V7q0-2 2-2z M16 10l6-4v12l-6-4',
  snap:'M3 7h4l2-3h6l2 3h4v13H3z M16 13a4 4 0 1 1-8 0 4 4 0 1 1 8 0',
  expand:'M3 9V3h6m6 0h6v6m0 6v6h-6m-6 0H3v-6',
  cube:'M12 2l9 5v10l-9 5-9-5V7z M3 7l9 5 9-5M12 12v10',
  reset:'M3 4v6h6M3 10a9 9 0 1 1 2 8',
  focus:'M4 8V4h4m8 0h4v4m0 8v4h-4m-8 0H4v-4M15 12a3 3 0 1 1-6 0 3 3 0 1 1 6 0',
  pulse:'M1 12h6l3-9 5 18 3-9h5'
};
function icon(key){
  return '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="'+icons[key]+'"/></svg>';
}
document.querySelectorAll('i').forEach(i=>i.innerHTML=icon(i.dataset.icon));
const stream=$('stream'), freeze=$('freeze'), drawBoard=boardView($('board'));
const metrics=document.querySelectorAll('.metrics b');
let paused=false, online=false, camera=false, latest, base, epoch, windowSec=10, samples=[];
let timeout, toast, received=0, fps=0;
function notify(message){
  $('notice').textContent=message;
  clearTimeout(toast);
  toast=setTimeout(()=>$('notice').textContent='',2600);
}

// Inverse of the reference quaternion times the live body-to-world quaternion.
function rotation([a,b,c,d],[e,f,g,h]){
  const w=a*e+b*f+c*g+d*h, x=a*f-b*e-c*h+d*g;
  const y=a*g+b*h-c*e-d*f, z=a*h-b*g+c*f-d*e;
  return [1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y),
          2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x),
          2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)];
}
const legends=[...document.querySelectorAll('.legend')].map(el=>{
  el.innerHTML=['X','Y','Z'].map(axis=>'<span><em>'+axis+'</em><b>—</b></span>').join('');
  return el.querySelectorAll('b');
});
function chart(id,index){
  const [c,w,h]=surface($(id)), end=samples.at(-1)?.t || 0, start=end-windowSec*1000;
  const data=samples.filter(s=>s.t>=start);
  const left=41, right=w-9, height=h-31, mid=height/2+8;
  let peak=id==='g'?.2:10;
  for (const s of data) for (const value of s[id]) peak=Math.max(peak,Math.abs(value));
  const scale=Math.pow(10, Math.floor(Math.log10(peak)));
  const range=scale*[1,1.5,2,3,5,8,10].find(n=>n*scale>=peak);
  c.lineWidth=1;c.font='11px Consolas,monospace';c.fillStyle='#77859c';
  c.setLineDash([4,4]);c.strokeStyle='#dfe6f0';c.beginPath();
  for(let i=0;i<=4;i++){
    const y=8+i*height/4,x=left+(right-left)*i/4;
    c.textAlign='right';c.fillText(+(range*(1-i/2)).toFixed(3),left-8,y+4);
    c.moveTo(left,y);c.lineTo(right,y);c.moveTo(x,8);c.lineTo(x,h-23);
    c.textAlign='center';c.fillText((i-4)*windowSec/4+'s',x,h-4);
  }
  c.stroke();c.setLineDash([]);
  colors.forEach((color,j)=>{
    legends[index][j].textContent=data.length?data.at(-1)[id][j].toFixed(2):'—';
    c.beginPath();c.strokeStyle=color;c.lineWidth=1.7;c.lineJoin='round';
    let last=-Infinity;
    for(const s of data){
      const x=left+(s.t-start)/(end-start)*(right-left), y=mid-s[id][j]/range*height/2;
      if (s.t-last>65) c.moveTo(x,y); else c.lineTo(x,y);
      last=s.t;
    }
    c.stroke();
  });
}
function render(){
  if(base && latest?.q){
    const m=rotation(base,latest.q);
    drawBoard(m);
    const angles=[Math.atan2(m[7],m[8]),Math.atan2(-m[6],Math.hypot(m[7],m[8])),Math.atan2(m[3],m[0])];
    angles.forEach((v,i)=>metrics[i].textContent=Number((v*180/Math.PI).toFixed(2)).toFixed(2)+'°');
  } else metrics.forEach(el=>el.textContent='—');
  chart('g',0);chart('a',1);
}
function status(){
  const ok=online&&camera;
  $('status').classList.toggle('good',ok&&!paused);
  $('status').textContent=paused?'显示已暂停':!online?'IMU 等待数据':!camera?'相机连接中':latest?.q?'设备在线':'正在标定';
  $('live').textContent=paused?'已暂停':camera?'LIVE':'连接中';
  $('live').classList.toggle('hold',paused||!camera);
  $('zero').disabled=$('calibrate').disabled=paused||!online||!latest?.q;
  $('pause').disabled=!paused&&(!latest?.q||!camera);
  $('snap').disabled=!paused&&!camera;
  if(paused) return;
  $('fps').textContent=fps.toFixed(1)+' FPS';
  $('waiting').hidden=online&&!!latest?.q;
  $('waiting').textContent=online?'请保持静止 · 标定 '+(latest?.progress??0)+'%':'等待 IMU 数据…';
}
function offline(){
  online=false;
  if(!paused){latest=null;samples=[];render();}
  status();
}
const events=new EventSource('/imu');
events.onerror=offline;
events.onmessage=({data})=>{
  const s=JSON.parse(data);
  if(s.offline) return offline();
  clearTimeout(timeout);timeout=setTimeout(offline,1500);
  online=true;
  if(paused) return;
  const update=!latest || !!latest.q!==!!s.q || epoch!==s.epoch || !s.q;
  if(epoch!==s.epoch || s.t<received || !s.q){
    epoch=s.epoch; base=null;samples=[];
    $('reference').textContent='相对初始位置';
  }
  received=s.t;latest=s;
  if(s.q){
    if(!base)base=s.q;
    samples.push(s);
    while(samples.length>800 || s.t-samples[0].t>30000) samples.shift();
  }
  if(update){
    $('rate').textContent=s.hz+' Hz';
    document.querySelector('.sensor').textContent=s.sensor.toUpperCase();
    status();
  }
  render();
};
$('zero').onclick=()=>{
  base=latest.q;
  $('reference').textContent='相对归零位置';
  render();notify('当前姿态已设为零点');
};
$('calibrate').onclick=async()=>{
  $('calibrate').disabled=true;
  try{
    const r=await fetch('/calibrate',{method:'POST'});
    if(!r.ok) throw Error();
    notify('重新标定中，请保持静止约 3 秒');
  }catch{notify('标定请求失败，请稍后重试');status();}
};
document.querySelectorAll('.periods button').forEach(button=>{
  button.onclick=()=>{
    document.querySelector('.periods .active').classList.remove('active');
    button.classList.add('active');windowSec=Number(button.dataset.sec);render();
  };
});
function grab(){
  freeze.width=stream.naturalWidth;freeze.height=stream.naturalHeight;
  freeze.getContext('2d').drawImage(stream,0,0);
}
$('pause').onclick=()=>{
  if(!paused) grab();
  paused=!paused;stream.hidden=paused;freeze.hidden=!paused;
  $('pause').innerHTML=paused?'<i>'+icon('play')+'</i>继续显示':'<i>'+icon('pause')+'</i>暂停显示';
  if(!paused&&!online) offline();
  status();
};
$('snap').onclick=()=>{
  if(!paused) grab();
  const link=document.createElement('a');
  link.href=freeze.toDataURL('image/jpeg',.96);link.download='MotionLens-'+Date.now()+'.jpg';link.click();
};
$('expand').onclick=async()=>{
  try{if(document.fullscreenElement) await document.exitFullscreen();else await $('view').requestFullscreen();}
  catch{notify('浏览器未允许全屏');}
};
stream.onerror=()=>{camera=false;status();setTimeout(()=>stream.src='/stream',2000);};
async function refresh(){
  document.querySelector('time').textContent=new Date().toLocaleTimeString('zh-CN',{hour12:false});
  try{
    const data=await (await fetch('/fps',{cache:'no-store',signal:AbortSignal.timeout(2500)})).json();
    fps=data.fps;camera=fps>0&&stream.naturalWidth>0;
    $('size').textContent=data.width+' × '+data.height;
  }catch{camera=false;fps=0;}
  status();setTimeout(refresh,1000);
}
window.onresize=render;
refresh();render();
