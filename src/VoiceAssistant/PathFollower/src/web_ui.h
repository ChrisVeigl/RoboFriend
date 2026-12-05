// Single-page web interface, served from flash by the ESP32 (no external files, works offline).
#pragma once
#include <Arduino.h>

static const char INDEX_HTML[] PROGMEM = R"rawliteral(<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>TeachBot</title>
<style>
:root{--bg:#f3f5f8;--card:#fff;--fg:#1c2331;--mut:#6b7686;--acc:#2563eb;--ok:#16a34a;--warn:#d97706;--err:#dc2626;--line:#dde2ea;--btn:#eef1f6}
@media(prefers-color-scheme:dark){:root{--bg:#0e131b;--card:#171e29;--fg:#e7eaf0;--mut:#8f9aab;--acc:#6b9bff;--line:#2a3443;--btn:#222c3a}}
*{box-sizing:border-box}html,body{margin:0}
body{font:15px/1.35 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;background:var(--bg);color:var(--fg)}
header{position:sticky;top:0;z-index:9;display:flex;align-items:center;gap:10px;flex-wrap:wrap;padding:8px 12px;background:var(--card);border-bottom:1px solid var(--line)}
.pill{padding:2px 10px;border-radius:99px;background:var(--btn);font-weight:600;font-size:13px}
.pill.run{background:var(--acc);color:#fff}.pill.warn{background:var(--warn);color:#fff}.pill.err{background:var(--err);color:#fff}.pill.ok{background:var(--ok);color:#fff}
.mut{color:var(--mut);font-size:13px}.sp{flex:1}
.dot{width:10px;height:10px;border-radius:50%;background:var(--err)}.dot.on{background:var(--ok)}
main{display:grid;gap:12px;padding:12px;grid-template-columns:minmax(0,1fr);max-width:1200px;margin:auto}
@media(min-width:900px){main{grid-template-columns:minmax(0,1.5fr) minmax(330px,1fr)}.wide{grid-column:1/-1}}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px}
h3{margin:14px 0 6px;font-size:12px;color:var(--mut);text-transform:uppercase;letter-spacing:.05em}h3:first-child{margin-top:0}
h4{margin:14px 0 4px;font-size:13px}
#map{width:100%;height:54vh;min-height:280px;display:block;border-radius:8px;background:var(--bg);touch-action:none}
.tools{display:flex;gap:14px;flex-wrap:wrap;margin-top:8px;font-size:13px;color:var(--mut);align-items:center}
#alert{margin-top:8px;display:none;padding:8px 10px;border-radius:8px;font-weight:600;color:#fff}
#alert.warn{background:var(--warn)}#alert.err{background:var(--err)}#alert.info{background:var(--acc)}
.btn{appearance:none;border:1px solid var(--line);background:var(--btn);color:var(--fg);border-radius:10px;padding:9px 12px;font:inherit;cursor:pointer;touch-action:manipulation}
.btn:disabled{opacity:.4;cursor:default}.btn.pri{background:var(--acc);border-color:var(--acc);color:#fff}
.btn.red{background:var(--err);border-color:var(--err);color:#fff;font-weight:700;width:100%;padding:14px;font-size:17px}
.btn.sm{padding:3px 8px;font-size:12px}
.row{display:flex;gap:8px;margin:6px 0;align-items:center}.row>*{flex:1;min-width:0}
input,select{font:inherit;color:var(--fg);background:var(--bg);border:1px solid var(--line);border-radius:8px;padding:8px;width:100%}
input[type=checkbox]{width:auto;transform:scale(1.2)}
#pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;max-width:270px;margin:6px auto}
#pad .btn{height:58px;font-size:22px;padding:0;user-select:none;-webkit-user-select:none;touch-action:none}
small{color:var(--mut);display:block;margin-top:4px}
details summary{cursor:pointer;font-weight:600}
.sf{display:grid;grid-template-columns:1fr 130px;gap:6px 10px;align-items:center;margin-top:8px}
.sf label{font-size:13px}.sf .u{color:var(--mut);font-size:11px}
#log{max-height:240px;overflow:auto;font:12px/1.5 ui-monospace,Menlo,Consolas,monospace}
#log div{padding:1px 0;border-bottom:1px solid var(--line);word-break:break-word}#log .e{color:var(--err)}#log .w{color:var(--warn)}
</style></head><body>
<header>
<b>TeachBot</b><span id="st" class="pill">…</span><span id="pose" class="mut"></span>
<span class="sp"></span><span id="net" class="mut"></span><span id="dot" class="dot" title="connection"></span>
</header>
<main>
<section class="card">
<canvas id="map"></canvas>
<div id="alert"></div>
<div class="tools">
<label><input type="checkbox" id="showScan" checked> scan points</label>
<label><input type="checkbox" id="showTrail" checked> trail</label>
<button class="btn sm" id="clrTrail">clear trail</button>
<span class="sp"></span><span id="legend">scale: auto</span>
</div>
</section>

<section class="card">
<button class="btn red" id="stop">STOP</button>

<h3>Move</h3>
<div id="pad" data-en="IDLE,MANUAL,TEACH,FOLLOW,ALIGN,OVERRIDE">
<button class="btn" data-k="7" title="arc left">↰</button><button class="btn" data-k="8" title="forward">▲</button><button class="btn" data-k="9" title="arc right">↱</button>
<button class="btn" data-k="4" title="spin left">⟲</button><button class="btn" data-k="5" title="stop">■</button><button class="btn" data-k="6" title="spin right">⟳</button>
<span></span><button class="btn" data-k="2" title="backward">▼</button><span></span>
</div>
<small>Hold a button (or arrow keys / WASD, Q E = arcs, Space = stop, Esc = STOP). Releasing stops. While a route is running, driving takes over; the robot rejoins the path afterwards.</small>

<h3>Training</h3>
<div class="row"><button class="btn pri" id="teach" data-en="IDLE,MANUAL">Start new training</button><button class="btn" id="retrain" data-en="IDLE,MANUAL">Retrain</button></div>
<div class="row"><input id="mname" placeholder="mark name (optional)" maxlength="15"><button class="btn pri" id="mark" data-en="TEACH">Set mark</button></div>
<div class="row"><button class="btn" id="save" data-en="TEACH">Save route</button><button class="btn" id="cancel" data-en="TEACH">Cancel</button></div>
<small>Training starts at the homebase. Each mark makes the robot sweep ±90° to store the walls around it.</small>

<h3>Drive to a location</h3>
<div class="row"><select id="gsel"></select><button class="btn pri" id="go" data-en="IDLE,MANUAL">Go</button></div>
<div class="row"><button class="btn" id="resume" data-en="OVERRIDE">Rejoin path</button><button class="btn" id="at" data-en="IDLE,MANUAL">I'm at this mark</button></div>
</section>

<details class="card wide" id="setd"><summary>Settings</summary>
<div class="sf" id="setf"></div>
<div class="row"><button class="btn pri" id="setsave">Save</button><button class="btn" id="setreboot">Save &amp; reboot</button></div>
<small>Network changes apply after a reboot. If the robot cannot join the configured WiFi it starts its own access point.</small>
</details>

<details class="card wide"><summary>Maintenance</summary>
<div class="row"><button class="btn" data-c="test" data-en="IDLE,MANUAL">Motor test (1 s forward)</button><button class="btn" data-c="cal" data-en="IDLE,MANUAL" data-confirm="Calibrate? The robot will drive about 1.5 m and spin in place.">Calibrate drive</button></div>
<div class="row"><button class="btn" data-c="floorcal" data-en="IDLE,MANUAL">Fit floor plane</button><button class="btn" data-c="scan" data-en="IDLE,MANUAL">Test scan sweep</button></div>
<div class="row"><button class="btn" data-c="dist" data-en="IDLE,MANUAL">Drive 1 m</button><input id="scl" type="number" placeholder="measured mm"><button class="btn" id="sclgo" data-en="IDLE,MANUAL">Apply scale</button></div>
<div class="row"><button class="btn" data-c="clear" data-en="IDLE,MANUAL" data-confirm="Delete the stored route?">Delete route</button><button class="btn" id="reboot">Reboot</button></div>
</details>

<section class="card wide"><h3>Log</h3><div id="log"></div></section>
</main>

<script>
(()=>{
'use strict';
const $=s=>document.querySelector(s),$$=s=>[...document.querySelectorAll(s)];
const SET=[
['Driving',[['vCruise','Cruise speed','mm/s'],['vTeleop','Manual drive speed','mm/s'],['wTeleop','Manual turn rate','rad/s'],['lookahead','Look-ahead (smaller = tighter)','mm'],['resumeMs','Auto-rejoin delay (0 = off)','ms']]],
['Safety',[['obstStop','Obstacle stop distance','mm'],['halfWidth','Robot half width','mm'],['cliffOn','Stairs / edge detection','bool'],['cliffStop','Edge stop distance','mm']]],
['Pose correction',[['scanMarks','Scan walls at marks (training)','bool'],['scanArrival','Scan + correct on arrival','bool'],['snap','Snap to mark if no scan fix','bool']]],
['Hardware',[['tofOffsetX','ToF in front of wheel axle','mm'],['col0Left','ToF column 0 = left','bool'],['motorInvL','Invert left motor','bool'],['motorInvR','Invert right motor','bool']]],
['Network (after reboot)',[['staSsid','Join WiFi (empty = own access point)','text'],['staPass','WiFi password (blank = keep, - = clear)','pass'],['apSsid','Access point name','text'],['apPass','AP password, 8+ chars (blank = keep, - = open)','pass']]]];
const PILL={IDLE:'',MANUAL:'run',TEACH:'ok',FOLLOW:'run',ALIGN:'run',OVERRIDE:'warn',SCAN:'warn',CAL:'warn'};
let S={s:'?',x:0,y:0,th:0,idx:0,ev:0},PATH={pts:[],base:[],marks:[],src:'path'},SCAN={pts:[]};
let pv=-1,sv=-1,evSeen=0,fails=0,lastP=0,lastS=0,trail=[],held=null,tm=null,gsel='';

const j=async(u,o)=>{const c=new AbortController(),t=setTimeout(()=>c.abort(),3000);
 try{const r=await fetch(u,Object.assign({signal:c.signal,cache:'no-store'},o||{}));return await r.json();}finally{clearTimeout(t);}};
const cmd=c=>j('/api/cmd?c='+encodeURIComponent(c)).then(r=>{if(!r.ok)addLog({error:'rejected',reason:r.err||'?'});}).catch(()=>addLog({error:'no connection'}));
const key=k=>fetch('/api/key?k='+k,{cache:'no-store'}).catch(()=>{});

/* ---------- log ---------- */
const ERR=['cliff','aborted','stalled','relocalize_failed','relocalize_rejected','teach_blocked','override_blocked','rejected','off_path'];
const WARN=['waiting','override','refine_approach','warning'];
function fmt(o){if(o.raw)return o.raw;const head=o.event||o.error||o.warning||o.status||o.cal||o.scan||o.floor||o.wifi||o.dist||o.test||o.scale||(o.line!==undefined?'line':'')||'';
 const rest=Object.entries(o).filter(([k,v])=>v!==head).map(([k,v])=>k+'='+(typeof v==='number'?+v.toFixed?+v.toFixed(2):v:v)).join('  ');return head+(rest?'   '+rest:'');}
function addLog(o){const d=document.createElement('div'),h=o.event||o.error||o.warning||'';
 if(o.error||ERR.includes(h)||o.cal==='failed'||o.cal==='aborted')d.className='e';else if(WARN.includes(h))d.className='w';
 d.textContent=new Date().toLocaleTimeString()+'  '+fmt(o);const l=$('#log');l.prepend(d);while(l.children.length>80)l.lastChild.remove();}

/* ---------- polling ---------- */
async function poll(){
 try{const s=await j('/api/state?ev='+evSeen);fails=0;S=s;evSeen=s.ev;(s.evs||[]).forEach(t=>{try{addLog(JSON.parse(t));}catch(e){addLog({raw:t});}});onState();}
 catch(e){if(++fails>2)setConn(false);}
 setTimeout(poll,250);
}
function setConn(on){$('#dot').className='dot'+(on?' on':'');if(!on){$('#st').textContent='offline';$('#st').className='pill err';}}
function onState(){
 setConn(true);
 const st=$('#st');st.textContent=S.s+(S.tgt?' → '+S.tgt:'');st.className='pill '+(PILL[S.s]||'');
 $('#pose').textContent=`x ${(S.x/100).toFixed(2)} m   y ${(S.y/100).toFixed(2)} m   θ ${S.th.toFixed(0)}°`;
 $('#net').textContent=S.net+' '+S.ip+(S.net==='STA'?'  '+S.rssi+' dBm':'');
 $$('[data-en]').forEach(b=>{b.disabled=!b.dataset.en.split(',').includes(S.s);});
 const a=$('#alert');let msg='',cls='warn';
 if(S.clf){msg='⚠ Edge / stairs ahead';cls='err';}
 else if(S.blk&&['FOLLOW','TEACH','OVERRIDE','MANUAL'].includes(S.s)){msg='Obstacle ahead ('+(S.obst/10).toFixed(0)+' cm) – waiting';}
 else if(S.s==='SCAN'){msg='Scanning – the robot rotates in place';cls='info';}
 else if(S.s==='CAL'){msg='Calibrating – keep the area clear';cls='info';}
 else if(S.s==='OVERRIDE'){msg='Manual control – press Rejoin path (or release and wait) to continue the route';cls='warn';}
 else if(!S.fl&&S.tof){msg='Floor plane not fitted – edge detection uses fallback geometry (tilt the ToF down, run Fit floor plane)';cls='warn';}
 a.style.display=msg?'block':'none';a.textContent=msg;a.className=cls;
 const t=trail[trail.length-1];if(!t||Math.hypot(t[0]-S.x,t[1]-S.y)>3){trail.push([S.x,S.y]);if(trail.length>600)trail.shift();}
 const now=Date.now();
 if(S.pv!==pv&&now-lastP>600){lastP=now;fetchPath();}
 if(S.sv!==sv&&now-lastS>600){lastS=now;fetchScan();}
 draw();
}
async function fetchPath(){try{const p=await j('/api/path');PATH=p;pv=p.v;fillMarks();}catch(e){}}
async function fetchScan(){try{const p=await j('/api/scan');SCAN=p;sv=p.v;}catch(e){}}
function fillMarks(){const s=$('#gsel'),cur=s.value||gsel;s.innerHTML='';
 PATH.marks.forEach((m,i)=>{const o=document.createElement('option');o.value=m.n;o.textContent=m.n+(m.l?'  ('+m.l+' walls)':'  (no scan)');s.append(o);});
 if([...s.options].some(o=>o.value===cur))s.value=cur;s.onchange=()=>{gsel=s.value;};}

/* ---------- map ---------- */
function draw(){
 const cv=$('#map'),dpr=window.devicePixelRatio||1,W=cv.clientWidth,H=cv.clientHeight;if(!W||!H)return;
 const pw=Math.round(W*dpr),ph=Math.round(H*dpr);if(cv.width!==pw||cv.height!==ph){cv.width=pw;cv.height=ph;}
 const g=cv.getContext('2d');g.setTransform(dpr,0,0,dpr,0,0);g.clearRect(0,0,W,H);
 const cs=getComputedStyle(document.documentElement),C=n=>cs.getPropertyValue(n).trim();
 const P=PATH.pts,B=PATH.base||[],M=PATH.marks,showScan=$('#showScan').checked&&SCAN.pts.length>0,showTrail=$('#showTrail').checked;
 let x0=1e9,y0=1e9,x1=-1e9,y1=-1e9;
 const ext=(x,y)=>{if(x<x0)x0=x;if(x>x1)x1=x;if(y<y0)y0=y;if(y>y1)y1=y;};
 for(let i=0;i<P.length;i+=2)ext(P[i],P[i+1]);
 for(let i=0;i<B.length;i+=2)ext(B[i],B[i+1]);
 M.forEach(m=>ext(m.x,m.y));ext(S.x,S.y);
 if(showScan)for(let i=0;i<SCAN.pts.length;i+=2)ext(SCAN.pts[i],SCAN.pts[i+1]);
 if(showTrail)trail.forEach(t=>ext(t[0],t[1]));
 const MIN=200;let sx=x1-x0,sy=y1-y0;
 if(sx<MIN){const c=(x0+x1)/2;x0=c-MIN/2;x1=c+MIN/2;sx=MIN;}
 if(sy<MIN){const c=(y0+y1)/2;y0=c-MIN/2;y1=c+MIN/2;sy=MIN;}
 const pad=34,sc=Math.min((W-2*pad)/sx,(H-2*pad)/sy),ox=(W-sx*sc)/2-x0*sc,oy=(H-sy*sc)/2-y0*sc;
 const X=x=>ox+x*sc,Y=y=>H-(oy+y*sc);
 /* grid */
 const steps=[10,20,50,100,200,500,1000,2000,5000],gs=steps.find(s=>s*sc>=60)||5000;
 g.lineWidth=1;g.strokeStyle=C('--line');g.fillStyle=C('--mut');g.font='10px system-ui,sans-serif';
 for(let x=Math.floor((-ox/sc)/gs)*gs;x<=Math.ceil(((W-ox)/sc)/gs)*gs;x+=gs){const px=Math.round(X(x))+.5;g.beginPath();g.moveTo(px,0);g.lineTo(px,H);g.stroke();g.fillText((x/100).toFixed(gs<100?1:0)+' m',px+3,H-4);}
 for(let y=Math.floor((-oy/sc)/gs)*gs;y<=Math.ceil(((H-oy)/sc)/gs)*gs;y+=gs){const py=Math.round(Y(y))+.5;g.beginPath();g.moveTo(0,py);g.lineTo(W,py);g.stroke();g.fillText((y/100).toFixed(gs<100?1:0)+' m',3,py-3);}
 $('#legend').textContent='grid '+(gs>=100?gs/100+' m':gs+' cm');
 /* scan points */
 if(showScan){g.fillStyle=C('--mut');g.globalAlpha=.55;for(let i=0;i<SCAN.pts.length;i+=2)g.fillRect(X(SCAN.pts[i])-1,Y(SCAN.pts[i+1])-1,2,2);g.globalAlpha=1;}
 const poly=(a,col,w,dash)=>{if(a.length<4)return;g.beginPath();for(let i=0;i<a.length;i+=2){const px=X(a[i]),py=Y(a[i+1]);i?g.lineTo(px,py):g.moveTo(px,py);}g.strokeStyle=col;g.lineWidth=w;g.setLineDash(dash||[]);g.stroke();g.setLineDash([]);};
 poly(B,C('--mut'),2,[6,5]);
 if(showTrail){g.globalAlpha=.7;poly(trail.flat(),C('--mut'),1.5);g.globalAlpha=1;}
 poly(P,PATH.src==='rec'?C('--warn'):C('--acc'),3);
 /* progress */
 if(PATH.src==='path'&&['FOLLOW','ALIGN','OVERRIDE'].includes(S.s)&&P[2*S.idx]!==undefined){g.beginPath();g.arc(X(P[2*S.idx]),Y(P[2*S.idx+1]),6,0,7);g.strokeStyle=C('--acc');g.lineWidth=2;g.stroke();}
 /* marks */
 g.font='bold 12px system-ui,sans-serif';
 M.forEach(m=>{const px=X(m.x),py=Y(m.y),tg=(m.n===S.tgt);
  g.beginPath();g.arc(px,py,tg?9:6,0,7);g.lineWidth=2.5;g.strokeStyle=tg?C('--err'):C('--ok');g.fillStyle=m.l?C('--ok'):C('--card');m.l?g.fill():0;g.stroke();
  const t=m.th*Math.PI/180;g.beginPath();g.moveTo(px,py);g.lineTo(px+Math.cos(t)*16,py-Math.sin(t)*16);g.lineWidth=2;g.stroke();
  g.fillStyle=C('--fg');g.fillText(m.n,px+10,py-10);});
 /* robot */
 const th=S.th*Math.PI/180,r=15/sc,pts=[[r,0],[-r*.7,r*.62],[-r*.35,0],[-r*.7,-r*.62]].map(([a,b])=>[X(S.x+a*Math.cos(th)-b*Math.sin(th)),Y(S.y+a*Math.sin(th)+b*Math.cos(th))]);
 g.beginPath();pts.forEach((p,i)=>i?g.lineTo(p[0],p[1]):g.moveTo(p[0],p[1]));g.closePath();
 g.fillStyle=S.clf?C('--err'):(S.s==='OVERRIDE'?C('--warn'):C('--fg'));g.fill();
}

/* ---------- movement ---------- */
function press(k){if(held===k)return;release(false);held=k;key(k);tm=setInterval(()=>key(k),250);}
function release(send){if(tm){clearInterval(tm);tm=null;}if(held!==null){held=null;if(send)key('5');}}
$$('#pad [data-k]').forEach(b=>{const k=b.dataset.k;
 if(k==='5'){b.onclick=()=>{release(false);key('5');};return;}
 b.addEventListener('pointerdown',e=>{e.preventDefault();try{b.setPointerCapture(e.pointerId);}catch(_){}press(k);});
 ['pointerup','pointercancel','lostpointercapture'].forEach(ev=>b.addEventListener(ev,()=>release(true)));});
const KM={ArrowUp:'8',w:'8',W:'8',ArrowDown:'2',s:'2',S:'2',ArrowLeft:'4',a:'4',A:'4',ArrowRight:'6',d:'6',D:'6',q:'7',Q:'7',e:'9',E:'9'};
addEventListener('keydown',e=>{if(/INPUT|SELECT|TEXTAREA/.test(e.target.tagName))return;
 if(e.key==='Escape'){$('#stop').click();return;}
 if(e.key===' '){e.preventDefault();release(false);key('5');return;}
 const k=KM[e.key];if(k&&!e.repeat){e.preventDefault();press(k);}});
addEventListener('keyup',e=>{if(KM[e.key])release(true);});
addEventListener('blur',()=>release(true));
document.addEventListener('visibilitychange',()=>{if(document.hidden)release(true);});

/* ---------- buttons ---------- */
$('#stop').onclick=()=>{release(false);j('/api/cmd?c=!').catch(()=>{});};
$('#teach').onclick=()=>{if(PATH.marks.length>1&&!confirm('Start a NEW training? The stored route is replaced when you save.'))return;cmd('teach');};
$('#retrain').onclick=()=>cmd('retrain');
$('#mark').onclick=()=>{const n=$('#mname').value.trim().replace(/[^A-Za-z0-9_-]/g,'_');cmd('mark'+(n?' '+n:''));$('#mname').value='';};
$('#save').onclick=()=>cmd('save');
$('#cancel').onclick=()=>cmd('cancel');
$('#go').onclick=()=>{const v=$('#gsel').value;if(v)cmd('goto '+v);};
$('#at').onclick=()=>{const v=$('#gsel').value;if(v)cmd('at '+v);};
$('#resume').onclick=()=>key('0');
$$('[data-c]').forEach(b=>b.onclick=()=>{if(b.dataset.confirm&&!confirm(b.dataset.confirm))return;cmd(b.dataset.c);});
$('#sclgo').onclick=()=>{const v=$('#scl').value;if(v)cmd('scale '+v);};
$('#reboot').onclick=()=>{if(confirm('Reboot the robot?'))fetch('/api/reboot').catch(()=>{});};
$('#clrTrail').onclick=()=>{trail=[];draw();};
$('#showScan').onchange=$('#showTrail').onchange=draw;
addEventListener('resize',draw);

/* ---------- settings ---------- */
async function loadSettings(){
 let d;try{d=await j('/api/settings');}catch(e){return;}
 const f=$('#setf');f.innerHTML='';
 SET.forEach(([grp,items])=>{const h=document.createElement('h4');h.textContent=grp;h.style.gridColumn='1/-1';f.append(h);
  items.forEach(([k,label,unit])=>{const l=document.createElement('label');l.textContent=label+(unit&&unit!=='bool'&&unit!=='text'&&unit!=='pass'?' ['+unit+']':'');
   const i=document.createElement('input');i.dataset.k=k;i.dataset.t=unit;
   if(unit==='bool'){i.type='checkbox';i.checked=!!d[k].v;}
   else if(unit==='text'){i.type='text';i.value=d[k]||'';}
   else if(unit==='pass'){i.type='password';i.placeholder=(k==='staPass'?d.hasStaPass:d.hasApPass)?'(set)':'(none)';i.autocomplete='new-password';}
   else{i.type='number';i.step='any';i.min=d[k].mn;i.max=d[k].mx;i.value=d[k].v;}
   f.append(l,i);});});
}
async function saveSettings(reboot){
 const p=new URLSearchParams();
 $$('#setf [data-k]').forEach(i=>{const t=i.dataset.t;
  if(t==='bool')p.set(i.dataset.k,i.checked?1:0);else if(t==='pass'){if(i.value)p.set(i.dataset.k,i.value);}else p.set(i.dataset.k,i.value);});
 try{const r=await j('/api/settings',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:p.toString()});
  if(!r.ok){addLog({error:'settings',reason:r.err||'rejected'});return;}
  addLog({event:'settings_saved',reboot_needed:r.reboot?1:0});
  if(reboot){fetch('/api/reboot').catch(()=>{});addLog({event:'rebooting',hint:'reconnect to the robot WiFi / new network'});}
  else loadSettings();}
 catch(e){addLog({error:'settings',reason:'no connection'});}
}
$('#setd').addEventListener('toggle',()=>{if($('#setd').open)loadSettings();});
$('#setsave').onclick=()=>saveSettings(false);
$('#setreboot').onclick=()=>saveSettings(true);

addLog({event:'ui_loaded'});
poll();
})();
</script></body></html>)rawliteral";
