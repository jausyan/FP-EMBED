// The control panel page (remote control only). Served from flash by web_panel.cpp, talks to the robot over a WebSocket (port 81).
#pragma once
#include <pgmspace.h>

static const char PANEL_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>SBR panel</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;font-family:system-ui,sans-serif;background:#10141a;color:#dfe6ee;touch-action:pan-y;user-select:none}
header{display:flex;gap:8px;align-items:center;padding:8px 10px;background:#18202b;flex-wrap:wrap}
.badge{padding:3px 10px;border-radius:12px;font-size:13px;background:#334}
.ok{background:#1d6b3a}.warn{background:#8a6a12}.bad{background:#8a2020}
main{padding:10px;max-width:760px;margin:auto}
.row{display:flex;gap:8px;margin:8px 0;flex-wrap:wrap}
button{flex:1;min-width:90px;padding:14px;border:0;border-radius:10px;font-size:16px;font-weight:600;color:#fff;background:#2b3a4d}
button.on{background:#1f7a46}button.arm{background:#1d5fa6}button.stop{background:#b3261e}
canvas{background:#0b0f14;border-radius:10px;width:100%;display:block}
#joy{height:260px;touch-action:none}#plot{height:120px}
.tele{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;font-size:13px;margin:6px 0}
.tele div{background:#18202b;border-radius:8px;padding:6px;text-align:center}.tele b{display:block;font-size:17px}
details{background:#18202b;border-radius:10px;padding:8px;margin:8px 0}
.sl{display:grid;grid-template-columns:70px 1fr 64px;gap:8px;align-items:center;margin:6px 0;font-size:14px}
input[type=range]{width:100%;touch-action:none}
#msg{font-size:13px;min-height:18px;margin:6px 0;color:#8fd19e}#msg.err{color:#ff8a80}
</style></head><body>
<header><b>Self-balancing robot</b><span id="conn" class="badge bad">offline</span><span id="st" class="badge">-</span>
<span id="bat" class="badge">- V</span></header>
<main>
<div class="row"><button id="arm" class="arm">ARM (hold it upright)</button><button id="stop" class="stop">STOP</button></div>
<canvas id="joy"></canvas>
<div class="tele"><div>tilt<b id="t_tilt">0</b>deg</div><div>speed<b id="t_v">0</b>m/s</div>
<div>motor<b id="t_u">0</b>cmd</div></div>
<canvas id="plot"></canvas>
<details><summary>PID tuning (live)</summary><div id="sliders"></div>
<div id="msg">-</div>
<div class="row"><button id="save">Save to flash</button></div></details>
</main>
<script>
let ws,joy={x:0,y:0},lowV=9.9,lastSend=0;const $=id=>document.getElementById(id);
const STATE=['DISARMED','WAIT UPRIGHT','RUNNING'];
function say(t,e){const m=$('msg');m.textContent=t;m.className=e?'err':''}
function send(s){if(ws&&ws.readyState==1){ws.send(s);return true}if(s[0]!='J')say('NOT CONNECTED - value not sent',1);return false}
function connect(){ws=new WebSocket('ws://'+location.hostname+':81/');
 ws.onopen=()=>{$('conn').textContent='online';$('conn').className='badge ok';send('GET')};
 ws.onclose=()=>{$('conn').textContent='offline';$('conn').className='badge bad';setTimeout(connect,1000)};
 ws.onmessage=e=>{const p=e.data.split(',');
  if(p[0]=='T'){const tilt=+p[1];$('t_tilt').textContent=tilt.toFixed(1);$('t_v').textContent=(+p[2]).toFixed(2);
   $('t_u').textContent=(+p[3]).toFixed(2);const s=+p[4];$('st').textContent=STATE[s];
   $('st').className='badge '+(s==2?'ok':s==1?'warn':'bad');
   $('bat').textContent=(+p[5]).toFixed(2)+' V';$('bat').className='badge '+(+p[5]<lowV?'bad':'');
   hist.push(tilt);if(hist.length>160)hist.shift();draw()}
  else if(p[0]=='V'){lowV=+p[1]}
  else if(p[0]=='K'){if(p[1]=='err')say('unknown parameter '+p[2],1);else if(p[1]=='saved')say('saved to flash (kept after reboot)');else say(p[1]+' = '+(+p[2]).toFixed(4)+'  applied')}
  else if(p[0]=='D'){mk(p[1],+p[2],+p[3],+p[4])}};}
const sl={};
function mk(n,v,lo,hi){let r=sl[n];if(!r){const d=document.createElement('div');d.className='sl';
 d.innerHTML='<span>'+n+'</span><input type="range" min="'+lo+'" max="'+hi+'" step="'+(hi-lo)/1000+'"><input type="number" step="any" style="width:64px">';
 $('sliders').appendChild(d);const a=d.children[1],b=d.children[2];
 a.oninput=()=>{b.value=(+a.value).toFixed(4);send('P,'+n+','+a.value)};b.onchange=()=>{a.value=b.value;send('P,'+n+','+b.value)};
 r=sl[n]={a,b}}r.a.value=v;r.b.value=v.toFixed(4)}
$('arm').onclick=()=>send('A,1');$('stop').onclick=()=>send('S');$('save').onclick=()=>send('SAVE');

const cv=$('joy'),cx=cv.getContext('2d');let drag=false;
function fit(c){c.width=c.clientWidth*devicePixelRatio;c.height=c.clientHeight*devicePixelRatio}
function dj(){fit(cv);const w=cv.width,h=cv.height,r=Math.min(w,h)*.42,ox=w/2,oy=h/2;cx.clearRect(0,0,w,h);
 cx.strokeStyle='#2b3a4d';cx.lineWidth=3;cx.beginPath();cx.arc(ox,oy,r,0,7);cx.stroke();
 cx.beginPath();cx.moveTo(ox-r,oy);cx.lineTo(ox+r,oy);cx.moveTo(ox,oy-r);cx.lineTo(ox,oy+r);cx.stroke();
 cx.fillStyle=drag?'#3b82f6':'#5a7aa8';cx.beginPath();cx.arc(ox+joy.x*r,oy-joy.y*r,r*.22,0,7);cx.fill()}
function setJ(ev){const b=cv.getBoundingClientRect(),r=Math.min(b.width,b.height)*.42;
 let x=(ev.clientX-b.left-b.width/2)/r,y=-(ev.clientY-b.top-b.height/2)/r;const m=Math.hypot(x,y);if(m>1){x/=m;y/=m}
 joy.x=Math.abs(x)<.08?0:x;joy.y=Math.abs(y)<.08?0:y;dj()}
cv.onpointerdown=e=>{drag=true;cv.setPointerCapture(e.pointerId);setJ(e)};cv.onpointermove=e=>{if(drag)setJ(e)};
cv.onpointerup=cv.onpointercancel=()=>{drag=false;joy={x:0,y:0};dj()};
setInterval(()=>send('J,'+joy.x.toFixed(2)+','+joy.y.toFixed(2)),50);
const pl=$('plot'),px=pl.getContext('2d'),hist=[];
function draw(){fit(pl);const w=pl.width,h=pl.height;px.clearRect(0,0,w,h);px.strokeStyle='#223';px.beginPath();px.moveTo(0,h/2);px.lineTo(w,h/2);px.stroke();
 px.strokeStyle='#4ade80';px.lineWidth=2;px.beginPath();hist.forEach((v,i)=>{const x=i/160*w,y=h/2-Math.max(-20,Math.min(20,v))/20*h/2;i?px.lineTo(x,y):px.moveTo(x,y)});px.stroke();
 px.fillStyle='#889';px.font=(11*devicePixelRatio)+'px sans-serif';px.fillText('tilt +-20 deg',6,14*devicePixelRatio)}
addEventListener('resize',()=>{dj();draw()});dj();draw();connect();
</script></body></html>)rawliteral";
