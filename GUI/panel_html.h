#pragma once
#include <pgmspace.h>
static const char PANEL_HTML[] PROGMEM = R"rawliteral(<!doctype html>
<html lang="en">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<title>FP EMBED | Robot Controller</title>
<style>
* {
    box-sizing:border-box
}
body {
    margin:0;
    background:#0b1120;
    color:#e2e8f0;
    font:15px system-ui
}
main {
    max-width:1050px;
    margin:auto;
    padding:24px
}
header,.row {
    display:flex;
    gap:12px;
    align-items:center;
    flex-wrap:wrap;
    justify-content:space-between
}
small,label {
    color:#94a3b8
}
h1 {
    font-size:26px;
    margin:5px 0
}
h2 {
    font-size:17px
}
section,.metric {
    background:#131e30;
    border:1px solid #29374c;
    border-radius:16px;
    padding:18px
}
.metrics {
    display:grid;
    grid-template-columns:repeat(auto-fit,minmax(135px,1fr));
    gap:12px;
    margin:20px 0
}
.metric strong {
    display:block;
    font-size:27px;
    margin-top:8px
}
.grid {
    display:grid;
    grid-template-columns:1fr 1fr;
    gap:16px
}
button,input {
    font:inherit;
    border:1px solid #35465e;
    border-radius:9px;
    padding:10px;
    background:#1e293b;
    color:inherit
}
button {
    cursor:pointer
}
button:disabled {
    opacity:.4;
    cursor:default
}
.primary,.active {
    background:#075985;
    border-color:#38bdf8
}
.stop {
    background:#991b1b;
    border-color:#ef4444
}
canvas {
    width:100%;
    display:block;
    background:#0b1424;
    border-radius:12px
}
#joy {
    height:280px;
    touch-action:none
}
#plot {
    height:220px
}
.param {
    display:grid;
    grid-template-columns:70px 1fr 85px;
    gap:8px;
    align-items:center;
    margin:10px 0
}
.param input {
    width:100%;
    min-width:0
}
#status {
    color:#fbbf24
}
#host {
    width:150px
}
@media(max-width:680px) {
    .grid {
        grid-template-columns:1fr
    }
    main {
        padding:12px
    }
}
main {
    max-width:480px;
    padding:16px 14px calc(100px + env(safe-area-inset-bottom));
}
header {
    display:block
}
header>div+div {
    display:flex;
    align-items:center;
    gap:8px;
    margin-top:16px
}
#host {
    flex:1;
    min-width:0;
    width:100px
}
button {
    min-height:48px;
    touch-action:manipulation;
    font-weight:650
}
input {
    font-size:16px;
    min-height:44px
}
.grid {
    display:flex;
    flex-direction:column;
    gap:12px
}
.metrics {
    grid-template-columns:repeat(3,minmax(0,1fr));
    gap:6px;
    margin:12px 0
}
.metric {
    padding:10px;
    min-width:0
}
.metric strong {
    font-size:21px;
    overflow-wrap:anywhere
}
.metric small {
    font-size:11px
}
section {
    padding:14px
}
#joy {
    height:clamp(220px,36vh,320px);
    user-select:none;
    -webkit-user-select:none
}
#plot {
    height:160px
}
#rc,#auto {
    flex:1
}
.actions {
    position:fixed;
    bottom:0;
    left:50%;
    transform:translateX(-50%);
    width:min(100%,480px);
    background:#131e30;
    border-top:1px solid #35465e;
    padding:12px 14px calc(12px + env(safe-area-inset-bottom));
    z-index:10;
    margin:0;
    display:flex;
    gap:10px
}
.actions button {
    flex:1;
    min-height:56px
}
.actions .stop {
    flex:1.5
}
summary {
    cursor:pointer;
    padding:12px 0;
    font-weight:700
}
.param {
    grid-template-columns:64px minmax(0,1fr) 80px
}
.param input[type=range] {
    padding:0
}
h1 {
    font-size:23px
}
@media(max-width:350px) {
    .metrics {
        grid-template-columns:repeat(2,minmax(0,1fr))
    }
}
</style>
<main>
<header>
<div><small>FP / EMBED SYSTEMS</small>
<h1>Robot Control Center</h1><small>Self-balancing robot · ESP32</small>
</div>
<div><span id="status">OFFLINE</span> <input id="host" value="192.168.4.1" aria-label="Robot IP"><button id="connect">Connect</button>
</div>
</header>
<div class="metrics">
<div class="metric"><small>Pitch angle</small><strong id="tilt">--</strong>deg</div>
<div class="metric"><small>Velocity</small><strong id="speed">--</strong>m/s</div>
<div class="metric"><small>Battery</small><strong id="bat">--</strong>V</div>
<div class="metric"><small>Motor command</small><strong id="motor">--</strong>
</div>
<div class="metric"><small>Line position</small><strong id="line">--</strong>
</div>
</div>
<div class="grid">
<section>
<div class="row">
<h2>Drive control</h2><small id="state">UNKNOWN</small>
</div>
<div class="row"><button data-live id="rc">Manual RC</button><button data-live id="auto">Line AUTO</button>
</div>
<p><canvas id="joy"></canvas>
</p>
<div class="row"><small id="cmd">V 0.00 m/s · Yaw 0.00 rad/s</small>
</div>
<p class="actions"><button data-live class="primary" id="arm">ARM</button><button data-live class="stop" id="stop">STOP / DISARM</button>
</p><small>Hold robot upright before arming. Release joystick to return to zero speed. STOP disables balancing and robot may fall.</small>
</section>
<section>
<h2>Live pitch telemetry</h2><canvas id="plot"></canvas>
<p><small>Last 16 seconds · 10 Hz · degrees</small>
</p>
<details>
<summary>PID tuning</summary>
<div id="params"><small>Connect to load firmware parameters.</small>
</div>
<div class="row"><button data-live id="refresh">Read parameters</button><button data-live id="save">Save to flash</button>
</div>
</details>
</section>
</div>
<p><small id="log">Connect to robot Wi-Fi first. No telemetry is simulated.</small>
</p>
</main>
<script>
const $=id=>document.getElementById(id);
let ws=null,x=0,y=0,drag=false,history=[],last=0,params= {
}
,mode=-1;
const live=()=>ws&&ws.readyState===1;
function send(s) {
    if(live())ws.send(s)
}
function enable() {
    document.querySelectorAll('[data-live]').forEach(b=>b.disabled=!live())
}
function neutral() {
    drag=false;
    x=y=0;
    send('J,0,0');
    drawJoy()
}
function disconnect() {
    neutral();
    if(live()) {
        send('M,0');
        send('S')
    }
    if(ws)ws.close()
}
function connect() {
    if(ws&&ws.readyState<2) {
        disconnect();
        return
    }
    let host=$('host').value.trim();
    if(!/^[a-zA-Z0-9.-]+$/.test(host))return;
    let s;
    try {
        s=new WebSocket('ws://'+host+':81/')
    }
    catch(e) {
        $('log').textContent=e.message;
        return
    }
    ws=s;
    $('status').textContent='CONNECTING';
    $('connect').textContent='Disconnect';
    s.onopen=()=> {
        if(ws!==s)return;
        last=Date.now();
        $('status').textContent='ONLINE';
        $('status').style.color='#4ade80';
        enable();
        send('GET')
    }
    ;
    s.onclose=()=> {
        if(ws!==s)return;
        ws=null;
        neutral();
        enable();
        $('status').textContent='OFFLINE';
        $('status').style.color='#fbbf24';
        $('connect').textContent='Connect';
        $('state').textContent='UNKNOWN';
        ['tilt','speed','bat','motor','line'].forEach(k=>$(k).textContent='--');
        mode=-1;
        $('rc').classList.remove('active');
        $('auto').classList.remove('active')
    }
    ;
    s.onerror=()=> {
        $('log').textContent='Connection failed. Check robot Wi-Fi and IP.'
    }
    ;
    s.onmessage=e=> {
        let p=e.data.split(',');
        if(p[0]==='T'&&p.length>=9) {
            last=Date.now();
            let a=Number(p[1]);
            $('tilt').textContent=a.toFixed(1);
            $('speed').textContent=(+p[2]).toFixed(2);
            $('motor').textContent=(+p[3]).toFixed(2);
            $('state').textContent=['DISARMED','WAIT UPRIGHT','RUNNING'][+p[4]]||'UNKNOWN';
            mode=+p[5];
            $('rc').classList.toggle('active',mode===0);
            $('auto').classList.toggle('active',mode===1);
            $('bat').textContent=(+p[6]).toFixed(2);
            $('line').textContent=p[8]==='1'?'LOST':(+p[7]).toFixed(1);
            history.push(a);
            if(history.length>160)history.shift();
            drawPlot()
        }
        else if(p[0]==='D'&&p.length>=5) {
            parameter(p[1],+p[2],+p[3],+p[4])
        }
    }
}
function parameter(n,v,lo,hi) {
    if(![v,lo,hi].every(Number.isFinite)||hi<=lo)return;
    let r=params[n];
    if(!r) {
        if(!Object.keys(params).length)$('params').textContent='';
        let d=document.createElement('div');
        d.className='param';
        let l=document.createElement('label');
        l.textContent=n;
        let a=document.createElement('input'),b=document.createElement('input');
        a.type='range';
        b.type='number';
        for(let z of [a,b]) {
            z.min=lo;
            z.max=hi;
            z.step=(hi-lo)/1000
        }
        d.append(l,a,b);
        $('params').append(d);
        r=params[n]= {
            a,b
        }
        ;
        a.oninput=()=>b.value=(+a.value).toFixed(5);
        function apply(z) {
            let q=Number(z.value);
            if(!Number.isFinite(q)||!live())return;
            q=Math.max(lo,Math.min(hi,q));
            a.value=q;
            b.value=q;
            send('P,'+n+','+q)
        }
        a.onchange=()=>apply(a);
        b.onchange=()=>apply(b)
    }
    r.a.value=v;
    r.b.value=v
}
function ctx(id) {
    let c=$(id),r=c.getBoundingClientRect(),d=devicePixelRatio||1;
    c.width=r.width*d;
    c.height=r.height*d;
    let g=c.getContext('2d');
    g.scale(d,d);
    return [g,r.width,r.height]
}
function drawJoy() {
    let [g,w,h]=ctx('joy'),r=Math.min(w,h)*.38;
    g.translate(w/2,h/2);
    g.strokeStyle='#334155';
    for(let f of [.5,1]) {
        g.beginPath();
        g.arc(0,0,r*f,0,Math.PI*2);
        g.stroke()
    }
    g.beginPath();
    g.moveTo(-r,0);
    g.lineTo(r,0);
    g.moveTo(0,-r);
    g.lineTo(0,r);
    g.stroke();
    g.fillStyle='#38bdf8';
    g.beginPath();
    g.arc(x*r,-y*r,23,0,Math.PI*2);
    g.fill();
    $('cmd').textContent=`V ${(y*.4).toFixed(2)} m/s · Yaw ${(-x*2.2).toFixed(2)} rad/s`
}
function drawPlot() {
    let [g,w,h]=ctx('plot'),m=30,scale=Math.max(20,...history.map(Math.abs));
    g.font='11px system-ui';
    for(let f of [-1,-.5,0,.5,1]) {
        let yy=h/2-f*(h/2-12);
        g.strokeStyle='#29374c';
        g.beginPath();
        g.moveTo(m,yy);
        g.lineTo(w,yy);
        g.stroke();
        g.fillStyle='#94a3b8';
        g.fillText((f*scale).toFixed(0),3,yy+4)
    }
    g.strokeStyle='#38bdf8';
    g.lineWidth=2;
    g.beginPath();
    history.forEach((v,i)=> {
        let xx=m+i/159*(w-m),yy=h/2-v/scale*(h/2-12);
        i?g.lineTo(xx,yy):g.moveTo(xx,yy)
    }
    );
    g.stroke()
}
let c=$('joy'),pointer=null;
function move(e) {
    let b=c.getBoundingClientRect(),r=Math.min(b.width,b.height)*.38;
    x=(e.clientX-b.left-b.width/2)/r;
    y=-(e.clientY-b.top-b.height/2)/r;
    let a=Math.max(1,Math.hypot(x,y));
    x/=a;
    y/=a;
    if(Math.abs(x)<.08)x=0;
    if(Math.abs(y)<.08)y=0;
    drawJoy()
}
c.onpointerdown=e=> {
    if(!live()||mode!==0||drag)return;
    pointer=e.pointerId;
    drag=true;
    c.setPointerCapture(e.pointerId);
    move(e)
}
;
c.onpointermove=e=> {
    if(drag&&e.pointerId===pointer)move(e)
}
;
c.onpointerup=c.onpointercancel=c.onlostpointercapture=e=> {
    if(e.pointerId===pointer) {
        pointer=null;
        neutral()
    }
}
;
window.addEventListener('blur',neutral);
window.addEventListener('pagehide',disconnect);
document.addEventListener('visibilitychange',()=> {
    if(document.hidden) {
        neutral();
        if(live()) {
            send('M,0');
            send('S')
        }
    }
}
);
setInterval(()=> {
    if(live()) {
        if(Date.now()-last>1500) {
            $('log').textContent='Telemetry timeout; stopping connection.';
            disconnect();
            return
        }
        send(`J,${x.toFixed(2)},${y.toFixed(2)}`)
    }
}
,50);
$('connect').onclick=connect;
$('arm').onclick=()=> {
    neutral();
    if(confirm('Robot upright and area clear?'))send('A,1')
}
;
$('stop').onclick=()=> {
    neutral();
    send('M,0');
    send('S')
}
;
$('rc').onclick=()=> {
    neutral();
    send('M,0')
}
;
$('auto').onclick=()=> {
    neutral();
    if(confirm('Enable autonomous line following?'))send('M,1')
}
;
$('refresh').onclick=()=>send('GET');
$('save').onclick=()=> {
    if(confirm('Save current gains to flash?')) {
        send('SAVE');
        $('log').textContent='SAVE sent; firmware does not acknowledge persistence.'
    }
}
;
window.onresize=()=> {
    drawJoy();
    drawPlot()
}
;
if(location.hostname&&location.protocol==='http:')$('host').value=location.hostname;
enable();
drawJoy();
drawPlot();
</script>
</html>
)rawliteral";
