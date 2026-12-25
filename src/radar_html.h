#pragma once
const char RADAR_HTML[] = R"RADAR(<!DOCTYPE html>
<html lang="vi"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no"><title>RobotS3 — Radar CSI 1 link</title>
<style>
:root{--bg:#040a0f;--panel:#08141d;--line:#153447;--cyan:#4de3ff;--green:#39ffb0;--warm:#ffb454;--hot:#ff5d3a;--muted:#7da6b8;--text:#d8f5ff}
*{box-sizing:border-box}
html,body{margin:0;background:radial-gradient(circle at 50% 0,#0b2230 0,#040a0f 55%);color:var(--text);font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace}
body{padding:10px;min-height:100vh}
.wrap{max-width:540px;margin:0 auto}
header{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:8px}
h1{font-size:15px;letter-spacing:1.5px;margin:0;color:var(--cyan)}
.pill{font-size:10px;border:1px solid var(--line);border-radius:99px;padding:3px 7px;color:var(--muted);white-space:nowrap}
.card{background:linear-gradient(180deg,rgba(10,28,40,.95),rgba(5,15,23,.95));border:1px solid var(--line);border-radius:14px;padding:10px;margin-bottom:8px;box-shadow:0 0 24px rgba(20,180,220,.06)}
.state{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:8px}
#stateText{font-size:14px;font-weight:700;letter-spacing:.4px}
#subText{font-size:10px;color:var(--muted);text-align:right}
.radarWrap{display:flex;justify-content:center}
canvas{display:block;max-width:100%}
#radar{width:100%;height:auto;aspect-ratio:1/1;max-width:340px}
.grid2{display:grid;grid-template-columns:1fr 1fr;gap:6px}
.stat{background:#07131c;border:1px solid #102b3b;border-radius:9px;padding:6px 8px}
.stat .k{font-size:9px;color:var(--muted);letter-spacing:.4px}
.stat .v{font-size:13px;margin-top:1px;color:var(--text)}
.bar{height:7px;background:#0d2230;border-radius:99px;overflow:hidden;margin-top:6px;border:1px solid #123446}
.bar>i{display:block;height:100%;width:0%;background:linear-gradient(90deg,#28a9d8,#39ffb0 45%,#ffb454 72%,#ff5d3a);transition:width .12s linear}
.buttons{display:flex;gap:6px;margin-top:8px;flex-wrap:wrap}
button{flex:1;min-width:88px;background:#0c2232;color:var(--text);border:1px solid #1b4a63;border-radius:10px;padding:10px 8px;font-family:inherit;font-size:12px;cursor:pointer}
button:active{background:#15405a}
button:disabled{opacity:.5}
.note{font-size:9.5px;line-height:1.45;color:var(--muted);margin-top:6px}
.legend{display:flex;justify-content:space-between;font-size:9px;color:var(--muted);margin-top:4px}
#toast{position:fixed;left:50%;bottom:16px;transform:translateX(-50%);background:#0d2c3c;border:1px solid #2a728f;padding:8px 12px;border-radius:10px;font-size:11px;opacity:0;transition:opacity .2s;pointer-events:none;max-width:90vw;text-align:center;z-index:9}
#toast.on{opacity:1}
.chartTitle{display:flex;justify-content:space-between;font-size:10px;color:var(--muted);margin-bottom:4px;gap:6px}
#chart,#wf{width:100%;height:auto}
</style></head><body><div class="wrap">
<header><h1>RADAR CSI · 1 LINK</h1><div class="pill">KHÔNG CÓ HƯỚNG</div></header>
<div class="card">
 <div class="state"><div id="stateText">ĐANG KẾT NỐI…</div><div id="subText">chờ dữ liệu</div></div>
 <div class="radarWrap"><canvas id="radar" width="340" height="340"></canvas></div>
 <div class="bar"><i id="metricBar"></i></div>
 <div class="legend"><span>metric / ngưỡng hiệu dụng</span><span id="thrText">ngưỡng —</span></div>
 <div id="eyeText" class="note" style="margin-top:4px">MẮT OLED: —</div>
 <div class="grid2" style="margin-top:8px">
  <div class="stat"><div class="k">METRIC</div><div class="v" id="vMetric">—</div></div>
  <div class="stat"><div class="k">BASELINE</div><div class="v" id="vBase">—</div></div>
  <div class="stat"><div class="k">THRESHOLD (hiệu dụng)</div><div class="v" id="vThr">—</div></div>
  <div class="stat"><div class="k">SAMPLES / AGE</div><div class="v" id="vSamples">—</div></div>
 </div>
 <div class="buttons"><button id="bCal">Hiệu chỉnh 10s</button><button id="bCsi">Tắt CSI</button><button id="bPause">Tạm dừng</button><button id="bFull">Toàn màn hình</button></div>
 <div class="note">Radar 1 link: chỉ phát hiện chuyển động, <b>không có hướng hay khoảng cách</b>. Vệt quét chạy theo <b>thời gian</b>; không có chấm mục tiêu giả. Robot đang chạy thì cảm biến tạm nghỉ. Mắt OLED đảo qua lại chỉ là biểu cảm.</div>
</div>
<div class="card"><div class="chartTitle"><span>METRIC 60 GIÂY</span><span id="chartInfo">—</span></div><canvas id="chart" width="480" height="150"></canvas></div>
<div class="card"><div class="chartTitle"><span>WATERFALL 32 DẢI SUBCARRIER</span><span>Δ% / baseline (±35% full scale, mới nhất ở dưới)</span></div><canvas id="wf" width="480" height="240"></canvas><div class="legend"><span style="color:#3d9cff">▼ giảm</span><span>0</span><span style="color:#ff6a3d">tăng ▲</span></div></div>
<div class="note" style="text-align:center">RobotS3 · fw1.2.2 · LAN only</div>
</div><div id="toast"></div>
<script>
(function(){
var R=document.getElementById('radar'),rx=R.getContext('2d');
var CH=document.getElementById('chart'),cx=CH.getContext('2d');
var WF=document.getElementById('wf'),wx=WF.getContext('2d');
var stateEl=document.getElementById('stateText'),subEl=document.getElementById('subText');
var toastEl=document.getElementById('toast');
var data=null,paused=false,timer=null,prevMotion=false,prevPresent=false,motionPulse=0,lastPulse=0;
var hist=[],rows=[],sweepAng=0;
function toast(t){toastEl.textContent=t;toastEl.classList.add('on');clearTimeout(toast._t);toast._t=setTimeout(function(){toastEl.classList.remove('on');},2600);}
function stateText(){
 if(!data)return 'ĐANG KẾT NỐI…';
 if(data.enabled===false)return 'CSI ĐANG TẮT';
 if(data.busy)return 'CẢM BIẾN NGHỈ (ROBOT ĐANG CHẠY)';
 if(data.calib)return 'ĐANG HIỆU CHUẨN…';
 if(data.glance)return 'ĐỈNH NGẮN — MẮT NGÓ';
 if(data.motion)return 'CÓ CHUYỂN ĐỘNG';
 if(data.present)return 'CÓ HIỆN DIỆN / CHUYỂN ĐỘNG GẦN ĐÂY';
 return 'TRỐNG';
}
function tal(t){return t?t.toFixed(4):'—';}
function updateUI(){
 if(!data)return;
 var thrEff=Math.max(data.thr||0,(data.baseline||0)*3);
 stateEl.textContent=paused?'TẠM DỪNG':stateText();
 stateEl.style.color=paused?'#ffb454':data.enabled===false?'#7da6b8':data.busy?'#ffb454':data.calib?'#ffb454':(data.motion||data.present||data.glance)?'#ff5d3a':'#39ffb0';
 subEl.textContent=paused?'đã tạm dừng poll':'age '+data.age_ms+' ms · samples '+data.samples;
 document.getElementById('eyeText').textContent='MẮT OLED: '+(paused?'TẠM DỪNG':data.enabled===false?'CSI ĐANG TẮT':data.busy?'NGHỈ (ROBOT ĐANG CHẠY)':data.calib?'—':((data.motion||data.present)?'ĐANG NGÓ + CHỚP':(data.glance?'ĐANG NGÓ (ĐỈNH NGẮN)':'BÌNH THƯỜNG')));
 var bCsi=document.getElementById('bCsi'); if(bCsi) bCsi.textContent=(data.enabled===false)?'Bật CSI':'Tắt CSI';
 document.getElementById('vMetric').textContent=tal(data.metric);
 document.getElementById('vBase').textContent=tal(data.baseline);
 document.getElementById('vThr').textContent=tal(thrEff);
 document.getElementById('vSamples').textContent=data.samples+' / '+data.age_ms+' ms';
 document.getElementById('thrText').textContent='ngưỡng '+tal(thrEff);
 var pct=Math.max(0,Math.min(100,(data.metric||0)/Math.max(thrEff,0.001)*100));
 document.getElementById('metricBar').style.width=pct.toFixed(1)+'%';
 document.getElementById('chartInfo').textContent='mới nhất '+tal(data.metric)+' · ngưỡng '+tal(thrEff);
}
function pushData(j){
 var now=performance.now();
 hist.push({t:now,m:j.metric,p:!!(j.present||j.motion)});
 if(hist.length>650)hist.shift();
 if(Array.isArray(j.delta)){rows.push(j.delta.slice(0,32));if(rows.length>120)rows.shift();}
 if(j.motion&&!prevMotion){motionPulse=1;lastPulse=now;}
 prevMotion=!!j.motion;prevPresent=!!j.present;
 drawHistory();drawWf();
}
function drawHistory(){
 var W=CH.width,H=CH.height;cx.clearRect(0,0,W,H);
 cx.fillStyle='#040d14';cx.fillRect(0,0,W,H);
 if(!hist.length){cx.fillStyle='#7da6b8';cx.font='11px monospace';cx.fillText('Đang chờ mẫu CSI…',12,24);return;}
 var now=performance.now(),start=now-60000;
 var thrE=data?Math.max(data.thr||0,(data.baseline||0)*3):0.12;
 var maxY=Math.max(0.5,thrE*1.3,0.05);
 for(var i=0;i<hist.length;i++){if(hist[i].m>maxY)maxY=hist[i].m;}
 maxY*=1.12;
 function X(t){return 36+(Math.max(start,Math.min(now,t))-start)/60000*(W-46);}
 function Y(v){return H-20-(Math.max(0,Math.min(maxY,v))/maxY)*(H-34);}
 cx.strokeStyle='#123446';cx.lineWidth=1;cx.font='9px monospace';cx.fillStyle='#6b93a4';
 for(var g=0;g<=4;g++){var gy=Y(maxY*g/4);cx.beginPath();cx.moveTo(36,gy);cx.lineTo(W-8,gy);cx.stroke();cx.fillText((maxY*g/4).toFixed(2),2,gy+3);}
 for(var s=0;s<=6;s++){var gx=36+s/6*(W-46);cx.beginPath();cx.moveTo(gx,H-20);cx.lineTo(gx,10);cx.stroke();cx.fillText((60-s*10)+'s',Math.min(gx,W-26),H-7);}
 for(var k=1;k<hist.length;k++){
  var a=hist[k-1],b=hist[k];
  if(b.p){var xa=X(a.t),xb=X(b.t);cx.fillStyle='rgba(255,93,58,.10)';cx.fillRect(xa,8,Math.max(1,xb-xa),H-28);}
 }
 cx.strokeStyle='rgba(77,227,255,.75)';cx.setLineDash([4,3]);cx.beginPath();cx.moveTo(36,Y(thrE));cx.lineTo(W-8,Y(thrE));cx.stroke();cx.setLineDash([]);
 cx.strokeStyle='#39ffb0';cx.lineWidth=1.6;cx.beginPath();var began=false;
 for(var j=0;j<hist.length;j++){var p=hist[j];if(p.t<start)continue;var xx=X(p.t),yy=Y(p.m);if(!began){cx.moveTo(xx,yy);began=true;}else cx.lineTo(xx,yy);}
 cx.stroke();
}
function drawWf(){
 var W=WF.width,H=WF.height;wx.fillStyle='#040d14';wx.fillRect(0,0,W,H);
 var cols=32,cw=W/cols,rowH=2;
 for(var r=0;r<rows.length;r++){
  var yy=H-(rows.length-r)*rowH;
  for(var c=0;c<cols;c++){
   var v=rows[r][c]||0,al=0.06+0.94*Math.pow(Math.min(1,Math.abs(v)/35),1.3);
   if(v>=0)wx.fillStyle='rgba(255,106,61,'+al.toFixed(2)+')';else wx.fillStyle='rgba(61,156,255,'+al.toFixed(2)+')';
   wx.fillRect(c*cw,yy,cw-0.3,rowH);
  }
 }
 for(var rr=0;rr<4;rr++){var gy=H-(rr+1)*(H/5);wx.strokeStyle='#102b3b';wx.beginPath();wx.moveTo(0,gy);wx.lineTo(W,gy);wx.stroke();}
}
function drawRadar(ts){
 requestAnimationFrame(drawRadar);
 var W=R.width,H=R.height,cx0=W/2,cy0=H/2,rad=W/2-20;
 rx.clearRect(0,0,W,H);
 var bg=rx.createRadialGradient(cx0,cy0,8,cx0,cy0,rad);
 bg.addColorStop(0,'#0b2b3a');bg.addColorStop(1,'#03090f');rx.fillStyle=bg;rx.beginPath();rx.arc(cx0,cy0,rad,0,7);rx.fill();
 rx.strokeStyle='#16455c';rx.lineWidth=1;
 for(var i=1;i<=4;i++){rx.beginPath();rx.arc(cx0,cy0,rad*i/4,0,7);rx.stroke();}
 rx.beginPath();rx.moveTo(cx0-rad,cy0);rx.lineTo(cx0+rad,cy0);rx.moveTo(cx0,cy0-rad);rx.lineTo(cx0,cy0+rad);rx.stroke();
 if(!paused)sweepAng=(ts/1000*1.25)%(Math.PI*2);
 rx.save();rx.translate(cx0,cy0);rx.rotate(sweepAng);
 var gr=rx.createLinearGradient(0,0,rad,0);gr.addColorStop(0,'rgba(77,227,255,0)');gr.addColorStop(1,'rgba(77,227,255,.28)');
 rx.fillStyle=gr;rx.beginPath();rx.moveTo(0,0);rx.arc(0,0,rad,-0.24,0);rx.closePath();rx.fill();
 rx.strokeStyle='rgba(77,227,255,.75)';rx.beginPath();rx.moveTo(0,0);rx.lineTo(rad,0);rx.stroke();rx.restore();
 var d=data,thrE=d?Math.max(d.thr||0,(d.baseline||0)*3):0.12;
 var ratio=d?Math.max(0,Math.min(1.5,(d.metric||0)/Math.max(thrE,0.001))):0;
 var hot=!!(d&&(d.motion||d.present||d.glance));
 var glowR=24+ratio*rad*0.5;
 var gl=rx.createRadialGradient(cx0,cy0,0,cx0,cy0,glowR);
 if(hot){gl.addColorStop(0,'rgba(255,93,58,.34)');gl.addColorStop(.55,'rgba(255,180,84,.16)');gl.addColorStop(1,'rgba(255,93,58,0)');}
 else{gl.addColorStop(0,'rgba(57,255,176,.16)');gl.addColorStop(.55,'rgba(77,227,255,.07)');gl.addColorStop(1,'rgba(77,227,255,0)');}
 rx.fillStyle=gl;rx.beginPath();rx.arc(cx0,cy0,glowR,0,7);rx.fill();
 rx.fillStyle=d&&(d.present||d.motion)?'rgba(255,120,70,.65)':'rgba(57,255,176,.5)';
 rx.beginPath();rx.arc(cx0,cy0,4+ratio*4,0,7);rx.fill();
 if(motionPulse>0&&!paused){
  var age=(performance.now()-lastPulse)/900;if(age>1){motionPulse=0;}else{
   for(var p=0;p<3;p++){var rr=rad*(0.25+0.75*age)+p*8;var al=Math.max(0,0.35*(1-age)-p*0.07);if(al<=0)continue;rx.strokeStyle='rgba(255,140,80,'+al.toFixed(2)+')';rx.lineWidth=1.5;rx.beginPath();rx.arc(cx0,cy0,rr,0,7);rx.stroke();}
  }
 }
 rx.font='10px ui-monospace,monospace';rx.textAlign='center';
 rx.fillStyle='rgba(125,166,184,.85)';rx.fillText('VỆT QUÉT THỜI GIAN (KHÔNG PHẢI HƯỚNG)',cx0,18);
 rx.fillStyle=hot?'#ffb454':'#8bd6e8';rx.font='bold 13px ui-monospace,monospace';
 var lab=paused?'TẠM DỪNG':(!d?'CHỜ DỮ LIỆU':d.busy?'CẢM BIẾN NGHỈ':d.calib?'HIỆU CHUẨN':d.motion?'CHUYỂN ĐỘNG':d.present?'CÓ HIỆN DIỆN':d.glance?'ĐỈNH NGẮN':'TRỐNG');
 rx.fillText(lab,cx0,cy0+2);
 rx.fillStyle='rgba(125,166,184,.8)';rx.font='9px ui-monospace,monospace';rx.fillText('1 LINK · KHÔNG CÓ HƯỚNG',cx0,H-12);
}
async function poll(){
 if(paused)return;
 try{
  var r=await fetch('/api/radar',{credentials:'same-origin',cache:'no-store'});
  if(!r.ok)throw new Error(r.status===401?'Cần đăng nhập':'HTTP '+r.status);
  var j=await r.json();data=j;updateUI();pushData(j);
 }catch(e){
  stateEl.textContent='MẤT KẾT NỐI';stateEl.style.color='#ff5d3a';subEl.textContent=String(e&&e.message||e);
 }
 if(!paused)timer=setTimeout(poll,100);
}
document.getElementById('bCal').addEventListener('click',async function(){
 var b=this;b.disabled=true;
 try{
  var r=await fetch('/api/sense',{method:'POST',credentials:'same-origin',headers:{'Content-Type':'application/json'},body:JSON.stringify({calibrate:true})});
  if(r.ok){toast('Đang hiệu chỉnh 10 giây — giữ yên quanh robot');setTimeout(function(){b.disabled=false;},10500);}
  else if(r.status===409){toast('Robot đang chạy (busy) — chưa hiệu chỉnh được');setTimeout(function(){b.disabled=false;},1200);}
  else {var t=await r.text();toast('Lỗi '+r.status+' '+t.slice(0,60));setTimeout(function(){b.disabled=false;},1500);}
 }catch(e){toast('Mất kết nối');setTimeout(function(){b.disabled=false;},1500);}
});
document.getElementById('bPause').addEventListener('click',function(){
 paused=!paused;this.textContent=paused?'Tiếp tục':'Tạm dừng';
 if(paused){clearTimeout(timer);updateUI();toast('Đã tạm dừng nhận dữ liệu');}
 else{poll();toast('Đang nhận dữ liệu trở lại');}
});
document.getElementById('bCsi').addEventListener('click',async function(){
 var b=this, want=!(data&&data.enabled===false);
 b.disabled=true;
 try{
  var r=await fetch('/api/sense',{method:'POST',credentials:'same-origin',headers:{'Content-Type':'application/json'},body:JSON.stringify({enabled:want})});
  if(r.ok){var j=await r.json();data=j;updateUI();toast(want?'Đã bật lại dịch vụ CSI':'Đã tắt dịch vụ CSI — cảm biến nghỉ');}
  else {var t=await r.text();toast('Lỗi '+r.status+' '+t.slice(0,60));}
 }catch(e){toast('Mất kết nối');}
 b.disabled=false;
});
document.getElementById('bFull').addEventListener('click',function(){
 if(document.documentElement.requestFullscreen)document.documentElement.requestFullscreen().catch(function(){toast('Không hỗ trợ toàn màn hình');});
 else toast('Không hỗ trợ toàn màn hình');
});
document.addEventListener('visibilitychange',function(){
 if(document.hidden){clearTimeout(timer);}
 else if(!paused){clearTimeout(timer);poll();}
});
requestAnimationFrame(drawRadar);poll();
})();
</script></body></html>
)RADAR";
