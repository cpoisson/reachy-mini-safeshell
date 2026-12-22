"""The page of ``safeshell-monitor``: one self-contained HTML document (no external resource)."""

PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>SafeShell monitor</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
body{font:15px/1.4 system-ui,-apple-system,Segoe UI,sans-serif;margin:0;background:#f4f5f7;color:#1d2330}
main{max-width:1100px;margin:0 auto;padding:16px}
#status{border-radius:10px;padding:14px 18px;color:#fff;background:#7a8394;margin-bottom:12px}
#status h1{margin:0;font-size:30px}
#status ul{margin:6px 0 0;padding-left:20px}
.s-ok{background:#1f8a4c!important}.s-look{background:#c98500!important}.s-contact{background:#c62828!important}
.s-none{background:#6b7280!important}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(250px,1fr));gap:12px}
.card{background:#fff;border-radius:10px;padding:12px 14px;box-shadow:0 1px 2px #0001}
.card h2{font-size:13px;text-transform:uppercase;letter-spacing:.05em;color:#6b7280;margin:0 0 6px}
.big{font-size:28px;font-weight:600}
table{border-collapse:collapse;width:100%}td{padding:2px 0}td:last-child{text-align:right;font-variant-numeric:tabular-nums}
.wide{grid-column:1/-1}canvas{width:100%;height:180px}
.k{color:#6b7280}.legend span{display:inline-block;margin-right:14px}.legend i{display:inline-block;width:18px;height:3px;vertical-align:middle;margin-right:4px}
</style></head><body><main>
<div id="status"><h1 id="st">no data</h1><ul id="why"></ul></div>
<div class="grid">
 <div class="card"><h2>Move</h2><div class="big" id="move">-</div><table>
  <tr><td class="k">motors</td><td id="mode">-</td></tr><tr><td class="k">sleep pose</td><td id="sleep">-</td></tr></table></div>
 <div class="card"><h2>Head clearance (measured)</h2><div class="big" id="head">-</div><table>
  <tr><td class="k">minimum</td><td id="hmin">-</td></tr><tr><td class="k">at</td><td id="hminat">-</td></tr></table></div>
 <div class="card"><h2>Rod to rim (measured)</h2><div class="big" id="rod">-</div><table>
  <tr><td class="k">minimum</td><td id="rmin">-</td></tr><tr><td class="k">at</td><td id="rminat">-</td></tr></table></div>
 <div class="card wide"><h2>Clearance, last 30 s</h2>
  <div class="legend"><span><i style="background:#2563eb"></i>head</span><span><i style="background:#ea580c"></i>rod</span>
  <span><i style="background:#c98500"></i>3 mm</span><span><i style="background:#c62828"></i>0 mm</span></div>
  <canvas id="plot" width="1060" height="180"></canvas></div>
 <div class="card" id="fcard"><h2>Filter, last 10 s</h2><table>
  <tr><td class="k">class</td><td id="cls">-</td></tr>
  <tr><td class="k">change now</td><td id="chg">-</td></tr>
  <tr><td class="k">change max</td><td id="chgmax">-</td></tr>
  <tr><td class="k">change mean</td><td id="chgmean">-</td></tr>
  <tr><td class="k">change max, reachable requests</td><td id="chgreach">-</td></tr>
  <tr><td class="k">unreachable requests</td><td id="unr">-</td></tr>
  <tr><td class="k">late ticks</td><td id="late">-</td></tr>
  <tr><td class="k">holds</td><td id="holds">-</td></tr>
  <tr><td class="k">NoSafeOutput</td><td id="nso">-</td></tr>
  <tr><td class="k">latched</td><td id="latch">-</td></tr>
  <tr><td class="k">unlatch (10 s / run)</td><td id="unl">-</td></tr></table></div>
 <div class="card" id="tcard"><h2>Filter step time, last 10 s</h2><table>
  <tr><td class="k">p50</td><td id="p50">-</td></tr><tr><td class="k">p99</td><td id="p99">-</td></tr>
  <tr><td class="k">max</td><td id="pmax">-</td></tr><tr><td class="k">tick budget</td><td id="budget">-</td></tr>
  <tr><td class="k">steps</td><td id="steps">-</td></tr><tr><td class="k">dropped / malformed</td><td id="drop">-</td></tr></table></div>
 <div class="card"><h2>Data</h2><table>
  <tr><td class="k">robot state age</td><td id="sage">-</td></tr><tr><td class="k">samples</td><td id="nsamp">-</td></tr>
  <tr><td class="k">trace age</td><td id="tage">-</td></tr><tr><td class="k">worst so far</td><td id="worst">-</td></tr>
  <tr><td class="k">record</td><td id="out">-</td></tr></table></div>
</div></main>
<script>
const $=id=>document.getElementById(id);
const f1=(x,u)=>x==null?"-":x.toFixed(1)+(u||"");
const f2=(x,u)=>x==null?"-":x.toFixed(2)+(u||"");
const CLS={"all right":"s-ok","look":"s-look","contact predicted":"s-contact","no data":"s-none"};
function at(m){return m==null?"-":(m.move?m.move+", ":"")+(m.ago_s==null?"":m.ago_s.toFixed(0)+" s ago")}
function setStatus(st,reasons){
  const s=$("status");s.className=CLS[st]||"s-none";$("st").textContent=st;
  const ul=$("why");ul.innerHTML="";for(const r of reasons){const li=document.createElement("li");li.textContent=r;ul.appendChild(li)}
}
function plot(p,th){
  const c=$("plot"),g=c.getContext("2d"),W=c.width,H=c.height;g.clearRect(0,0,W,H);
  const lo=-3,hi=20,y=v=>H-(Math.max(lo,Math.min(hi,v))-lo)/(hi-lo)*H,x=t=>W+t/30*W;
  g.font="11px system-ui";g.fillStyle="#6b7280";
  for(const [v,col] of [[th.head_near,"#c98500"],[0,"#c62828"]]){g.strokeStyle=col;g.setLineDash([4,4]);g.beginPath();g.moveTo(0,y(v));g.lineTo(W,y(v));g.stroke()}
  g.setLineDash([]);for(const v of [10,20]){g.fillText(v+" mm",2,y(v)+12)}
  for(const [i,col] of [[1,"#2563eb"],[2,"#ea580c"]]){g.strokeStyle=col;g.lineWidth=2;g.beginPath();let first=true;
    for(const q of p){if(q[i]==null)continue;const X=x(q[0]),Y=y(q[i]);if(first){g.moveTo(X,Y);first=false}else g.lineTo(X,Y)}g.stroke()}
}
async function tick(){
  let d;
  try{const r=await fetch("/status.json",{cache:"no-store",signal:AbortSignal.timeout(1500)});d=await r.json()}
  catch(e){setStatus("no data",["Monitor not responding"]);return}
  setStatus(d.status,d.reasons.map(r=>r.text));
  $("move").textContent=d.move||"-";$("mode").textContent=d.mode||"-";$("sleep").textContent=d.sleep?"yes":"no";
  $("head").textContent=f1(d.head_mm," mm");$("rod").textContent=d.rod_mm==null?"-":f1(d.rod_mm," mm")+" (rod "+d.rod+")";
  $("hmin").textContent=d.min_head?f1(d.min_head.mm," mm"):"-";$("hminat").textContent=at(d.min_head);
  $("rmin").textContent=d.min_rod?f1(d.min_rod.mm," mm")+" (rod "+d.min_rod.rod+")":"-";$("rminat").textContent=at(d.min_rod);
  plot(d.plot,d.thresholds);
  const f=d.filter;$("fcard").style.display=$("tcard").style.display=d.trace?"":"none";
  if(f){
    $("cls").textContent=(f.cls||"-")+(f.protected?" (protected)":"");
    $("chg").textContent=f.e_mm==null?"-":f1(f.e_mm," mm")+" / "+f1(f.e_deg,"°");
    $("chgmax").textContent=f.max_mm==null?"-":f1(f.max_mm," mm")+" / "+f1(f.max_deg,"°");
    $("chgmean").textContent=f2(f.mean_mm," mm");
    $("chgreach").textContent=f.reach_max_mm==null?"-":f1(f.reach_max_mm," mm")+" / "+f1(f.reach_max_deg,"°");
    $("unr").textContent=f.unreachable+" of "+f.ticks;
    $("late").textContent=f.late+" of "+f.ticks;$("holds").textContent=f.holds;$("nso").textContent=f.nso;
    $("latch").textContent=f.latched?"yes":"no";$("unl").textContent=f.unlatches_window+" / "+f.unlatches;
    $("p50").textContent=f2(f.p50," ms");$("p99").textContent=f2(f.p99," ms");$("pmax").textContent=f2(f.max_ms," ms");
    $("budget").textContent=f1(f.budget_ms," ms");$("steps").textContent=f.steps_total;
    $("drop").textContent=f.dropped+" / "+f.malformed;$("tage").textContent=f.age_s==null?"-":f1(f.age_s," s");
  }else{$("tage").textContent=d.trace?"-":"no trace"}
  $("sage").textContent=d.state_age_s==null?"-":f1(d.state_age_s," s");$("nsamp").textContent=d.samples;
  $("worst").textContent=d.worst?d.worst.level+": "+d.worst.text+" ("+d.worst.ago_s.toFixed(0)+" s ago)":"-";
  $("out").textContent=d.out;
}
tick();setInterval(tick,250);
</script></body></html>
"""
