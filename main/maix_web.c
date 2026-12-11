#include "maix_web.h"
#include "maix_ai.h"
#include "maix_ble.h"
#include "maix_camera.h"
#include "maix_comm.h"
#include "maix_filters.h"
#include "maix_hw.h"
#include "maix_py.h"
#include "maix_radar.h"
#include "maix_sonic.h"
#include "maix_ui.h"
#include "maix_usb.h"
#include "maix_vec3d.h"
#include "maix_wifi.h"

#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cJSON.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "maix_web";

static httpd_handle_t s_srv_ide = NULL;
static httpd_handle_t s_srv_stream = NULL;

/* Full-screen live camera viewer (served on Hotspot root 192.168.4.1/ and /live) */
static const char k_fullscreen_html[] =
"<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>MaixP4-EYE Live</title><style>"
"html,body{margin:0;padding:0;width:100%;height:100%;background:#000;overflow:hidden}"
"#v{width:100vw;height:100vh;object-fit:contain;display:block;background:#000}"
"#ide{position:fixed;right:10px;bottom:10px;padding:5px 9px;background:rgba(15,23,42,.55);color:#cbd5e1;"
"border:1px solid rgba(148,163,184,.35);border-radius:6px;font:12px system-ui,sans-serif;text-decoration:none;opacity:.45}"
"#ide:hover{opacity:1;color:#00f5d4;border-color:#00f5d4}"
"</style></head><body>"
"<img id='v' alt='Live'>"
"<a id='ide' href='/ide'>Web IDE</a>"
"<script>"
"const v=document.getElementById('v');"
"function go(){v.src='http://'+location.hostname+':81/stream?t='+Date.now();}"
"v.onerror=()=>setTimeout(go,1200);"
"v.ondblclick=()=>{if(!document.fullscreenElement)document.documentElement.requestFullscreen().catch(()=>{});else document.exitFullscreen().catch(()=>{});};"
"go();"
"</script></body></html>";

/* Interactive 3D Vector Model Viewer (/3d) — offline-ready canvas 3D engine +
 * Phone IMU (DeviceOrientationEvent) tilt-to-orbit + Three.js JSON & glTF 2.0 download */
static const char k_vec3d_html[] =
"<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>MaixP4-EYE 3D Vector Model</title><style>"
"html,body{margin:0;height:100%;background:#060a16;color:#e2e8f0;font-family:system-ui,sans-serif;overflow:hidden}"
"#c{width:100vw;height:100vh;display:block;touch-action:none}"
".bar{position:fixed;top:10px;left:10px;right:10px;display:flex;flex-wrap:wrap;gap:6px;align-items:center;z-index:2}"
"button,a.btn{background:rgba(19,27,49,.85);color:#f8fafc;border:1px solid #334155;border-radius:6px;padding:6px 10px;font-size:12px;cursor:pointer;text-decoration:none}"
"button:hover,a.btn:hover{border-color:#00f5d4}button.on{background:#0f766e;border-color:#14b8a6}"
"#st{font-size:12px;color:#38bdf8;margin-left:auto;background:rgba(6,10,22,.7);padding:4px 8px;border-radius:6px}"
"</style></head><body>"
"<div class='bar'>"
"<button id='bLive' class='on' onclick='toggleLive()'>Live: ON</button>"
"<button id='bTex' class='on' onclick='toggleTex()'>Tex: ON</button>"
"<button id='bImu' onclick='toggleImu()'>Phone IMU: OFF</button>"
"<button onclick='resetView()'>Reset</button>"
"<button onclick=\"fetch('/api/vec3d/save',{method:'POST'}).then(r=>r.text()).then(alert)\">Save SD</button>"
"<a class='btn' href='/api/vec3d/gltf' download='vec3d_model.gltf'>.gltf</a>"
"<a class='btn' href='/api/vec3d/model' download='vec3d_model.three.json'>.three.json</a>"
"<a class='btn' href='/api/vec3d/texture.png' download='vec3d_tex.png'>_tex.png</a>"
"<a class='btn' href='/ide'>IDE</a>"
"<span id='st'>Loading...</span></div>"
"<canvas id='c'></canvas><script>"
"const cv=document.getElementById('c'),ctx=cv.getContext('2d');"
"let W=0,H=0,nodes=[],edges=[],tris=[],yaw=0,pitch=0,dist=2.8,drag=false,lx=0,ly=0,live=true,showTex=true,imu=false,imuBase=null;"
"const texImg=new Image();let texReady=false;texImg.onload=()=>{texReady=true;};"
"function resize(){W=cv.width=innerWidth*devicePixelRatio;H=cv.height=innerHeight*devicePixelRatio;}"
"addEventListener('resize',resize);resize();"
"cv.onpointerdown=e=>{drag=true;lx=e.clientX;ly=e.clientY;};"
"addEventListener('pointerup',()=>drag=false);"
"addEventListener('pointermove',e=>{if(!drag)return;yaw+=(e.clientX-lx)*0.45;pitch=Math.max(-85,Math.min(85,pitch+(e.clientY-ly)*0.45));lx=e.clientX;ly=e.clientY;});"
"cv.onwheel=e=>{e.preventDefault();dist=Math.max(0.8,Math.min(8,dist+e.deltaY*0.002));};"
"function resetView(){yaw=0;pitch=0;dist=2.8;imuBase=null;}"
"function toggleLive(){live=!live;document.getElementById('bLive').textContent='Live: '+(live?'ON':'OFF');document.getElementById('bLive').classList.toggle('on',live);}"
"function toggleTex(){showTex=!showTex;document.getElementById('bTex').textContent='Tex: '+(showTex?'ON':'OFF');document.getElementById('bTex').classList.toggle('on',showTex);}"
"async function toggleImu(){"
"if(!imu&&typeof DeviceOrientationEvent!=='undefined'&&typeof DeviceOrientationEvent.requestPermission==='function'){"
"try{await DeviceOrientationEvent.requestPermission();}catch(e){}}"
"imu=!imu;imuBase=null;document.getElementById('bImu').textContent='Phone IMU: '+(imu?'ON':'OFF');document.getElementById('bImu').classList.toggle('on',imu);}"
"addEventListener('deviceorientation',e=>{if(!imu||e.alpha==null)return;"
"if(!imuBase)imuBase={a:e.alpha,b:e.beta||0};"
"yaw=(e.alpha-imuBase.a)*1.4;pitch=Math.max(-80,Math.min(80,((e.beta||0)-imuBase.b)*1.2));});"
"async function poll(){if(!live)return;try{const j=await(await fetch('/api/vec3d/model')).json();"
"nodes=j.nodes||[];edges=j.edges||[];tris=j.triangles||[];"
"if(j.hasTexture)texImg.src='/api/vec3d/texture.png?t='+Date.now();"
"document.getElementById('st').textContent=`N:${nodes.length} T:${tris.length} Y:${yaw.toFixed(0)} P:${pitch.toFixed(0)}`;"
"}catch(e){}}"
"function proj(x,y,z,cx,cy,cz,cyw,syw,cp,sp){"
"let px=x-cx,py=y-cy,pz=z-cz;"
"let x1=px*cyw+pz*syw,z1=-px*syw+pz*cyw;"
"let y2=py*cp-z1*sp,z2=py*sp+z1*cp+dist;"
"if(z2<0.2)return null;const f=Math.min(W,H)*0.65/z2;"
"return [W/2+x1*f,H/2-y2*f,z2];}"
"function drawTriTex(x0,y0,x1,y1,x2,y2,u0,v0,u1,v1,u2,v2){"
"const det=(u1-u0)*(v2-v0)-(u2-u0)*(v1-v0);if(Math.abs(det)<1e-3)return;"
"ctx.save();ctx.beginPath();ctx.moveTo(x0,y0);ctx.lineTo(x1,y1);ctx.lineTo(x2,y2);ctx.closePath();ctx.clip();"
"const a=((x1-x0)*(v2-v0)-(x2-x0)*(v1-v0))/det,b=((x2-x0)*(u1-u0)-(x1-x0)*(u2-u0))/det,c=x0-a*u0-b*v0;"
"const d=((y1-y0)*(v2-v0)-(y2-y0)*(v1-v0))/det,e=((y2-y0)*(u1-u0)-(y1-y0)*(u2-u0))/det,f=y0-d*u0-e*v0;"
"ctx.transform(a,d,b,e,c,f);ctx.drawImage(texImg,0,0);ctx.restore();}"
"function draw(){ctx.fillStyle='#060a16';ctx.fillRect(0,0,W,H);"
"let cx=0,cy=0,cz=-1.25;if(nodes.length){cz=0;for(const n of nodes){cx+=n[0];cy+=n[1];cz+=n[2];}cx/=nodes.length;cy/=nodes.length;cz/=nodes.length;}"
"const yr=yaw*Math.PI/180,pr=pitch*Math.PI/180,cyw=Math.cos(yr),syw=Math.sin(yr),cp=Math.cos(pr),sp=Math.sin(pr);"
"ctx.strokeStyle='#17243d';ctx.lineWidth=1;"
"for(let g=-3;g<=3;g++){const a=proj(cx+g*0.45,cy-0.8,cz-1.35,cx,cy,cz,cyw,syw,cp,sp),b=proj(cx+g*0.45,cy-0.8,cz+1.35,cx,cy,cz,cyw,syw,cp,sp);"
"if(a&&b){ctx.beginPath();ctx.moveTo(a[0],a[1]);ctx.lineTo(b[0],b[1]);ctx.stroke();}"
"const c=proj(cx-1.35,cy-0.8,cz+g*0.45,cx,cy,cz,cyw,syw,cp,sp),d=proj(cx+1.35,cy-0.8,cz+g*0.45,cx,cy,cz,cyw,syw,cp,sp);"
"if(c&&d){ctx.beginPath();ctx.moveTo(c[0],c[1]);ctx.lineTo(d[0],d[1]);ctx.stroke();}}"
"const P=nodes.map(n=>proj(n[0],n[1],n[2],cx,cy,cz,cyw,syw,cp,sp));"
"if(showTex&&texReady&&tris.length){"
"const order=tris.map((t,i)=>({t,z:((P[t[0]]?.[2]||9)+(P[t[1]]?.[2]||9)+(P[t[2]]?.[2]||9))/3})).sort((a,b)=>b.z-a.z);"
"for(const o of order){const[i0,i1,i2]=o.t;const p0=P[i0],p1=P[i1],p2=P[i2];if(!p0||!p1||!p2)continue;"
"const n0=nodes[i0],n1=nodes[i1],n2=nodes[i2];"
"drawTriTex(p0[0],p0[1],p1[0],p1[1],p2[0],p2[1],n0[6],n0[7],n1[6],n1[7],n2[6],n2[7]);}}"
"ctx.lineWidth=(showTex?0.8:1.6)*devicePixelRatio;"
"for(const e of edges){const a=P[e[0]],b=P[e[1]];if(!a||!b)continue;"
"const n=nodes[e[0]];ctx.strokeStyle=showTex?'rgba(0,245,212,0.35)':`rgb(${Math.max(40,n[3])},${Math.max(120,n[4])},${Math.max(140,n[5])})`;"
"ctx.beginPath();ctx.moveTo(a[0],a[1]);ctx.lineTo(b[0],b[1]);ctx.stroke();}"
"if(!showTex){for(let i=0;i<P.length;i++){const p=P[i];if(!p)continue;const n=nodes[i];"
"ctx.fillStyle=`rgb(${Math.max(80,n[3])},${Math.max(180,n[4])},${Math.max(160,n[5])})`;"
"ctx.beginPath();ctx.arc(p[0],p[1],Math.max(2,5/p[2])*devicePixelRatio,0,6.28);ctx.fill();}}"
"requestAnimationFrame(draw);}poll();setInterval(poll,700);draw();"
"</script></body></html>";

/* Embedded offline-ready MaixVision Web IDE */
static const char k_index_html[] =
"<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>MaixOS P4-EYE IDE</title><style>"
"*{box-sizing:border-box;font-family:system-ui,-apple-system,sans-serif}"
"body{margin:0;background:#0b1020;color:#e2e8f0;display:flex;flex-direction:column;min-height:100vh}"
"header{display:flex;flex-wrap:wrap;gap:8px;align-items:center;justify-content:space-between;padding:10px 14px;background:#131b31;border-bottom:1px solid #24304f}"
"header h1{margin:0;font-size:16px;color:#00f5d4}"
".hud{font-size:12px;color:#94a3b8;display:flex;gap:10px;flex-wrap:wrap}"
".grid{display:grid;grid-template-columns:360px 1fr;gap:12px;padding:12px;flex:1}"
"@media(max-width:860px){.grid{grid-template-columns:1fr}}"
".card{background:#131b31;border:1px solid #24304f;border-radius:10px;padding:10px;display:flex;flex-direction:column;gap:8px}"
".vid{width:100%;aspect-ratio:4/3;background:#000;border-radius:8px;object-fit:contain;border:1px solid #2d3c60}"
".row{display:flex;flex-wrap:wrap;gap:6px;align-items:center}"
"button,select,input{background:#1e293b;color:#f8fafc;border:1px solid #334155;border-radius:6px;padding:6px 10px;font-size:12px;cursor:pointer}"
"button:hover{border-color:#00f5d4}button.pri{background:#0f766e;border-color:#14b8a6}button.red{background:#7f1d1d;border-color:#ef4444}"
"textarea{width:100%;min-height:280px;flex:1;background:#090d1a;color:#a5f3fc;border:1px solid #24304f;border-radius:8px;padding:10px;font-family:monospace;font-size:13px;resize:vertical}"
"pre{margin:0;height:130px;overflow:auto;background:#050811;color:#86efac;border:1px solid #1e293b;border-radius:8px;padding:8px;font-size:12px;white-space:pre-wrap}"
"</style></head><body>"
"<header><h1>MaixOS P4-EYE (MaixPy v4 IDE)</h1><div class='hud' id='hud'>Loading...</div></header>"
"<div class='grid'>"
"<div class='card'>"
"<img id='stream' class='vid' alt='Live Camera Stream'>"
"<div class='row'>"
"<button onclick=\"setApp('camera')\">Camera</button>"
"<button onclick=\"setApp('filters')\">Filters</button>"
"<button onclick=\"setApp('face')\">Face AI</button>"
"<button onclick=\"setApp('person')\">Person AI</button>"
"<button onclick=\"setApp('tinyml')\">TinyML</button>"
"<button onclick=\"setApp('blobs')\">Blobs</button>"
"<button onclick=\"setApp('qr')\">QR</button>"
"<button onclick=\"setApp('line')\">Line/Edge</button>"
"<button onclick=\"setApp('vec3d')\">3D Vec</button>"
"<button onclick=\"setApp('audio')\">Mic</button>"
"<button onclick=\"setApp('sonic')\">SonicCrypt</button>"
"<button onclick=\"setApp('ble')\">BLE</button>"
"<button onclick=\"setApp('network')\">Network</button>"
"<button onclick=\"setApp('launcher')\">Launcher</button>"
"<a href='/3d' target='_blank' style='color:#38bdf8;font-size:12px;margin-left:4px'>Open 3D</a>"
"<a href='/sonic' target='_blank' style='color:#00f5d4;font-size:12px;margin-left:6px'>Sonic WAV</a>"
"</div>"
"<div class='row'>"
"<button class='pri' onclick='snap()'>Snapshot</button>"
"<button onclick='recToggle()'>Rec Toggle</button>"
"<button onclick='ledToggle()'>Fill LED</button>"
"<select id='isoSel' onchange='setIso(this.value)'>"
"<option value='auto'>ISO Auto-Opt</option><option value='100'>ISO 100</option>"
"<option value='200'>ISO 200</option><option value='400'>ISO 400</option>"
"<option value='800'>ISO 800</option><option value='1600'>ISO 1600</option>"
"<option value='3200'>ISO 3200</option></select>"
"<select id='fltSel' onchange='setFilter(this.value)'>"
"<option value='none'>Filter: OFF</option>"
"<option value='xor'>XOR Contrast</option>"
"<option value='gaussian'>Gaussian Blur</option>"
"<option value='mean'>Mean / Box</option>"
"<option value='median'>Median</option>"
"<option value='mode'>Mode</option>"
"<option value='midpoint'>Midpoint</option>"
"<option value='bilateral'>Bilateral</option>"
"<option value='laplacian'>Laplacian</option>"
"<option value='sharpen'>Sharpen</option>"
"<option value='erode'>Erode</option>"
"<option value='dilate'>Dilate</option>"
"<option value='open'>Morph Open</option>"
"<option value='close'>Morph Close</option>"
"<option value='histeq'>HistEq</option>"
"<option value='clahe'>CLAHE</option>"
"<option value='gamma'>Gamma Corr</option>"
"<option value='negate'>Negate/Invert</option>"
"<option value='binary'>Binary (Otsu)</option>"
"<option value='cartoon'>Cartoon</option>"
"<option value='canny'>Canny Edge</option>"
"<option value='grayscale'>Grayscale</option>"
"<option value='rainbow'>Rainbow</option>"
"<option value='chrominvar'>ChromInvar</option>"
"<option value='illuminvar'>IllumInvar</option>"
"<option value='lens_corr'>Lens Corr</option>"
"<option value='linpolar'>LinPolar</option>"
"<option value='logpolar'>LogPolar</option></select>"
"<a id='dl' href='/snapshot.jpg' target='_blank' style='color:#38bdf8;font-size:12px'>Open JPG</a>"
"</div>"
"<div class='row'>"
"<input id='ssid' placeholder='Wi-Fi SSID' style='flex:1'>"
"<input id='pass' type='password' placeholder='Password' style='flex:1'>"
"<button onclick='wifiConnect()'>Connect Wi-Fi</button>"
"</div>"
"<div class='row' style='border-top:1px solid #24304f;padding-top:8px'>"
"<b style='font-size:12px;color:#00f5d4'>Network / USB</b>"
"<span id='usbSt' style='font-size:11px;color:#94a3b8;flex:1'>192.168.7.1</span>"
"<button id='bAp' onclick='toggleNet(\"ap\")'>AP</button>"
"<button id='bUsbLan' onclick='toggleNet(\"usb_lan\")'>USB LAN</button>"
"<button id='bUsbDrv' onclick='toggleNet(\"usb_drive\")'>USB Drive</button>"
"</div>"
"<div class='row' style='border-top:1px solid #24304f;padding-top:8px'>"
"<b style='font-size:12px;color:#38bdf8'>BLE (C6)</b>"
"<span id='bleSt' style='font-size:11px;color:#94a3b8;flex:1'>Loading...</span>"
"<button class='pri' onclick='bleScan()'>Scan</button>"
"<button class='red' onclick='bleDisc()'>Disc</button>"
"</div>"
"<div class='row'>"
"<select id='bleDevs' style='flex:1'></select>"
"<button onclick='bleConn()'>Pair/Conn</button>"
"<button onclick=\"bleVol('down')\">V-</button>"
"<button onclick=\"bleVol('mute')\">Mute</button>"
"<button onclick=\"bleVol('up')\">V+</button>"
"</div>"
"<div class='row' style='border-top:1px solid #24304f;padding-top:8px'>"
"<b style='font-size:12px;color:#00f5d4'>TinyML</b>"
"<span id='mlSt' style='font-size:11px;color:#94a3b8;flex:1'>Ready</span>"
"<button onclick='refreshMl()'>Refresh</button>"
"<button class='red' onclick='mlUnload()'>Unload</button>"
"</div>"
"<div class='row'>"
"<select id='mlSel' style='flex:1'></select>"
"<button class='pri' onclick='mlLoad()'>Run</button>"
"<input id='mlFile' type='file' accept='.espdl,.tflite,.mud,.txt' style='display:none' onchange='mlUpload(this)'>"
"<button onclick=\"$('mlFile').click()\">Upload</button>"
"</div>"
"</div>"
"<div class='card'>"
"<div class='row'>"
"<select id='files' onchange='loadFile()' style='flex:1'></select>"
"<input id='fname' value='/spiffs/custom.py' style='width:160px'>"
"<button onclick='saveFile()'>Save</button>"
"<button class='pri' onclick='runCode()'>Run (Ctrl+Enter)</button>"
"<button class='red' onclick='stopCode()'>Stop</button>"
"</div>"
"<textarea id='code' spellcheck='false'>from maix import camera, display, image, nn, app, time\n\n"
"cam = camera.Camera(320, 240)\ndisp = display.Display()\ndet = nn.Retinaface(model='face')\n"
"while not app.need_exit():\n    img = cam.read()\n    objs = det.detect(img, conf_th=0.5)\n"
"    for o in objs:\n        img.draw_rect(o.x, o.y, o.w, o.h, image.COLOR_GREEN, 2)\n"
"        if o.points:\n            img.draw_keypoints(o.points, image.COLOR_YELLOW, 2)\n"
"    img.draw_string(6, 6, f'Faces:{len(objs)} {time.fps():.1f}fps', image.COLOR_WHITE)\n"
"    disp.show(img)\n</textarea>"
"<pre id='con'>Ready. Connect to TCP port 5555 for MaixCAM2 CommProtocol frames.</pre>"
"</div></div>"
"<script>"
"const $=id=>document.getElementById(id);"
"$('stream').src='http://'+location.hostname+':81/stream';"
"async function api(u,m='GET',b=null){const r=await fetch(u,{method:m,body:b});return r.text();}"
"async function refresh(){try{"
"const s=JSON.parse(await api('/api/status'));"
"window._st=s;"
"$('hud').textContent=`App:${s.app} | ${s.fps.toFixed(1)}fps | Flt:${s.filter_name} | ISO:${s.iso_manual?s.iso:'AUTO('+s.iso+')'} | Bat:${s.bat_mv}mV | PSRAM:${Math.round(s.psram/1024)}KB | IP:${s.ip} | USB:${s.usb_lan_up?'LAN':(s.usb_drive_exposed?'DRV':'--')} | LED:${s.led?'ON':'OFF'}`;"
"if($('usbSt')){$('usbSt').textContent=`${s.usb_lan_ip} | ${s.usb_drive_exposed?'Ext Drive (P4+SD)':'P4 Local'}`;"
"$('bAp').className=s.ap_enabled?'pri':'';$('bAp').textContent='AP:'+(s.ap_enabled?'ON':'OFF');"
"$('bUsbLan').className=s.usb_lan_enabled?'pri':'';$('bUsbLan').textContent='USB LAN:'+(s.usb_lan_enabled?'ON':'OFF');"
"$('bUsbDrv').className=s.usb_drive_exposed?'red':'';$('bUsbDrv').textContent='Drive:'+(s.usb_drive_exposed?'USB':'P4');}"
"const isel=$('isoSel');if(isel&&document.activeElement!==isel)isel.value=s.iso_manual?String(s.iso):'auto';"
"const fsel=$('fltSel');if(fsel&&document.activeElement!==fsel&&s.filter)fsel.value=s.filter;"
"const c=await api('/api/console');if(c&&c!==$('con').textContent){$('con').textContent=c;$('con').scrollTop=$('con').scrollHeight;}"
"}catch(e){}}"
"async function refreshFiles(){try{"
"const list=JSON.parse(await api('/api/files'));"
"$('files').innerHTML=list.map(f=>`<option value='${f}'>${f}</option>`).join('');"
"}catch(e){}}"
"async function loadFile(){const p=$('files').value;if(!p)return;$('fname').value=p;$('code').value=await api('/api/file?path='+encodeURIComponent(p));}"
"async function saveFile(){const p=$('fname').value;await api('/api/file?path='+encodeURIComponent(p),'POST',$('code').value);refreshFiles();}"
"async function runCode(){await api('/api/run','POST',$('code').value);}"
"async function stopCode(){await api('/api/stop','POST','');}"
"async function setApp(a){await api('/api/app','POST',a);}"
"async function snap(){alert(await api('/api/photo','POST',''));}"
"async function recToggle(){alert(await api('/api/record','POST',''));}"
"async function ledToggle(){await api('/api/led','POST','toggle');}"
"async function setIso(v){await api('/api/iso','POST',v);refresh();}"
"async function setFilter(v){await api('/api/filter','POST',v);refresh();}"
"async function wifiConnect(){const j=JSON.stringify({ssid:$('ssid').value,pass:$('pass').value});alert(await api('/api/wifi/connect','POST',j));}"
"async function toggleNet(k){const s=window._st||{};const cur=k==='ap'?s.ap_enabled:(k==='usb_lan'?s.usb_lan_enabled:s.usb_drive_exposed);const o={};o[k]=!cur;await api('/api/network','POST',JSON.stringify(o));refresh();}"
"async function refreshBle(){try{const b=JSON.parse(await api('/api/ble/status'));"
"let tags=[];if(b.has_pacs||b.has_ascs)tags.push('LEA');if(b.has_vcs)tags.push('VCS');if(b.battery_pct>=0)tags.push('Bat:'+b.battery_pct+'%');if(b.vcs_volume>=0)tags.push('Vol:'+Math.round(b.vcs_volume*100/255)+'%');"
"$('bleSt').textContent=b.status+(tags.length?' ['+tags.join(' ')+']':'');"
"const sel=$('bleDevs'),prev=sel.value;"
"sel.innerHTML=(b.devices||[]).map(d=>`<option value='${d.addr}|${d.addr_type}'>${d.le_audio?'[LEA] ':''}${d.name} (${d.rssi}dB)</option>`).join('');"
"if(prev)sel.value=prev;}catch(e){}}"
"async function bleScan(){await api('/api/ble/scan','POST','start');refreshBle();}"
"async function bleDisc(){await api('/api/ble/disconnect','POST','');refreshBle();}"
"async function bleConn(){const v=$('bleDevs').value;if(!v)return;const [addr,t]=v.split('|');await api('/api/ble/connect','POST',JSON.stringify({addr,addr_type:parseInt(t)||0}));refreshBle();}"
"async function bleVol(op){await api('/api/ble/volume','POST',JSON.stringify({op}));refreshBle();}"
"async function refreshMl(){try{const m=JSON.parse(await api('/api/tinyml/models'));"
"const st=m.status||{};"
"$('mlSt').textContent=st.loaded?`${st.name} [${st.backend}/${st.task}] ${st.last_ms.toFixed(0)}ms`:(st.error||'No model active');"
"const sel=$('mlSel'),prev=sel.value;"
"sel.innerHTML=(m.models||[]).map(x=>`<option value='${x.path}'>[${x.backend}] ${x.name}${x.size_kb?' ('+x.size_kb+'KB)':''}</option>`).join('');"
"if(prev)sel.value=prev;}catch(e){}}"
"async function mlLoad(){const p=$('mlSel').value;if(!p)return;await api('/api/tinyml/load','POST',JSON.stringify({path:p}));setTimeout(refreshMl,500);}"
"async function mlUnload(){await api('/api/tinyml/unload','POST','');refreshMl();}"
"async function mlUpload(inp){const f=inp.files&&inp.files[0];if(!f)return;$('mlSt').textContent='Uploading '+f.name+'...';"
"const r=await fetch('/api/tinyml/upload?name='+encodeURIComponent(f.name),{method:'POST',body:f});"
"alert(await r.text());inp.value='';refreshMl();}"
"$('code').addEventListener('keydown',e=>{if((e.ctrlKey||e.metaKey)&&e.key==='Enter'){e.preventDefault();runCode();}});"
"refreshFiles();refresh();refreshBle();refreshMl();setInterval(()=>{refresh();refreshBle();refreshMl();},2000);"
"</script></body></html>";

static char *read_req_body(httpd_req_t *req, size_t max_len)
{
    if (req->content_len == 0 || req->content_len > max_len) return NULL;
    char *buf = (char *)heap_caps_malloc(req->content_len + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) return NULL;
    size_t got = 0;
    while (got < req->content_len) {
        int r = httpd_req_recv(req, buf + got, req->content_len - got);
        if (r <= 0) {
            free(buf);
            return NULL;
        }
        got += (size_t)r;
    }
    buf[got] = '\0';
    return buf;
}

static esp_err_t h_index(httpd_req_t *req)
{
    /* On WLAN Hotspot (192.168.4.1) when SoftAP is active, transmit full-screen live image;
     * keep the full Web IDE untouched at /ide (and at / over STA Wi-Fi). */
    char host[64] = {0};
    bool is_hotspot = false;
    if (maix_wifi_is_ap_enabled() && httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host)) == ESP_OK) {
        if (strncmp(host, "192.168.4.1", 11) == 0) {
            is_hotspot = true;
        }
    }
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, is_hotspot ? k_fullscreen_html : k_index_html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t h_ide(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, k_index_html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t h_live_full(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, k_fullscreen_html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t h_status(httpd_req_t *req)
{
    maix_wifi_status_t wst;
    maix_wifi_get_status(&wst);
    maix_cam_status_t cst;
    maix_cam_get_status(&cst);
    maix_usb_status_t ust;
    maix_usb_get_status(&ust);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "app", maix_ui_app_name(maix_ui_get_app()));
    cJSON_AddBoolToObject(root, "py_running", maix_py_is_running());
    cJSON_AddNumberToObject(root, "fps", cst.fps);
    cJSON_AddNumberToObject(root, "zoom", cst.zoom);
    cJSON_AddNumberToObject(root, "exposure_us", cst.exposure_us);
    char exp_str[16];
    maix_cam_format_exposure(cst.exposure_us, exp_str, sizeof(exp_str));
    cJSON_AddStringToObject(root, "exposure", exp_str);
    cJSON_AddNumberToObject(root, "iso", cst.iso ? cst.iso : 100);
    cJSON_AddBoolToObject(root, "iso_manual", cst.iso_manual);
    cJSON_AddStringToObject(root, "sr_mode", maix_cam_sr_mode_name(cst.sr_mode));
    cJSON_AddBoolToObject(root, "xor_contrast", cst.xor_contrast);
    int flt_cnt = maix_filter_active_count();
    char flt_desc[36];
    if (flt_cnt > 1) {
        snprintf(flt_desc, sizeof(flt_desc), "Pipeline (%d ON)", flt_cnt);
    } else {
        snprintf(flt_desc, sizeof(flt_desc), "%s", maix_filter_name(cst.filter));
    }
    cJSON_AddStringToObject(root, "filter", maix_filter_key(cst.filter));
    cJSON_AddStringToObject(root, "filter_name", flt_desc);
    cJSON_AddNumberToObject(root, "filter_id", (int)cst.filter);
    cJSON_AddNumberToObject(root, "filter_count", flt_cnt);
    cJSON_AddBoolToObject(root, "recording", cst.recording);
    cJSON_AddNumberToObject(root, "bat_mv", maix_hw_battery_mv());
    cJSON_AddNumberToObject(root, "psram", (double)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    cJSON_AddNumberToObject(root, "heap", (double)esp_get_free_heap_size());
    cJSON_AddStringToObject(root, "ip", maix_wifi_best_ip());
    cJSON_AddStringToObject(root, "ap_ssid", wst.ap_ssid);
    cJSON_AddBoolToObject(root, "ap_enabled", wst.ap_enabled);
    cJSON_AddBoolToObject(root, "ap_active", wst.ap_active);
    cJSON_AddBoolToObject(root, "usb_attached", ust.usb_attached);
    cJSON_AddBoolToObject(root, "usb_lan_enabled", ust.lan_enabled);
    cJSON_AddBoolToObject(root, "usb_lan_up", ust.lan_up);
    cJSON_AddStringToObject(root, "usb_lan_ip", ust.lan_ip);
    cJSON_AddBoolToObject(root, "usb_drive_exposed", ust.drive_exposed);
    cJSON_AddBoolToObject(root, "p4_drive_ready", ust.p4_drive_ready);
    cJSON_AddBoolToObject(root, "sd_drive_ready", ust.sd_drive_ready);
    cJSON_AddBoolToObject(root, "sd", maix_hw_sd_mounted());
    cJSON_AddBoolToObject(root, "led", maix_hw_get_led());
    cJSON_AddNumberToObject(root, "led_pct", maix_hw_get_led_pct());
    cJSON_AddNumberToObject(root, "comm_clients", maix_comm_client_count());

    char *txt = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_sendstr(req, txt ? txt : "{}");
    free(txt);
    return err;
}

static esp_err_t h_console(httpd_req_t *req)
{
    char *buf = (char *)heap_caps_malloc(8192, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) return httpd_resp_send_500(req);
    size_t n = maix_py_console_read(buf, 8192);
    httpd_resp_set_type(req, "text/plain");
    esp_err_t err = httpd_resp_send(req, buf, (ssize_t)n);
    free(buf);
    return err;
}

static esp_err_t h_run(httpd_req_t *req)
{
    char *code = read_req_body(req, 64 * 1024);
    if (!code) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty code");
    maix_py_console_clear();
    maix_ui_enter_py_live();
    esp_err_t err = maix_py_run_code(code, "web_ide.py");
    free(code);
    return httpd_resp_sendstr(req, err == ESP_OK ? "OK" : "ERR");
}

static esp_err_t h_stop(httpd_req_t *req)
{
    maix_py_stop();
    maix_ui_set_app(MAIX_APP_LAUNCHER);
    return httpd_resp_sendstr(req, "STOPPED");
}

static esp_err_t h_app(httpd_req_t *req)
{
    char *b = read_req_body(req, 64);
    if (!b) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad app");
    if (strcmp(b, "camera") == 0) maix_ui_set_app(MAIX_APP_CAMERA);
    else if (strcmp(b, "filters") == 0) maix_ui_set_app(MAIX_APP_FILTERS);
    else if (strcmp(b, "face") == 0) maix_ui_set_app(MAIX_APP_FACE_AI);
    else if (strcmp(b, "person") == 0) maix_ui_set_app(MAIX_APP_PERSON_AI);
    else if (strcmp(b, "tinyml") == 0) maix_ui_set_app(MAIX_APP_TINYML_LIST);
    else if (strcmp(b, "blobs") == 0) maix_ui_set_app(MAIX_APP_BLOBS);
    else if (strcmp(b, "qr") == 0) maix_ui_set_app(MAIX_APP_QR);
    else if (strcmp(b, "line") == 0) maix_ui_set_app(MAIX_APP_LINE_EDGE);
    else if (strcmp(b, "vec3d") == 0) maix_ui_set_app(MAIX_APP_VEC3D);
    else if (strcmp(b, "radar") == 0) maix_ui_set_app(MAIX_APP_RADAR);
    else if (strcmp(b, "audio") == 0) maix_ui_set_app(MAIX_APP_AUDIO);
    else if (strcmp(b, "sonic") == 0) maix_ui_set_app(MAIX_APP_SONIC);
    else if (strcmp(b, "ble") == 0) maix_ui_set_app(MAIX_APP_BLE);
    else if (strcmp(b, "network") == 0) maix_ui_set_app(MAIX_APP_NETWORK);
    else maix_ui_set_app(MAIX_APP_LAUNCHER);
    free(b);
    return httpd_resp_sendstr(req, "OK");
}

static esp_err_t h_led(httpd_req_t *req)
{
    char *b = read_req_body(req, 32);
    int pct = -1;
    if (b) {
        if (strcmp(b, "on") == 0) pct = 100;
        else if (strcmp(b, "off") == 0) pct = 0;
        else if (strcmp(b, "toggle") == 0 || strcmp(b, "cycle") == 0) pct = maix_hw_cycle_led_pct();
        else pct = atoi(b);
        free(b);
    } else {
        pct = maix_hw_cycle_led_pct();
    }
    if (pct >= 0) maix_hw_set_led_pct(pct);
    char resp[16];
    snprintf(resp, sizeof(resp), "%d%%", maix_hw_get_led_pct());
    return httpd_resp_sendstr(req, resp);
}

static esp_err_t h_iso(httpd_req_t *req)
{
    char *b = read_req_body(req, 32);
    if (!b) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad iso");
    if (strcmp(b, "auto") == 0 || strcmp(b, "auto_eval") == 0 || strcmp(b, "0") == 0) {
        maix_cam_iso_auto_eval();
    } else if (strcmp(b, "up") == 0) {
        maix_cam_iso_step(+1);
    } else if (strcmp(b, "down") == 0) {
        maix_cam_iso_step(-1);
    } else {
        int v = atoi(b);
        if (v >= 100) maix_cam_set_iso((uint16_t)v);
    }
    free(b);
    char resp[24];
    if (maix_cam_is_iso_evaluating()) {
        snprintf(resp, sizeof(resp), "EVAL");
    } else {
        maix_cam_format_iso(maix_cam_get_iso(), maix_cam_is_iso_manual(), resp, sizeof(resp));
    }
    return httpd_resp_sendstr(req, resp);
}

static esp_err_t h_filter(httpd_req_t *req)
{
    char *b = read_req_body(req, 48);
    if (!b) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad filter");
    if (strcmp(b, "next") == 0 || strcmp(b, "+1") == 0) {
        maix_cam_filter_step(+1);
    } else if (strcmp(b, "prev") == 0 || strcmp(b, "-1") == 0) {
        maix_cam_filter_step(-1);
    } else if (strcmp(b, "reset") == 0) {
        maix_filter_reset_all(true);
    } else {
        maix_cam_set_filter(maix_filter_from_key(b));
    }
    free(b);
    return httpd_resp_sendstr(req, maix_filter_name(maix_cam_get_filter()));
}

static esp_err_t h_photo(httpd_req_t *req)
{
    char path[96] = {0};
    if (maix_cam_capture_photo(path, sizeof(path)) == ESP_OK) {
        return httpd_resp_sendstr(req, path);
    }
    return httpd_resp_sendstr(req, "Capture failed");
}

static esp_err_t h_record(httpd_req_t *req)
{
    char path[96] = {0};
    if (maix_cam_record_toggle(path, sizeof(path)) == ESP_OK) {
        return httpd_resp_sendstr(req, maix_cam_is_recording() ? path : "Stopped recording");
    }
    return httpd_resp_sendstr(req, "Record failed");
}

static esp_err_t h_snapshot(httpd_req_t *req)
{
    uint8_t *buf = (uint8_t *)heap_caps_malloc(192 * 1024, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) return httpd_resp_send_500(req);
    size_t len = 0;
    if (!maix_cam_get_latest_jpeg(buf, 192 * 1024, &len)) {
        free(buf);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no frame");
    }
    httpd_resp_set_type(req, "image/jpeg");
    esp_err_t err = httpd_resp_send(req, (const char *)buf, (ssize_t)len);
    free(buf);
    return err;
}

static esp_err_t h_files(httpd_req_t *req)
{
    cJSON *arr = cJSON_CreateArray();
    const char *dirs[3] = {MAIX_SD_ROOT "/scripts", MAIX_P4_DISK_ROOT "/scripts", MAIX_SPIFFS_ROOT};
    for (int i = 0; i < 3; i++) {
        DIR *d = opendir(dirs[i]);
        if (!d) continue;
        struct dirent *e;
        while ((e = readdir(d)) != NULL) {
            if (e->d_name[0] == '.') continue;
            char full[160];
            snprintf(full, sizeof(full), "%s/%s", dirs[i], e->d_name);
            cJSON_AddItemToArray(arr, cJSON_CreateString(full));
        }
        closedir(d);
    }
    char *txt = cJSON_PrintUnformatted(arr);
    cJSON_Delete(arr);
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_sendstr(req, txt ? txt : "[]");
    free(txt);
    return err;
}

static void url_decode(const char *src, char *dst, size_t dst_cap)
{
    size_t di = 0;
    for (size_t i = 0; src[i] && di + 1 < dst_cap; i++) {
        if (src[i] == '%' && src[i + 1] && src[i + 2]) {
            char hex[3] = {src[i + 1], src[i + 2], 0};
            dst[di++] = (char)strtol(hex, NULL, 16);
            i += 2;
        } else if (src[i] == '+') {
            dst[di++] = ' ';
        } else {
            dst[di++] = src[i];
        }
    }
    dst[di] = '\0';
}

static bool extract_path_query(httpd_req_t *req, char *out, size_t cap)
{
    char q[256] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) return false;
    char raw[192] = {0};
    if (httpd_query_key_value(q, "path", raw, sizeof(raw)) != ESP_OK) return false;
    url_decode(raw, out, cap);
    if (strncmp(out, "/spiffs/", 8) != 0 && strncmp(out, "/sdcard/", 8) != 0 && strncmp(out, "/p4disk/", 8) != 0) return false;
    if (strstr(out, "..")) return false;
    return true;
}

static esp_err_t h_file_get(httpd_req_t *req)
{
    char path[160];
    if (!extract_path_query(req, path, sizeof(path))) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid path");
    }
    FILE *f = fopen(path, "rb");
    if (!f) return httpd_resp_send_404(req);
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz < 0 || sz > 64 * 1024) { fclose(f); return httpd_resp_send_500(req); }
    char *buf = (char *)heap_caps_malloc((size_t)sz + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) { fclose(f); return httpd_resp_send_500(req); }
    size_t rd = fread(buf, 1, (size_t)sz, f);
    fclose(f);
    buf[rd] = '\0';
    httpd_resp_set_type(req, "text/plain");
    esp_err_t err = httpd_resp_send(req, buf, (ssize_t)rd);
    free(buf);
    return err;
}

static esp_err_t h_file_post(httpd_req_t *req)
{
    char path[160];
    if (!extract_path_query(req, path, sizeof(path))) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid path");
    }
    char *body = read_req_body(req, 64 * 1024);
    if (!body) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty body");
    FILE *f = fopen(path, "wb");
    if (!f) { free(body); return httpd_resp_send_500(req); }
    fwrite(body, 1, strlen(body), f);
    fclose(f);
    free(body);
    return httpd_resp_sendstr(req, "SAVED");
}

static esp_err_t h_wifi_connect(httpd_req_t *req)
{
    char *body = read_req_body(req, 512);
    if (!body) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty");
    cJSON *j = cJSON_Parse(body);
    free(body);
    if (!j) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad json");
    cJSON *ssid = cJSON_GetObjectItem(j, "ssid");
    cJSON *pass = cJSON_GetObjectItem(j, "pass");
    esp_err_t err = ESP_ERR_INVALID_ARG;
    if (cJSON_IsString(ssid)) {
        err = maix_wifi_connect(ssid->valuestring, cJSON_IsString(pass) ? pass->valuestring : "", true);
    }
    cJSON_Delete(j);
    return httpd_resp_sendstr(req, err == ESP_OK ? "Connecting..." : "Wi-Fi connect error");
}

static esp_err_t h_ble_status(httpd_req_t *req)
{
    maix_ble_status_t bst;
    maix_ble_get_status(&bst);
    maix_ble_dev_t devs[MAIX_BLE_MAX_DEVS];
    int nd = maix_ble_get_devices(devs, MAIX_BLE_MAX_DEVS);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "initialized", bst.initialized);
    cJSON_AddBoolToObject(root, "synced", bst.synced);
    cJSON_AddBoolToObject(root, "scanning", bst.scanning);
    cJSON_AddBoolToObject(root, "connecting", bst.connecting);
    cJSON_AddBoolToObject(root, "connected", bst.connected);
    cJSON_AddBoolToObject(root, "encrypted", bst.encrypted);
    cJSON_AddBoolToObject(root, "bonded", bst.bonded);
    cJSON_AddStringToObject(root, "own_addr", bst.own_addr);
    cJSON_AddStringToObject(root, "status", bst.status);
    cJSON_AddStringToObject(root, "peer_name", bst.peer_name);
    cJSON_AddStringToObject(root, "peer_addr", bst.peer_addr);
    cJSON_AddNumberToObject(root, "peer_rssi", bst.peer_rssi);
    cJSON_AddNumberToObject(root, "battery_pct", bst.battery_pct);
    cJSON_AddBoolToObject(root, "has_pacs", bst.has_pacs);
    cJSON_AddBoolToObject(root, "has_ascs", bst.has_ascs);
    cJSON_AddBoolToObject(root, "has_vcs", bst.has_vcs);
    cJSON_AddBoolToObject(root, "has_mcs", bst.has_mcs);
    cJSON_AddBoolToObject(root, "has_hid", bst.has_hid);
    cJSON_AddNumberToObject(root, "vcs_volume", bst.vcs_volume);
    cJSON_AddBoolToObject(root, "vcs_mute", bst.vcs_mute);

    cJSON *svcs = cJSON_CreateArray();
    for (int i = 0; i < bst.service_count; i++) {
        cJSON_AddItemToArray(svcs, cJSON_CreateString(bst.services[i]));
    }
    cJSON_AddItemToObject(root, "services", svcs);

    cJSON *arr = cJSON_CreateArray();
    for (int i = 0; i < nd; i++) {
        cJSON *d = cJSON_CreateObject();
        cJSON_AddStringToObject(d, "name", devs[i].name);
        cJSON_AddStringToObject(d, "addr", devs[i].addr_str);
        cJSON_AddNumberToObject(d, "addr_type", devs[i].addr_type);
        cJSON_AddNumberToObject(d, "rssi", devs[i].rssi);
        cJSON_AddBoolToObject(d, "le_audio", devs[i].is_le_audio);
        cJSON_AddBoolToObject(d, "hid", devs[i].is_hid);
        cJSON_AddBoolToObject(d, "connectable", devs[i].connectable);
        cJSON_AddItemToArray(arr, d);
    }
    cJSON_AddItemToObject(root, "devices", arr);

    char *txt = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_sendstr(req, txt ? txt : "{}");
    free(txt);
    return err;
}

static esp_err_t h_ble_scan(httpd_req_t *req)
{
    char *b = read_req_body(req, 64);
    esp_err_t err;
    if (b && strcmp(b, "stop") == 0) {
        err = maix_ble_scan_stop();
    } else {
        err = maix_ble_scan_start(8000);
    }
    free(b);
    return httpd_resp_sendstr(req, err == ESP_OK ? "OK" : "BLE scan err");
}

static esp_err_t h_ble_connect(httpd_req_t *req)
{
    char *body = read_req_body(req, 256);
    if (!body) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty");
    cJSON *j = cJSON_Parse(body);
    free(body);
    if (!j) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad json");
    cJSON *addr = cJSON_GetObjectItem(j, "addr");
    cJSON *atype = cJSON_GetObjectItem(j, "addr_type");
    esp_err_t err = ESP_ERR_INVALID_ARG;
    if (cJSON_IsString(addr)) {
        err = maix_ble_connect(addr->valuestring, cJSON_IsNumber(atype) ? (uint8_t)atype->valueint : 0);
    }
    cJSON_Delete(j);
    return httpd_resp_sendstr(req, err == ESP_OK ? "Connecting..." : "BLE connect err");
}

static esp_err_t h_ble_disconnect(httpd_req_t *req)
{
    esp_err_t err = maix_ble_disconnect();
    return httpd_resp_sendstr(req, err == ESP_OK ? "Disconnected" : "BLE disconnect err");
}

static esp_err_t h_ble_volume(httpd_req_t *req)
{
    char *body = read_req_body(req, 128);
    if (!body) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty");
    cJSON *j = cJSON_Parse(body);
    free(body);
    if (!j) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad json");
    esp_err_t err = ESP_ERR_INVALID_ARG;
    cJSON *vol = cJSON_GetObjectItem(j, "vol");
    cJSON *op = cJSON_GetObjectItem(j, "op");
    if (cJSON_IsNumber(vol)) {
        int v = vol->valueint;
        if (v < 0) v = 0;
        if (v > 255) v = 255;
        err = maix_ble_set_volume((uint8_t)v);
    } else if (cJSON_IsString(op)) {
        if (strcmp(op->valuestring, "up") == 0) err = maix_ble_volume_step(+1);
        else if (strcmp(op->valuestring, "down") == 0) err = maix_ble_volume_step(-1);
        else if (strcmp(op->valuestring, "mute") == 0) err = maix_ble_toggle_mute();
    }
    cJSON_Delete(j);
    return httpd_resp_sendstr(req, err == ESP_OK ? "OK" : "VCS unsupported");
}

static esp_err_t h_vec3d_page(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, k_vec3d_html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t h_vec3d_model(httpd_req_t *req)
{
    char *txt = maix_vec3d_export_threejs_json();
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t err = httpd_resp_sendstr(req, txt ? txt : "{}");
    free(txt);
    return err;
}

static esp_err_t h_vec3d_gltf(httpd_req_t *req)
{
    char *txt = maix_vec3d_export_gltf_json();
    httpd_resp_set_type(req, "model/gltf+json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t err = httpd_resp_sendstr(req, txt ? txt : "{}");
    free(txt);
    return err;
}

static esp_err_t h_vec3d_save(httpd_req_t *req)
{
    char path[96] = {0};
    if (maix_vec3d_save_files(path, sizeof(path)) == ESP_OK) {
        return httpd_resp_sendstr(req, path);
    }
    return httpd_resp_sendstr(req, "Save failed");
}

static esp_err_t h_vec3d_reset(httpd_req_t *req)
{
    maix_vec3d_reset();
    return httpd_resp_sendstr(req, "RESET");
}

static esp_err_t h_vec3d_tex(httpd_req_t *req)
{
    const size_t cap = 320 * 1024;
    uint8_t *buf = (uint8_t *)heap_caps_malloc(cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) return httpd_resp_send_500(req);
    size_t len = 0;
    if (!maix_vec3d_export_texture_png(buf, cap, &len) || len == 0) {
        free(buf);
        return httpd_resp_send_404(req);
    }
    httpd_resp_set_type(req, "image/png");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t err = httpd_resp_send(req, (const char *)buf, (ssize_t)len);
    free(buf);
    return err;
}

static esp_err_t h_tinyml_models(httpd_req_t *req)
{
    maix_tinyml_entry_t entries[24];
    int n = maix_tinyml_list_models(entries, 24);
    maix_tinyml_status_t st;
    maix_tinyml_get_status(&st);

    cJSON *root = cJSON_CreateObject();
    cJSON *arr = cJSON_CreateArray();
    for (int i = 0; i < n; i++) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddStringToObject(o, "name", entries[i].name);
        cJSON_AddStringToObject(o, "path", entries[i].path);
        cJSON_AddStringToObject(o, "backend", maix_tinyml_backend_name(entries[i].backend));
        cJSON_AddStringToObject(o, "task", maix_tinyml_task_name(entries[i].task));
        cJSON_AddNumberToObject(o, "size_kb", (double)entries[i].size_kb);
        cJSON_AddItemToArray(arr, o);
    }
    cJSON_AddItemToObject(root, "models", arr);

    cJSON *so = cJSON_CreateObject();
    cJSON_AddBoolToObject(so, "loaded", st.loaded);
    cJSON_AddStringToObject(so, "name", st.name);
    cJSON_AddStringToObject(so, "path", st.path);
    cJSON_AddStringToObject(so, "backend", maix_tinyml_backend_name(st.backend));
    cJSON_AddStringToObject(so, "task", maix_tinyml_task_name(st.task));
    cJSON_AddStringToObject(so, "in_dtype", maix_tensor_dtype_name(st.input.dtype));
    cJSON_AddStringToObject(so, "out_dtype", maix_tensor_dtype_name(st.output.dtype));
    cJSON_AddNumberToObject(so, "num_labels", st.num_labels);
    cJSON_AddNumberToObject(so, "last_ms", st.last_ms);
    cJSON_AddStringToObject(so, "error", st.error);
    cJSON_AddItemToObject(root, "status", so);

    char *txt = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_sendstr(req, txt ? txt : "{}");
    free(txt);
    return err;
}

static esp_err_t h_tinyml_load(httpd_req_t *req)
{
    char *body = read_req_body(req, 512);
    if (!body) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty");
    cJSON *j = cJSON_Parse(body);
    free(body);
    if (!j) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad json");
    cJSON *p = cJSON_GetObjectItem(j, "path");
    if (!cJSON_IsString(p) || !p->valuestring[0]) {
        cJSON_Delete(j);
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing path");
    }
    maix_ui_launch_tinyml(p->valuestring);
    cJSON_Delete(j);
    return httpd_resp_sendstr(req, "LOADING");
}

static esp_err_t h_tinyml_unload(httpd_req_t *req)
{
    maix_tinyml_unload();
    return httpd_resp_sendstr(req, "UNLOADED");
}

static esp_err_t h_tinyml_upload(httpd_req_t *req)
{
    char q[256] = {0};
    char raw_name[96] = {0};
    char name[96] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK ||
        httpd_query_key_value(q, "name", raw_name, sizeof(raw_name)) != ESP_OK) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing ?name=");
    }
    url_decode(raw_name, name, sizeof(name));
    if (!name[0] || strchr(name, '/') || strchr(name, '\\') || strstr(name, "..")) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid filename");
    }
    if (!strstr(name, ".espdl") && !strstr(name, ".tflite") && !strstr(name, ".mud") && !strstr(name, ".txt")) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "only .espdl/.tflite/.mud/.txt allowed");
    }
    if (req->content_len == 0 || req->content_len > 12 * 1024 * 1024) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid file size");
    }

    char dst[160];
    if (maix_hw_sd_mounted()) {
        snprintf(dst, sizeof(dst), "%s/models/%s", MAIX_SD_ROOT, name);
    } else if (maix_usb_is_p4_local()) {
        snprintf(dst, sizeof(dst), "%s/models/%s", MAIX_P4_DISK_ROOT, name);
    } else {
        snprintf(dst, sizeof(dst), "%s/%s", MAIX_SPIFFS_ROOT, name);
    }

    FILE *f = fopen(dst, "wb");
    if (!f) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "cannot open storage");
    }
    uint8_t *chunk = (uint8_t *)heap_caps_malloc(4096, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!chunk) {
        fclose(f);
        return httpd_resp_send_500(req);
    }
    size_t rem = req->content_len;
    bool ok = true;
    while (rem > 0) {
        int r = httpd_req_recv(req, (char *)chunk, rem < 4096 ? rem : 4096);
        if (r <= 0) {
            if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
            ok = false;
            break;
        }
        if (fwrite(chunk, 1, (size_t)r, f) != (size_t)r) {
            ok = false;
            break;
        }
        rem -= (size_t)r;
    }
    fclose(f);
    free(chunk);
    if (!ok) {
        remove(dst);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "upload write failed");
    }
    char resp[192];
    snprintf(resp, sizeof(resp), "Saved %s (%u KB)", dst, (unsigned)((req->content_len + 1023) / 1024));
    return httpd_resp_sendstr(req, resp);
}

static esp_err_t h_network_post(httpd_req_t *req)
{
    char *body = read_req_body(req, 256);
    if (!body) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty");
    cJSON *j = cJSON_Parse(body);
    free(body);
    if (!j) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad json");

    cJSON *ap = cJSON_GetObjectItem(j, "ap");
    cJSON *ulan = cJSON_GetObjectItem(j, "usb_lan");
    cJSON *udrv = cJSON_GetObjectItem(j, "usb_drive");
    cJSON *uhost = cJSON_GetObjectItem(j, "usb_host");
    if (cJSON_IsBool(ap)) maix_wifi_set_ap_enabled(cJSON_IsTrue(ap));
    if (cJSON_IsBool(ulan)) {
        if (cJSON_IsTrue(ulan)) maix_radar_set_usb_pinned(false);
        maix_usb_set_lan_enabled(cJSON_IsTrue(ulan));
    }
    if (cJSON_IsBool(udrv)) {
        if (cJSON_IsTrue(udrv)) maix_radar_set_usb_pinned(false);
        maix_usb_set_drive_mode(cJSON_IsTrue(udrv));
    }
    if (cJSON_IsBool(uhost)) maix_radar_set_usb_pinned(cJSON_IsTrue(uhost));
    cJSON_Delete(j);

    maix_usb_status_t ust;
    maix_usb_get_status(&ust);
    cJSON *resp = cJSON_CreateObject();
    cJSON_AddBoolToObject(resp, "ap_enabled", maix_wifi_is_ap_enabled());
    cJSON_AddBoolToObject(resp, "usb_lan_enabled", ust.lan_enabled);
    cJSON_AddBoolToObject(resp, "usb_lan_up", ust.lan_up);
    cJSON_AddStringToObject(resp, "usb_lan_ip", ust.lan_ip);
    cJSON_AddBoolToObject(resp, "usb_drive_exposed", ust.drive_exposed);
    cJSON_AddBoolToObject(resp, "usb_host_mode", ust.usb_host_mode || maix_radar_is_usb_pinned());
    char *txt = cJSON_PrintUnformatted(resp);
    cJSON_Delete(resp);
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_sendstr(req, txt ? txt : "{}");
    free(txt);
    return err;
}

static esp_err_t send_radar_json(httpd_req_t *req)
{
    maix_radar_state_t st;
    maix_radar_get_state(&st);
    static const char *const k_src_names[4] = { "none", "usb", "uart", "wifi" };
    cJSON *r = cJSON_CreateObject();
    cJSON_AddBoolToObject(r, "usb_host_enabled", st.usb_host_enabled);
    cJSON_AddBoolToObject(r, "usb_host_pinned", st.usb_host_pinned);
    cJSON_AddBoolToObject(r, "uart_enabled", st.uart_enabled);
    cJSON_AddBoolToObject(r, "wifi_enabled", st.wifi_enabled);
    cJSON_AddBoolToObject(r, "wifi_join_ap", st.wifi_join_ap);
    cJSON_AddStringToObject(r, "wifi_host", st.wifi_host);
    cJSON_AddNumberToObject(r, "wifi_port", st.wifi_port);
    cJSON_AddStringToObject(r, "source", k_src_names[st.source <= MAIX_RADAR_SRC_WIFI ? st.source : 0]);
    cJSON_AddStringToObject(r, "proto", mr60_proto_name(st.sample.proto));
    cJSON_AddBoolToObject(r, "connected", st.connected);
    cJSON_AddBoolToObject(r, "streaming", st.streaming);
    cJSON_AddStringToObject(r, "model", st.sample.model);
    cJSON_AddStringToObject(r, "fw_ver", st.sample.fw_ver);
    cJSON_AddStringToObject(r, "node_name", st.sample.node_name);
    cJSON_AddStringToObject(r, "node_ip", st.sample.node_ip);
    cJSON_AddStringToObject(r, "usb_serial", st.usb_serial);
    cJSON_AddStringToObject(r, "status", st.status);
    cJSON_AddBoolToObject(r, "presence", st.sample.presence);
    cJSON_AddBoolToObject(r, "fall", st.sample.fall);
    cJSON_AddBoolToObject(r, "fall_latched", st.fall_latched);
    cJSON_AddBoolToObject(r, "has_range_vel", st.sample.has_range_vel);
    cJSON_AddNumberToObject(r, "dist_cm", st.sample.dist_cm);
    cJSON_AddNumberToObject(r, "vel_cms", st.sample.vel_cms);
    cJSON_AddNumberToObject(r, "energy", st.sample.energy);
    cJSON_AddNumberToObject(r, "lux", st.sample.lux);
    cJSON_AddNumberToObject(r, "lux_f", st.sample.lux_f);
    cJSON_AddNumberToObject(r, "install_height_cm", st.sample.install_height_cm);
    cJSON_AddNumberToObject(r, "height_threshold_cm", st.sample.height_threshold_cm);
    cJSON_AddNumberToObject(r, "sensitivity", st.sample.sensitivity);
    cJSON_AddNumberToObject(r, "hz", st.fps_hz);
    cJSON_AddNumberToObject(r, "rad_frames", st.sample.rad_frames);
    cJSON_AddNumberToObject(r, "log_lines", st.sample.log_lines);
    cJSON_AddNumberToObject(r, "fall_events", st.sample.fall_events);
    char *txt = cJSON_PrintUnformatted(r);
    cJSON_Delete(r);
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_sendstr(req, txt ? txt : "{}");
    free(txt);
    return err;
}

static esp_err_t h_radar_get(httpd_req_t *req)
{
    return send_radar_json(req);
}

static esp_err_t h_radar_post(httpd_req_t *req)
{
    char *body = read_req_body(req, 384);
    if (body) {
        cJSON *j = cJSON_Parse(body);
        free(body);
        if (j) {
            cJSON *uh = cJSON_GetObjectItem(j, "usb_host");
            if (cJSON_IsBool(uh)) maix_radar_set_usb_pinned(cJSON_IsTrue(uh));
            cJSON *cf = cJSON_GetObjectItem(j, "clear_fall");
            if (cJSON_IsTrue(cf)) maix_radar_clear_fall();
            cJSON *rc = cJSON_GetObjectItem(j, "reconnect");
            if (cJSON_IsTrue(rc)) maix_radar_request_reconnect();
            cJSON *rx = cJSON_GetObjectItem(j, "uart_rx");
            cJSON *tx = cJSON_GetObjectItem(j, "uart_tx");
            if (cJSON_IsNumber(rx) && cJSON_IsNumber(tx)) {
                cJSON *bd = cJSON_GetObjectItem(j, "baud");
                maix_radar_open_uart(rx->valueint, tx->valueint, cJSON_IsNumber(bd) ? bd->valueint : 115200);
            }
            cJSON *we = cJSON_GetObjectItem(j, "wifi_enable");
            cJSON *wh = cJSON_GetObjectItem(j, "wifi_host");
            cJSON *wp = cJSON_GetObjectItem(j, "wifi_port");
            cJSON *ja = cJSON_GetObjectItem(j, "join_ap");
            if (cJSON_IsBool(we) && !cJSON_IsTrue(we)) {
                maix_radar_close_wifi();
            } else if ((cJSON_IsBool(we) && cJSON_IsTrue(we)) || cJSON_IsString(wh) || cJSON_IsBool(ja)) {
                const char *host = cJSON_IsString(wh) ? wh->valuestring : NULL;
                uint16_t port = cJSON_IsNumber(wp) ? (uint16_t)wp->valueint : MR60_ESPHOME_API_PORT;
                bool join_ap = cJSON_IsTrue(ja);
                maix_radar_open_wifi(host, port, join_ap);
            }
            cJSON_Delete(j);
        }
    }
    return send_radar_json(req);
}

static const char k_sonic_html[] =
"<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>SonicCrypt AIcam Bridge</title><style>"
"body{margin:0;padding:14px;background:#070c18;color:#e2e8f0;font-family:system-ui,sans-serif;max-width:560px;margin-inline:auto}"
"h2{margin:0 0 10px;color:#00f5d4}.card{background:#111c33;border:1px solid #24385b;border-radius:10px;padding:12px;margin-bottom:10px}"
"input,button{background:#1e293b;color:#f8fafc;border:1px solid #334155;border-radius:6px;padding:7px 10px;font-size:13px}"
"button{cursor:pointer}button.pri{background:#0f766e;border-color:#14b8a6}.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-top:8px}"
"canvas{image-rendering:pixelated;border:1px solid #38bdf8;border-radius:4px;background:#060a12}"
"</style></head><body><h2>SonicCrypt 6k Acoustic Modem</h2>"
"<div class='card'><div>Play AIcam Encrypted Sine WAV over Phone/PC Speaker:</div>"
"<div class='row'><audio id='au' controls style='width:100%'></audio></div>"
"<div class='row'><input id='msg' placeholder='Secret message' value='AIcam P4-EYE!' style='flex:1'>"
"<input id='key' placeholder='AES Key' value='SECRET42' style='width:120px'></div>"
"<div class='row'>"
"<button class='pri' onclick='act(\"enc_txt\")'>Encrypt Text WAV & Play</button>"
"<button class='pri' onclick='act(\"enc_img\")'>Encrypt Cam/Art WAV & Play</button>"
"<button onclick='act(\"step\")'>Cycle Cam/Art</button>"
"<button onclick='act(\"loop\")'>Loopback Test</button></div></div>"
"<div class='card'><div id='st' style='color:#38bdf8;font-size:13px'>Loading...</div>"
"<div class='row' style='margin-top:10px'><div><div style='font-size:12px'>TX 24x24</div><canvas id='txc' width='96' height='96'></canvas></div>"
"<div><div style='font-size:12px'>RX 24x24 SSTV</div><canvas id='rxc' width='96' height='96'></canvas></div></div>"
"<div id='rxm' style='margin-top:8px;color:#4ade80;font-family:monospace'></div></div>"
"<script>"
"const PAL=['#060a12','#0e7490','#38bdf8','#facc15'];"
"function draw24(id,hex){if(!hex||hex.length<576)return;const c=document.getElementById(id).getContext('2d');"
"for(let y=0;y<24;y++)for(let x=0;x<24;x++){c.fillStyle=PAL[(hex.charCodeAt(y*24+x)-48)&3];c.fillRect(x*4,y*4,4,4);}}"
"async function poll(){try{const j=await(await fetch('/api/sonic')).json();"
"document.getElementById('st').textContent=`${j.status} | Peak:${j.peak_hz}Hz | OK:${j.rx_ok} BadKey:${j.rx_bad}`;"
"document.getElementById('rxm').textContent='RX: '+j.rx_msg;draw24('txc',j.tx_img);draw24('rxc',j.rx_img);}catch(e){}}"
"async function act(a){const body=JSON.stringify({action:a,msg:document.getElementById('msg').value,key:document.getElementById('key').value});"
"await fetch('/api/sonic',{method:'POST',body});await poll();"
"if(a==='enc_txt'||a==='enc_img'){const au=document.getElementById('au');au.src='/sonic/latest.wav?t='+Date.now();au.play().catch(()=>{});}}"
"poll();setInterval(poll,800);document.getElementById('au').src='/sonic/latest.wav';"
"</script></body></html>";

static esp_err_t h_sonic_page(httpd_req_t *req)
{
    maix_ui_set_app(MAIX_APP_SONIC);
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, k_sonic_html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t h_sonic_wav(httpd_req_t *req)
{
    uint8_t *wav = NULL;
    size_t len = 0;
    if (!maix_sonic_copy_wav_bytes(&wav, &len) || !wav || len == 0) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "WAV unavailable");
    }
    httpd_resp_set_type(req, "audio/wav");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_send(req, (const char *)wav, (ssize_t)len);
    heap_caps_free(wav);
    return err;
}

static esp_err_t send_sonic_json(httpd_req_t *req)
{
    maix_sonic_state_t st;
    maix_sonic_get_state(&st);
    char tx_s[577], rx_s[577];
    for (int i = 0; i < 576; i++) {
        tx_s[i] = (char)('0' + (st.tx_pixels[i] & 3U));
        rx_s[i] = (char)('0' + (st.rx_pixels[i] & 3U));
    }
    tx_s[576] = '\0';
    rx_s[576] = '\0';

    cJSON *r = cJSON_CreateObject();
    cJSON_AddBoolToObject(r, "active", st.active);
    cJSON_AddBoolToObject(r, "image_mode", st.image_mode);
    cJSON_AddStringToObject(r, "key", st.key);
    cJSON_AddStringToObject(r, "tx_msg", st.tx_msg);
    cJSON_AddStringToObject(r, "rx_msg", st.rx_msg);
    cJSON_AddStringToObject(r, "status", st.status);
    cJSON_AddNumberToObject(r, "peak_hz", st.peak_freq_hz);
    cJSON_AddNumberToObject(r, "rx_ok", st.rx_text_ok + st.rx_img_ok);
    cJSON_AddNumberToObject(r, "rx_bad", st.rx_bad_key);
    cJSON_AddStringToObject(r, "tx_img", tx_s);
    cJSON_AddStringToObject(r, "rx_img", rx_s);
    char *txt = cJSON_PrintUnformatted(r);
    cJSON_Delete(r);
    httpd_resp_set_type(req, "application/json");
    esp_err_t err = httpd_resp_sendstr(req, txt ? txt : "{}");
    free(txt);
    return err;
}

static esp_err_t h_sonic_get(httpd_req_t *req)
{
    return send_sonic_json(req);
}

static esp_err_t h_sonic_post(httpd_req_t *req)
{
    maix_ui_set_app(MAIX_APP_SONIC);
    char *body = read_req_body(req, 384);
    if (body) {
        cJSON *j = cJSON_Parse(body);
        free(body);
        if (j) {
            const cJSON *jm = cJSON_GetObjectItem(j, "msg");
            const cJSON *jk = cJSON_GetObjectItem(j, "key");
            const cJSON *ja = cJSON_GetObjectItem(j, "action");
            const char *act = cJSON_IsString(ja) ? ja->valuestring : "";
            int fmode = -1;
            if (strcmp(act, "enc_txt") == 0) fmode = 0;
            else if (strcmp(act, "enc_img") == 0) fmode = 1;
            maix_sonic_set_text_and_key(cJSON_IsString(jm) ? jm->valuestring : NULL,
                                        cJSON_IsString(jk) ? jk->valuestring : NULL,
                                        fmode);
            if (strcmp(act, "enc_txt") == 0 || strcmp(act, "enc_img") == 0) {
                maix_sonic_encrypt_to_wav(NULL, 0);
            } else if (strcmp(act, "step") == 0) {
                maix_sonic_step_source(+1, NULL, 0);
            } else if (strcmp(act, "loop") == 0) {
                maix_sonic_trigger_loopback(NULL, 0);
            }
            cJSON_Delete(j);
        }
    }
    return send_sonic_json(req);
}

/* Dedicated Port 81 MJPEG Streamer */
static esp_err_t h_mjpeg_stream(httpd_req_t *req)
{
    static const char *CT = "multipart/x-mixed-replace;boundary=frame";
    httpd_resp_set_type(req, CT);
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    uint8_t *jpg = (uint8_t *)heap_caps_malloc(192 * 1024, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!jpg) return ESP_ERR_NO_MEM;

    char part_hdr[96];
    esp_err_t res = ESP_OK;
    while (res == ESP_OK) {
        size_t len = 0;
        if (maix_cam_get_latest_jpeg(jpg, 192 * 1024, &len) && len > 0) {
            int hlen = snprintf(part_hdr, sizeof(part_hdr),
                                "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                                (unsigned)len);
            res = httpd_resp_send_chunk(req, part_hdr, hlen);
            if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)jpg, (ssize_t)len);
            if (res == ESP_OK) res = httpd_resp_send_chunk(req, "\r\n", 2);
        }
        vTaskDelay(pdMS_TO_TICKS(55));
    }
    free(jpg);
    return res;
}

esp_err_t maix_web_start(void)
{
    if (s_srv_ide) return ESP_OK;

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = 80;
    cfg.ctrl_port = 32768;
    cfg.max_uri_handlers = 48;
    cfg.stack_size = 8192;
    cfg.lru_purge_enable = true;

    esp_err_t err = httpd_start(&s_srv_ide, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Web IDE httpd_start failed: %s", esp_err_to_name(err));
        return err;
    }

    static const httpd_uri_t uris[] = {
        {"/",                   HTTP_GET,  h_index,          NULL},
        {"/ide",                HTTP_GET,  h_ide,            NULL},
        {"/live",               HTTP_GET,  h_live_full,      NULL},
        {"/api/status",         HTTP_GET,  h_status,         NULL},
        {"/api/console",      HTTP_GET,  h_console,      NULL},
        {"/api/run",          HTTP_POST, h_run,          NULL},
        {"/api/stop",         HTTP_POST, h_stop,         NULL},
        {"/api/app",          HTTP_POST, h_app,          NULL},
        {"/api/led",          HTTP_POST, h_led,          NULL},
        {"/api/iso",          HTTP_POST, h_iso,          NULL},
        {"/api/filter",       HTTP_POST, h_filter,       NULL},
        {"/api/photo",        HTTP_POST, h_photo,        NULL},
        {"/api/record",       HTTP_POST, h_record,       NULL},
        {"/snapshot.jpg",     HTTP_GET,  h_snapshot,     NULL},
        {"/api/files",        HTTP_GET,  h_files,        NULL},
        {"/api/file",         HTTP_GET,  h_file_get,     NULL},
        {"/api/file",         HTTP_POST, h_file_post,    NULL},
        {"/api/wifi/connect",   HTTP_POST, h_wifi_connect,   NULL},
        {"/api/ble/status",     HTTP_GET,  h_ble_status,     NULL},
        {"/api/ble/scan",       HTTP_POST, h_ble_scan,       NULL},
        {"/api/ble/connect",    HTTP_POST, h_ble_connect,    NULL},
        {"/api/ble/disconnect", HTTP_POST, h_ble_disconnect, NULL},
        {"/api/ble/volume",     HTTP_POST, h_ble_volume,     NULL},
        {"/3d",                 HTTP_GET,  h_vec3d_page,     NULL},
        {"/api/vec3d/model",       HTTP_GET,  h_vec3d_model,    NULL},
        {"/api/vec3d/gltf",        HTTP_GET,  h_vec3d_gltf,     NULL},
        {"/api/vec3d/texture.png", HTTP_GET,  h_vec3d_tex,      NULL},
        {"/api/vec3d/save",        HTTP_POST, h_vec3d_save,     NULL},
        {"/api/vec3d/reset",       HTTP_POST, h_vec3d_reset,    NULL},
        {"/api/tinyml/models",     HTTP_GET,  h_tinyml_models,  NULL},
        {"/api/tinyml/load",       HTTP_POST, h_tinyml_load,    NULL},
        {"/api/tinyml/unload",     HTTP_POST, h_tinyml_unload,  NULL},
        {"/api/tinyml/upload",     HTTP_POST, h_tinyml_upload,  NULL},
        {"/api/network",           HTTP_POST, h_network_post,   NULL},
        {"/api/radar",             HTTP_GET,  h_radar_get,      NULL},
        {"/api/radar",             HTTP_POST, h_radar_post,     NULL},
        {"/sonic",                 HTTP_GET,  h_sonic_page,     NULL},
        {"/sonic/latest.wav",      HTTP_GET,  h_sonic_wav,      NULL},
        {"/api/sonic",             HTTP_GET,  h_sonic_get,      NULL},
        {"/api/sonic",             HTTP_POST, h_sonic_post,     NULL},
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(s_srv_ide, &uris[i]);
    }

    httpd_config_t scfg = HTTPD_DEFAULT_CONFIG();
    scfg.server_port = 81;
    scfg.ctrl_port = 32769;
    scfg.max_uri_handlers = 4;
    scfg.stack_size = 6144;
    scfg.lru_purge_enable = true;
    if (httpd_start(&s_srv_stream, &scfg) == ESP_OK) {
        static const httpd_uri_t s_uri = {"/stream", HTTP_GET, h_mjpeg_stream, NULL};
        httpd_register_uri_handler(s_srv_stream, &s_uri);
    }

    ESP_LOGI(TAG, "MaixVision Web IDE on :80 and MJPEG Streamer on :81/stream");
    return ESP_OK;
}
