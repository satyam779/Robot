// =====================================================================
// ESP32 Techy Robot — WiFi AP + Captive Portal + Classic Bluetooth
// WiFi:  works on iOS, Android, PC (browser → http://192.168.4.1)
// BT:    works on PC (Web Serial) + Android (Serial BT Terminal app)
// =====================================================================
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <BluetoothSerial.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <esp_arduino_version.h>

const char* AP_SSID = "TECHY_CAR_WIFI";
const char* AP_PASS = "12345678";

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

#define enA 5
#define in1 15
#define in2 16
#define in3 17
#define in4 19
#define enB 18

const int PWM_CH_A=0, PWM_CH_B=1, PWM_FREQ=20000, PWM_RES=8;

#define TRIG_PIN 14
#define ECHO_PIN 27

int mode=0, Speed=130, cmd=0, prevMode=-1;
unsigned long modeBannerMs=0;
bool showingBanner=false, dirShown=false;
unsigned long dirShownMs=0;
const unsigned long DIR_MS=400;
unsigned long lastTelMs=0;
const unsigned long TEL_MS=100;
const long AUTO_TH=30;
const unsigned long AUTO_TURN=350;

WebServer server(80);
DNSServer dnsServer;
BluetoothSerial BT;

// Prototypes
void initMotorPWM(int pin,int ch);
void setMotorSpeed(int pin,int ch,int spd);
long ultraRead();
void processCmd(int c,long d);
void showBanner(const char* m);
void showDist(long d);
void showDirDist(int dir,long d);
void mFwd(); void mBack(); void mLeft(); void mRight(); void mStop(); void mFwdAuto();
void handleRoot(); void handleControl(); void handleStatus(); void handleNotFound();

void initMotorPWM(int pin,int ch){
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3,0,0)
  ledcAttach(pin,PWM_FREQ,PWM_RES);
#else
  ledcSetup(ch,PWM_FREQ,PWM_RES); ledcAttachPin(pin,ch);
#endif
}
void setMotorSpeed(int pin,int ch,int spd){
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3,0,0)
  ledcWrite(pin,spd);
#else
  ledcWrite(ch,spd);
#endif
}

// =====================================================================
// DASHBOARD HTML
// =====================================================================
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="en"><head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<meta name="apple-mobile-web-app-capable" content="yes">
<title>Techy Robot</title>
<style>
*{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent;user-select:none}
body{background:#080b11;color:#f0f4f8;font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',sans-serif;min-height:100vh;padding:10px;overflow-x:hidden}
h1{font-size:1.2rem;font-weight:800;letter-spacing:2px;background:linear-gradient(90deg,#fff,#00f0ff);-webkit-background-clip:text;-webkit-text-fill-color:transparent}
header{display:flex;justify-content:space-between;align-items:center;background:rgba(17,22,37,.85);border:1px solid rgba(255,255,255,.08);border-radius:14px;padding:12px 14px;margin-bottom:12px;backdrop-filter:blur(10px)}
.badge{display:flex;align-items:center;gap:6px;background:rgba(0,0,0,.3);padding:4px 10px;border-radius:18px;border:1px solid rgba(255,255,255,.06)}
.dot{width:8px;height:8px;border-radius:50%;background:#ff0055;box-shadow:0 0 6px #ff0055;flex-shrink:0}
.dot.on{background:#39ff14;box-shadow:0 0 8px #39ff14;animation:pu 2s infinite}
@keyframes pu{50%{transform:scale(1.3)}}
.st{font-size:.72rem;color:#8a99ad}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
@media(max-width:600px){.grid{grid-template-columns:1fr}}
.card{background:rgba(17,22,37,.75);border:1px solid rgba(255,255,255,.07);border-radius:12px;padding:14px;backdrop-filter:blur(8px)}
.ct{font-size:.72rem;font-weight:700;letter-spacing:1px;text-transform:uppercase;color:#00f0ff;margin-bottom:11px;padding-bottom:8px;border-bottom:1px solid rgba(255,255,255,.06)}
.protos{display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-bottom:10px}
.proto{border:1px solid rgba(255,255,255,.08);border-radius:9px;padding:9px 6px;text-align:center;cursor:pointer;transition:.15s;font-size:.72rem;font-weight:600}
.proto:active{transform:scale(.97)}
.proto.sel{border-color:#00f0ff;background:rgba(0,240,255,.08);color:#00f0ff}
.proto .sub{font-size:.58rem;color:#8a99ad;margin-top:2px;font-weight:400}
.proto.sel .sub{color:#00f0ff}
.cbtn{width:100%;background:linear-gradient(135deg,#00f0ff,#09f);color:#000;border:none;border-radius:9px;padding:12px;font-weight:800;font-size:.85rem;cursor:pointer;transition:.2s;box-shadow:0 3px 12px rgba(0,240,255,.2);letter-spacing:.5px}
.cbtn:active{transform:scale(.97)}
.cbtn.disc{background:linear-gradient(135deg,#ff0055,#900);color:#fff}
.tip{background:rgba(255,255,255,.02);border-left:3px solid #00f0ff;border-radius:4px;padding:7px 10px;font-size:.68rem;line-height:1.5;color:#8a99ad;margin-top:8px}
.tip b{color:#f0f4f8}
#smsg{font-size:.72rem;color:#8a99ad;text-align:center;margin-top:6px;min-height:16px}
.wbox{display:none;margin-bottom:8px}
.wbox label{font-size:.65rem;color:#8a99ad;text-transform:uppercase;letter-spacing:.5px;display:block;margin-bottom:3px}
.wbox input{width:100%;background:rgba(0,0,0,.4);border:1px solid rgba(255,255,255,.08);border-radius:7px;padding:8px;color:#f0f4f8;font-size:.85rem;text-align:center;outline:none;-webkit-appearance:none}
.dpw{display:flex;flex-direction:column;align-items:center;gap:10px}
.dpad{display:grid;grid-template-columns:repeat(3,1fr);grid-template-rows:repeat(3,1fr);gap:7px;width:190px;height:190px}
.db{border:1px solid rgba(255,255,255,.07);border-radius:10px;display:flex;align-items:center;justify-content:center;cursor:pointer;transition:.12s;background:rgba(255,255,255,.03)}
.db svg{width:24px;height:24px;fill:#8a99ad;transition:.12s}
.db:active,.db.act{background:rgba(0,240,255,.15);border-color:#00f0ff;box-shadow:0 0 12px rgba(0,240,255,.2);transform:scale(.93)}
.db:active svg,.db.act svg{fill:#00f0ff}
#bu{grid-column:2;grid-row:1}#bl{grid-column:1;grid-row:2}
#bs{grid-column:2;grid-row:2;background:rgba(255,0,85,.05);border-color:rgba(255,0,85,.15)}
#bs svg{fill:#ff0055}#bs:active,#bs.act{background:rgba(255,0,85,.18);border-color:#ff0055}
#br{grid-column:3;grid-row:2}#bd{grid-column:2;grid-row:3}
.kh{font-size:.65rem;color:#8a99ad;text-align:center}
.sv{font-size:1.8rem;font-weight:800;color:#00f0ff;text-shadow:0 0 8px rgba(0,240,255,.3)}
.sl{-webkit-appearance:none;width:100%;height:5px;border-radius:3px;background:rgba(255,255,255,.1);outline:none;cursor:pointer;margin:10px 0}
.sl::-webkit-slider-thumb{-webkit-appearance:none;width:18px;height:18px;border-radius:50%;background:#00f0ff;box-shadow:0 0 6px #00f0ff;cursor:pointer}
.prs{display:grid;grid-template-columns:repeat(3,1fr);gap:6px}
.pb{background:rgba(255,255,255,.03);border:1px solid rgba(255,255,255,.07);border-radius:7px;padding:7px 3px;font-size:.68rem;color:#f0f4f8;cursor:pointer;transition:.15s;text-align:center}
.pb.act{border-color:#00f0ff;background:rgba(0,240,255,.08);color:#00f0ff}
.mc{border:1px solid rgba(255,255,255,.07);border-radius:9px;padding:10px 12px;display:flex;align-items:center;justify-content:space-between;cursor:pointer;transition:.15s;margin-bottom:6px}
.mc:last-child{margin-bottom:0}
.mc.act{border-color:#00f0ff;background:rgba(0,240,255,.06)}
.mn{font-size:.76rem;font-weight:700}.md{font-size:.62rem;color:#8a99ad;margin-top:2px}
.mi{width:10px;height:10px;border:2px solid #8a99ad;border-radius:50%;flex-shrink:0}
.mc.act .mi{border-color:#00f0ff;background:#00f0ff;box-shadow:0 0 4px #00f0ff}
.full{grid-column:1/-1}
.tg{display:grid;grid-template-columns:110px 1fr;gap:12px;align-items:center}
@media(max-width:380px){.tg{grid-template-columns:1fr}}
.gw{position:relative;width:110px;height:110px}
.gw svg{transform:rotate(-90deg)}
.gb{fill:none;stroke:rgba(255,255,255,.06);stroke-width:7}
.gp{fill:none;stroke:#39ff14;stroke-width:7;stroke-dasharray:283;stroke-dashoffset:283;stroke-linecap:round;transition:.3s}
.gv{position:absolute;inset:0;display:flex;flex-direction:column;align-items:center;justify-content:center}
.gnum{font-size:1.3rem;font-weight:800}.gunit{font-size:.55rem;color:#8a99ad;text-transform:uppercase}
.oled{background:#000;border:2px solid #333;border-radius:6px;padding:6px;font-family:monospace;height:110px;display:flex;flex-direction:column;position:relative;overflow:hidden}
.oled::after{content:'';position:absolute;inset:0;background:linear-gradient(transparent 50%,rgba(0,0,0,.12) 50%);background-size:100% 3px;pointer-events:none;z-index:1}
.oh{font-size:6px;color:#8dc;border-bottom:1px solid #333;padding-bottom:2px;margin-bottom:3px;display:flex;justify-content:space-between}
.os{flex:1;display:flex;flex-direction:column;align-items:center;justify-content:center;text-align:center;color:#fff}
.clog{background:rgba(3,5,10,.95);border:1px solid rgba(255,255,255,.06);border-radius:10px;padding:10px}
.chdr{display:flex;justify-content:space-between;align-items:center;border-bottom:1px solid rgba(255,255,255,.05);padding-bottom:6px;margin-bottom:6px}
.ctt{font-size:.65rem;color:#8a99ad;text-transform:uppercase;letter-spacing:1px;font-weight:700}
.clb{background:none;border:1px solid rgba(255,255,255,.08);color:#8a99ad;padding:2px 6px;border-radius:3px;cursor:pointer;font-size:.6rem}
.co{height:70px;overflow-y:auto;display:flex;flex-direction:column;gap:2px;font-size:.68rem}
.cl{line-height:1.3;color:#8a99ad}.cl.tx{color:#39ff14}.cl.rx{color:#00f0ff}.cl.err{color:#ff0055}
</style></head><body>
<header>
<div style="display:flex;align-items:center;gap:10px">
<div style="width:32px;height:32px;background:linear-gradient(135deg,#00f0ff,#70f);border-radius:7px;display:flex;align-items:center;justify-content:center;box-shadow:0 0 10px rgba(0,240,255,.25);flex-shrink:0">
<svg width="16" height="16" viewBox="0 0 24 24" fill="#fff"><path d="M18.92 6.01C18.72 5.42 18.16 5 17.5 5h-11c-.66 0-1.21.42-1.42 1.01L3 11.5V19a1 1 0 001 1h1a1 1 0 001-1v-1h12v1a1 1 0 001 1h1a1 1 0 001-1v-7.5l-2.08-5.99zM6.5 16a1.5 1.5 0 110-3 1.5 1.5 0 010 3zm11 0a1.5 1.5 0 110-3 1.5 1.5 0 010 3zM5 10l1.5-4.5h11L19 10H5z"/></svg>
</div>
<div><h1>Techy Robot</h1><p style="font-size:.6rem;color:#8a99ad;letter-spacing:.5px">WiFi + Bluetooth</p></div>
</div>
<div class="badge"><div class="dot" id="sdot"></div><span class="st" id="slbl">OFFLINE</span></div>
</header>
<div class="grid">
<div class="card">
<div class="ct">Connection</div>
<div class="protos">
<div class="proto sel" id="opt-wifi" onclick="setPr('wifi')">&#128225; WiFi<div class="sub">iOS/Android/PC</div></div>
<div class="proto" id="opt-serial" onclick="setPr('serial')">&#128268; Bluetooth<div class="sub">PC only (Web Serial)</div></div>
</div>
<div class="wbox" id="wbox">
<label>ESP32 IP</label>
<input type="text" id="wip" value="192.168.4.1">
</div>
<button class="cbtn" id="cbtn" onclick="toggle()">CONNECT</button>
<div id="smsg"></div>
<div class="tip" id="tip"><b>WiFi:</b> Connect to <b>TECHY_CAR_WIFI</b> (pw: 12345678). If prompted "no internet" tap <b>Stay Connected</b>. Then tap CONNECT.</div>
</div>
<div class="card">
<div class="ct">Speed</div>
<div style="display:flex;justify-content:space-between;align-items:flex-end;margin-bottom:2px">
<div><div style="font-size:.62rem;color:#8a99ad;text-transform:uppercase;letter-spacing:.5px">PWM</div><div class="sv" id="snum">130</div></div>
<div style="font-size:.62rem;color:#8a99ad">21-255</div>
</div>
<input type="range" min="21" max="255" value="130" class="sl" id="sr" oninput="setSp(this.value)">
<div class="prs">
<button class="pb" onclick="setSp(80)" id="p80">CRAWL 80</button>
<button class="pb act" onclick="setSp(150)" id="p150">CRUISE 150</button>
<button class="pb" onclick="setSp(255)" id="p255">TURBO 255</button>
</div>
</div>
<div class="card">
<div class="ct">Steering</div>
<div class="dpw">
<div class="dpad">
<div class="db" id="bu" onmousedown="dn('UP')" onmouseup="up()" ontouchstart="dn('UP')" ontouchend="up()"><svg viewBox="0 0 24 24"><path d="M4 12l1.41 1.41L11 7.83V20h2V7.83l5.58 5.59L20 12l-8-8z"/></svg></div>
<div class="db" id="bl" onmousedown="dn('LEFT')" onmouseup="up()" ontouchstart="dn('LEFT')" ontouchend="up()"><svg viewBox="0 0 24 24"><path d="M20 11H7.83l5.59-5.59L12 4l-8 8 8 8 1.41-1.41L7.83 13H20z"/></svg></div>
<div class="db" id="bs" onclick="doStp()"><svg viewBox="0 0 24 24"><path d="M6 6h12v12H6z"/></svg></div>
<div class="db" id="br" onmousedown="dn('RIGHT')" onmouseup="up()" ontouchstart="dn('RIGHT')" ontouchend="up()"><svg viewBox="0 0 24 24"><path d="M12 4l-1.41 1.41L16.17 11H4v2h12.17l-5.58 5.59L12 20l8-8z"/></svg></div>
<div class="db" id="bd" onmousedown="dn('DOWN')" onmouseup="up()" ontouchstart="dn('DOWN')" ontouchend="up()"><svg viewBox="0 0 24 24"><path d="M20 12l-1.41-1.41L13 16.17V4h-2v12.17L5.41 10.76 4 12l8 8z"/></svg></div>
</div>
<div class="kh">Hold to move &bull; Release to stop<br>PC: W/A/S/D or Arrows, Space=Stop</div>
</div>
</div>
<div class="card">
<div class="ct">Mode</div>
<div class="mc act" id="m0" onclick="setMd(0)"><div><div class="mn">Manual</div><div class="md">D-pad / keyboard control</div></div><div class="mi"></div></div>
<div class="mc" id="m1" onclick="setMd(1)"><div><div class="mn">Reserved</div><div class="md">Fixed speed 150</div></div><div class="mi"></div></div>
<div class="mc" id="m2" onclick="setMd(2)"><div><div class="mn">Auto Obstacle</div><div class="md">Ultrasonic avoidance</div></div><div class="mi"></div></div>
</div>
<div class="card full">
<div class="ct">Live Telemetry</div>
<div class="tg">
<div class="gw">
<svg width="110" height="110" viewBox="0 0 110 110"><circle class="gb" cx="55" cy="55" r="45"/><circle class="gp" id="gbar" cx="55" cy="55" r="45"/></svg>
<div class="gv"><div class="gnum" id="dval">---</div><div class="gunit">cm</div></div>
</div>
<div class="oled">
<div class="oh"><span>SSD1306</span><span id="ob">MANUAL</span></div>
<div class="os" id="osc"><div style="font-size:12px;font-weight:bold;text-shadow:0 0 3px #fff">TECHY ROBOT</div><div style="font-size:8px;color:#999;margin-top:3px">Ready</div></div>
</div>
</div>
</div>
<div class="clog full">
<div class="chdr"><span class="ctt">Console</span><button class="clb" onclick="clr()">Clear</button></div>
<div class="co" id="co"><div class="cl">[Sys] Ready. Connect via WiFi or Bluetooth.</div></div>
</div>
</div>
<script>
var pr='wifi',cn=false,md=0,sp=130,cd=null;
var sport=null,sw=null,sr=null,kR=false;
var wip='192.168.4.1',wp=null;
var od=999,ba=false,bt=null;
var ks={};

var selfH=location.hostname&&location.hostname!=='localhost'&&location.hostname!=='127.0.0.1';
var isIOS=/iPad|iPhone|iPod/.test(navigator.userAgent);
var isAndroid=/Android/i.test(navigator.userAgent);
var isMobile=isIOS||isAndroid;

var $=function(id){return document.getElementById(id)};

window.addEventListener('load',function(){
  if(selfH){
    wip=location.hostname;
    $('wip').value=wip;
    setPr('wifi');
    lg('Auto-connecting via WiFi...');
    $('smsg').textContent='Auto-connecting...';
    setTimeout(doC,500);
  }
  if(isIOS){
    $('opt-serial').style.opacity='.4';
    $('opt-serial').style.pointerEvents='none';
  }
});

function setPr(p){
  if(cn){lg('Disconnect first.','err');return;}
  pr=p;
  $('opt-wifi').className='proto'+(p==='wifi'?' sel':'');
  $('opt-serial').className='proto'+(p==='serial'?' sel':'');
  $('wbox').style.display=p==='wifi'?'block':'none';
  if(p==='wifi') $('tip').innerHTML='<b>WiFi:</b> Connect to <b>TECHY_CAR_WIFI</b> (pw: 12345678). Tap <b>Stay Connected</b> if prompted. Then CONNECT.';
  else $('tip').innerHTML='<b>Bluetooth:</b> Pair <b>TECHY_ROBOT1</b> in your OS Bluetooth settings first. Then click CONNECT to select its COM port.<br><b>Android/iOS:</b> Use <b>Serial Bluetooth Terminal</b> app instead.';
  lg('Protocol: '+p.toUpperCase());
}

function lg(m,t){
  var d=document.createElement('div');
  d.className='cl'+(t?' '+t:'');
  d.textContent='['+new Date().toLocaleTimeString().slice(0,8)+'] '+m;
  $('co').appendChild(d);
  $('co').scrollTop=$('co').scrollHeight;
  while($('co').childNodes.length>80)$('co').removeChild($('co').firstChild);
}
function clr(){$('co').innerHTML='';lg('Cleared.');}

function setCS(c,l){
  cn=c;
  $('sdot').className='dot'+(c?' on':'');
  $('slbl').textContent=c?'CONNECTED':'OFFLINE';
  $('cbtn').textContent=c?'DISCONNECT':'CONNECT';
  $('cbtn').className='cbtn'+(c?' disc':'');
  $('smsg').textContent=c?(l||''):'';
  if(c)oW();else oO();
}

function toggle(){if(cn)dis();else doC();}

function doC(){
  if(pr==='wifi'){doWifi();}
  else{doSerial();}
}

function doWifi(){
  wip=$('wip').value.trim();
  var base=selfH?'':('http://'+wip);
  lg('WiFi connecting to '+wip+'...');
  $('smsg').textContent='Connecting...';
  var ac=new AbortController();
  var t=setTimeout(function(){ac.abort();},4000);
  fetch(base+'/status',{signal:ac.signal,cache:'no-store'})
  .then(function(r){clearTimeout(t);if(!r.ok)throw new Error('HTTP '+r.status);return r.json();})
  .then(function(d){
    setCS(true,'WiFi');lg('WiFi connected!');
    if(d.distance!==undefined)uD(d.distance);
    sndMd(md);sndSp(sp);
    wp=setInterval(function(){
      var ac2=new AbortController();var t2=setTimeout(function(){ac2.abort();},900);
      fetch((selfH?'':('http://'+wip))+'/status',{signal:ac2.signal,cache:'no-store'})
      .then(function(r){clearTimeout(t2);if(r.ok)return r.json();})
      .then(function(d){if(d&&d.distance!==undefined)uD(d.distance);})
      .catch(function(){});
    },400);
  })
  .catch(function(e){
    clearTimeout(t);
    lg('WiFi failed: '+e.message,'err');
    $('smsg').textContent='Failed. Connected to TECHY_CAR_WIFI?';
    $('smsg').style.color='#ff0055';
    setTimeout(function(){$('smsg').style.color='';},4000);
  });
}

function doSerial(){
  if(!('serial' in navigator)){lg('Web Serial not supported. Use Chrome/Edge on PC.','err');$('smsg').textContent='Not supported on this browser';return;}
  lg('Opening serial port...');
  navigator.serial.requestPort().then(function(p){
    sport=p;
    return sport.open({baudRate:115200});
  }).then(function(){
    sw=sport.writable.getWriter();
    kR=true;rdS();
    setCS(true,'BT Serial');lg('Bluetooth Serial connected!');
    setTimeout(function(){sndMd(md);sndSp(sp);},1200);
  }).catch(function(e){lg(e.message,'err');sport=null;sw=null;});
}

function dis(){
  lg('Disconnecting...');
  if(pr==='serial'){
    kR=false;
    if(sr)try{sr.cancel();}catch(e){}
    if(sw)try{sw.close();sw.releaseLock();}catch(e){}
    if(sport)try{sport.close();}catch(e){}
    sport=null;sw=null;sr=null;
  }else{
    if(wp){clearInterval(wp);wp=null;}
  }
  setCS(false);
}

function snd(v){
  if(!cn)return;
  if(pr==='serial'&&sw){
    sw.write(new Uint8Array([v])).then(function(){lg('TX:'+v,'tx');}).catch(function(e){lg('TX err:'+e.message,'err');});
  }else if(pr==='wifi'){
    var base=selfH?'':('http://'+wip);
    var ac=new AbortController();var t=setTimeout(function(){ac.abort();},1000);
    fetch(base+'/control?cmd='+v,{signal:ac.signal,cache:'no-store'})
    .then(function(r){clearTimeout(t);if(r.ok)return r.json();else throw new Error('HTTP '+r.status);})
    .then(function(d){lg('CMD '+v+' OK','tx');if(d&&d.distance!==undefined)uD(d.distance);})
    .catch(function(e){lg('Send err:'+e.message,'err');});
  }
}

function rdS(){
  if(!sport||!sport.readable||!kR)return;
  sr=sport.readable.getReader();
  var dec=new TextDecoder(),buf='';
  function rd(){
    if(!kR){sr.releaseLock();return;}
    sr.read().then(function(res){
      if(res.done){sr.releaseLock();return;}
      buf+=dec.decode(res.value);
      var lines=buf.split('\n');buf=lines.pop();
      for(var i=0;i<lines.length;i++){var s=lines[i].trim();if(s){lg('RX:'+s,'rx');var n=parseInt(s);if(!isNaN(n))uD(n);}}
      rd();
    }).catch(function(e){if(kR)lg('RX err:'+e.message,'err');sr.releaseLock();});
  }
  rd();
}

function sndMd(m){snd(m===0?8:m===1?9:10);}
function sndSp(s){snd(Math.max(21,Math.min(255,s)));}
function setSp(v){sp=parseInt(v);$('snum').textContent=sp;$('sr').value=sp;['80','150','255'].forEach(function(x){$('p'+x).className='pb'+(sp===parseInt(x)?' act':'');});sndSp(sp);}
function setMd(m){md=m;[0,1,2].forEach(function(i){$('m'+i).className='mc'+(i===m?' act':'');});sndMd(m);$('ob').textContent=['MANUAL','RESERVED','AUTO'][m];oBn(['Manual','Reserved','Auto Obstacle'][m]);}

var MAP={UP:1,DOWN:2,LEFT:3,RIGHT:4};
function dn(dir){if(md!==0)return;cd=dir;snd(MAP[dir]);['bu','bl','br','bd','bs'].forEach(function(x){$(x).classList.remove('act');});var ids={UP:'bu',DOWN:'bd',LEFT:'bl',RIGHT:'br'};if(ids[dir])$(ids[dir]).classList.add('act');rO();}
function up(){if(md!==0)return;cd='STOP';snd(5);['bu','bl','br','bd'].forEach(function(x){$(x).classList.remove('act');});$('bs').classList.add('act');setTimeout(function(){$('bs').classList.remove('act');},250);rO();}
function doStp(){up();}

document.addEventListener('keydown',function(e){if(e.target.tagName==='INPUT')return;var k=e.key.toLowerCase();if('wasdarrowuparrowdownarrowleftarrowright '.indexOf(k)>=0){e.preventDefault();ks[k]=1;hk();}});
document.addEventListener('keyup',function(e){delete ks[e.key.toLowerCase()];hk();});
function hk(){var d=null;if(ks['w']||ks['arrowup'])d='UP';else if(ks['s']||ks['arrowdown'])d='DOWN';else if(ks['a']||ks['arrowleft'])d='LEFT';else if(ks['d']||ks['arrowright'])d='RIGHT';else if(ks[' '])d='STOP';if(d===cd)return;if(!d||d==='STOP')up();else dn(d);}

function uD(d){od=d;if(d>=999||d<0){$('dval').textContent='---';uG(0,999);}else{$('dval').textContent=d;uG(Math.min(100,d/80*100),d);}if(!ba)rO();}
function uG(p,d){var o=283-(p/100)*283;$('gbar').style.strokeDashoffset=o;$('gbar').style.stroke=d<20?'#ff0055':d<45?'#ff9900':'#39ff14';}

function oW(){$('osc').innerHTML='<div style="font-size:14px;font-weight:bold">Connected!</div>';setTimeout(function(){if(cn)rO();},1200);}
function oO(){$('osc').innerHTML='<div style="font-size:11px;font-weight:bold;text-shadow:0 0 3px #fff">TECHY ROBOT</div><div style="font-size:8px;color:#999;margin-top:2px">Disconnected</div>';$('ob').textContent='OFFLINE';$('dval').textContent='---';uG(0,999);}
function oBn(m){ba=true;if(bt)clearTimeout(bt);$('osc').innerHTML='<div style="font-size:11px;font-weight:bold;border:1px solid #fff;padding:5px 8px">'+m+'</div>';bt=setTimeout(function(){ba=false;rO();},1000);}
function rO(){if(ba)return;var ds=od>=999?'---':od;var ar={UP:'\u25B2',DOWN:'\u25BC',LEFT:'\u25C0',RIGHT:'\u25B6'};if(md===0&&cd&&cd!=='STOP'&&ar[cd]){$('osc').innerHTML='<div style="font-size:22px;text-shadow:0 0 4px #fff">'+ar[cd]+'</div><div style="font-size:9px;margin-top:2px">'+cd+'</div><div style="font-size:7px;color:#8dc;margin-top:4px">'+ds+' cm</div>';}else{$('osc').innerHTML='<div style="font-size:7px;color:#8dc">Distance</div><div style="font-size:18px;font-weight:bold">'+ds+' <span style="font-size:10px">cm</span></div><div style="font-size:7px;color:#8dc;margin-top:4px">Spd:'+sp+'</div>';}}
</script></body></html>
)rawliteral";

// =====================================================================
// SETUP
// =====================================================================
void setup() {
  Serial.begin(115200);
  pinMode(in1,OUTPUT);pinMode(in2,OUTPUT);pinMode(in3,OUTPUT);pinMode(in4,OUTPUT);
  initMotorPWM(enA,PWM_CH_A); initMotorPWM(enB,PWM_CH_B);
  pinMode(TRIG_PIN,OUTPUT); pinMode(ECHO_PIN,INPUT);

  if(!display.begin(SSD1306_SWITCHCAPVCC,0x3C)){Serial.println("OLED fail!");while(1);}
  display.clearDisplay();display.setTextSize(2);display.setTextColor(WHITE);
  display.setCursor(8,18);display.print("Welcome!");display.display();delay(1000);

  BT.begin("TECHY_ROBOT1");
  Serial.println("BT: TECHY_ROBOT1");

  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  WiFi.softAP(AP_SSID,AP_PASS);
  Serial.print("AP IP: ");Serial.println(WiFi.softAPIP());

  dnsServer.start(53,"*",WiFi.softAPIP());

  server.on("/",handleRoot);
  server.on("/control",handleControl);
  server.on("/status",handleStatus);
  server.on("/hotspot-detect.html",handleRoot);
  server.on("/library/test/success.html",handleRoot);
  server.on("/success.txt",[]{server.send(200,"text/plain","success");});
  server.on("/generate_204",handleRoot);
  server.on("/gen_204",handleRoot);
  server.on("/ncsi.txt",[]{server.send(200,"text/plain","Microsoft NCSI");});
  server.onNotFound(handleNotFound);
  server.begin();
  Serial.println("HTTP started");

  display.clearDisplay();display.setTextSize(1);display.setTextColor(WHITE);
  display.setCursor(0,0);display.print("WiFi:TECHY_CAR_WIFI");
  display.setCursor(0,12);display.print("Pass:12345678");
  display.setCursor(0,24);display.print("Open:192.168.4.1");
  display.setCursor(0,36);display.print("BT:TECHY_ROBOT1");
  display.setCursor(0,52);display.setTextSize(2);display.print("Ready!");
  display.display();delay(2000);
  prevMode=mode;
}

// =====================================================================
// LOOP
// =====================================================================
void loop(){
  dnsServer.processNextRequest();
  server.handleClient();
  long dist=ultraRead();

  if(BT.available()){
    int in=BT.read();
    Serial.print("BT:");Serial.println(in);
    if(in>20)Speed=constrain(in,21,255);
    else cmd=in;
  }

  if(millis()-lastTelMs>=TEL_MS){lastTelMs=millis();BT.println(dist);}

  if(cmd==8){mode=0;mStop();}
  if(cmd==9){mode=1;Speed=150;}
  if(cmd==10){mode=2;Speed=255;}

  setMotorSpeed(enA,PWM_CH_A,Speed);
  setMotorSpeed(enB,PWM_CH_B,Speed);

  if(mode!=prevMode){
    showingBanner=true;modeBannerMs=millis();
    if(mode==0)showBanner("Manual");
    else if(mode==2)showBanner("Auto Mode");
    else showBanner("Mode 1");
    prevMode=mode;
  }
  if(showingBanner&&millis()-modeBannerMs>1000){showingBanner=false;display.clearDisplay();display.display();}

  if(mode==0){processCmd(cmd,dist);if(cmd>=1&&cmd<=5)cmd=-1;}

  if(mode==2){
    if(dist>AUTO_TH)mFwdAuto();
    else{mStop();delay(40);mLeft();setMotorSpeed(enA,PWM_CH_A,Speed);setMotorSpeed(enB,PWM_CH_B,Speed);delay(AUTO_TURN);mFwdAuto();}
    if(!showingBanner)showDist(dist);
  }

  if(!showingBanner&&mode!=2&&!dirShown)showDist(dist);
  if(dirShown&&millis()-dirShownMs>DIR_MS){dirShown=false;if(!showingBanner)showDist(dist);}
  delay(30);
}

// =====================================================================
// HTTP
// =====================================================================
void handleRoot(){
  server.sendHeader("Cache-Control","no-cache,no-store,must-revalidate");
  server.sendHeader("Access-Control-Allow-Origin","*");
  server.send(200,"text/html",index_html);
}
void handleNotFound(){
  server.sendHeader("Location","http://192.168.4.1",true);
  server.send(302,"text/plain","");
}
void handleControl(){
  server.sendHeader("Access-Control-Allow-Origin","*");
  server.sendHeader("Cache-Control","no-cache");
  if(server.hasArg("cmd")){int v=server.arg("cmd").toInt();if(v>20)Speed=constrain(v,21,255);else cmd=v;Serial.print("WiFi:");Serial.println(v);}
  long d=ultraRead();
  server.send(200,"application/json","{\"distance\":"+String(d)+",\"mode\":"+String(mode)+",\"speed\":"+String(Speed)+"}");
}
void handleStatus(){
  server.sendHeader("Access-Control-Allow-Origin","*");
  server.sendHeader("Cache-Control","no-cache");
  long d=ultraRead();
  server.send(200,"application/json","{\"distance\":"+String(d)+",\"mode\":"+String(mode)+",\"speed\":"+String(Speed)+"}");
}

// =====================================================================
// OLED
// =====================================================================
void showBanner(const char* m){display.clearDisplay();display.setTextSize(2);display.setTextColor(WHITE);display.setCursor(0,18);display.print(m);display.display();}
void showDist(long d){display.clearDisplay();display.setTextColor(WHITE);display.setTextSize(1);display.setCursor(0,0);display.print("Distance:");display.setTextSize(2);display.setCursor(0,18);if(d>=999)display.print("---");else{display.print(d);display.print(" cm");}display.setTextSize(1);display.setCursor(0,50);display.print("Spd:");display.print(Speed);display.display();}
void showDirDist(int dir,long d){
  display.clearDisplay();display.setTextColor(WHITE);int cx=64,cy=24;
  if(dir==0)display.fillTriangle(cx,cy-18,cx-16,cy+12,cx+16,cy+12,WHITE);
  else if(dir==2)display.fillTriangle(cx,cy+18,cx-16,cy-12,cx+16,cy-12,WHITE);
  else if(dir==1)display.fillTriangle(cx+18,cy,cx-12,cy-16,cx-12,cy+16,WHITE);
  else if(dir==3)display.fillTriangle(cx-18,cy,cx+12,cy-16,cx+12,cy+16,WHITE);
  else display.fillRect(cx-14,cy-14,28,28,WHITE);
  const char* lb[]={"FWD","RIGHT","BACK","LEFT","STOP"};
  if(dir>=0&&dir<=4){int tw=strlen(lb[dir])*12;display.setTextSize(2);display.setCursor((128-tw)/2,48);display.print(lb[dir]);}
  display.setTextSize(1);display.setCursor(80,0);display.print("D:");
  display.setCursor(80,10);display.setTextSize(2);if(d>=999)display.print("--");else display.print(d);
  display.setTextSize(1);display.print("cm");display.display();
}

// =====================================================================
// ULTRASONIC
// =====================================================================
long ultraRead(){
  digitalWrite(TRIG_PIN,LOW);delayMicroseconds(2);
  digitalWrite(TRIG_PIN,HIGH);delayMicroseconds(10);
  digitalWrite(TRIG_PIN,LOW);
  long dur=pulseIn(ECHO_PIN,HIGH,30000);
  return dur==0?999:dur/29/2;
}

// =====================================================================
// MOTORS
// =====================================================================
void processCmd(int c,long d){
  int dir=-1;
  if(c==1){mFwd();dir=0;}else if(c==2){mBack();dir=2;}
  else if(c==3){mLeft();dir=3;}else if(c==4){mRight();dir=1;}
  else if(c==5){mStop();dir=4;}
  if(dir>=0){showDirDist(dir,d);dirShown=true;dirShownMs=millis();}
}
void mFwd(){digitalWrite(in1,HIGH);digitalWrite(in2,LOW);digitalWrite(in3,HIGH);digitalWrite(in4,LOW);}
void mBack(){digitalWrite(in1,LOW);digitalWrite(in2,HIGH);digitalWrite(in3,LOW);digitalWrite(in4,HIGH);}
void mLeft(){digitalWrite(in1,LOW);digitalWrite(in2,HIGH);digitalWrite(in3,HIGH);digitalWrite(in4,LOW);}
void mRight(){digitalWrite(in1,HIGH);digitalWrite(in2,LOW);digitalWrite(in3,LOW);digitalWrite(in4,HIGH);}
void mStop(){digitalWrite(in1,LOW);digitalWrite(in2,LOW);digitalWrite(in3,LOW);digitalWrite(in4,LOW);}
void mFwdAuto(){digitalWrite(in1,HIGH);digitalWrite(in2,LOW);digitalWrite(in3,HIGH);digitalWrite(in4,LOW);}
