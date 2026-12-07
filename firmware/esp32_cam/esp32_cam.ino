#include <Arduino.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include <WiFi.h>
#include <ESPmDNS.h>
#include <WiFiManager.h>   
#include <Preferences.h>
#include <ctype.h>




#define SETUP_AP_NAME        "DIMASCAM"  
#define SETUP_AP_PASSWORD    "cam12345"         
#define CONNECT_TIMEOUT_S    20                 
#define PORTAL_TIMEOUT_S     180                
#define LOST_WIFI_RESTART_MS 60000              
#define INFO_AP_MS           300000             
#define RESET_BUTTON_PIN     13                 




#define DEFAULT_PIN          "1234"             
#define PIN_MIN_LEN          4
#define PIN_MAX_LEN          12
#define PIN_MAX_FAILS        5                  
#define PIN_LOCK_MS          30000              

#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22
#define FLASH_GPIO_NUM 4

static httpd_handle_t camera_httpd = nullptr;
static httpd_handle_t stream_httpd = nullptr;
static int flashValue = 0;
static bool mdnsActive = false;
static bool mdnsAttempted = false;
static bool ipPrinted = false;
static uint32_t wifiLostSince = 0;
static uint32_t restartAtMs = 0;   
static bool portalUsed = false;    
static uint32_t infoApOffAt = 0;   
static char accessPin[PIN_MAX_LEN + 1] = DEFAULT_PIN;
static char hostName[24] = "esp32cam";   
static uint8_t pinFails = 0;
static bool pinLocked = false;
static uint32_t pinLockUntil = 0;

#define STREAM_BOUNDARY "frameboundarycam"
static const char* STREAM_TYPE = "multipart/x-mixed-replace;boundary=" STREAM_BOUNDARY;
static const char* STREAM_PART = "\r\n--" STREAM_BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";
static const char INDEX_HTML[] PROGMEM = R"HTMLPAGE(
<!doctype html>
<html lang="id">
<head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><meta name="theme-color" content="#10151d">
<title>ESP32-CAM</title>
<style>
:root{color-scheme:dark;--bg:#0b1017;--panel:#141d27;--line:#293747;--txt:#eef4fa;--muted:#9aaaba;--green:#56e2b2;--red:#ff7885}*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--txt);font:15px system-ui,-apple-system,Segoe UI,sans-serif}.page{max-width:1000px;margin:auto;padding:16px}.top{display:flex;align-items:center;justify-content:space-between;gap:10px;margin-bottom:12px}.title{font-weight:700;font-size:18px}.status{display:flex;align-items:center;gap:7px;color:var(--muted);font-size:13px}.dot{width:9px;height:9px;border-radius:50%;background:var(--red)}.dot.ok{background:var(--green);box-shadow:0 0 9px #56e2b277}.video{position:relative;background:#030507;border:1px solid var(--line);border-radius:14px;overflow:hidden;min-height:250px;aspect-ratio:4/3;display:grid;place-items:center}.video img{width:100%;height:100%;object-fit:contain}.waiting{position:absolute;color:var(--muted);text-align:center;padding:20px}.buttons{display:flex;gap:8px;margin-top:10px}.btn{background:#1a2733;border:1px solid var(--line);color:var(--txt);border-radius:10px;padding:10px 14px;font:inherit;cursor:pointer}.btn:active{transform:scale(.98)}.btn.main{color:#07140f;background:var(--green);border-color:var(--green);font-weight:650}.settings-toggle{width:100%;display:flex;justify-content:space-between;align-items:center;margin-top:14px;text-align:left}.arrow{font-size:20px;transition:transform .2s}.settings-toggle[aria-expanded=true] .arrow{transform:rotate(180deg)}.panel{display:none;background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:14px;margin-top:8px}.panel.open{display:block}.group{padding:12px 0;border-bottom:1px solid var(--line)}.group:last-child{border:0}.label{display:block;font-size:13px;margin-bottom:8px}.row{display:flex;justify-content:space-between;align-items:center;gap:10px}.row output{color:var(--green);font-size:13px}.inputrow{display:flex;gap:8px}input[type=text],select{min-width:0;background:#0b1219;color:var(--txt);border:1px solid var(--line);border-radius:9px;padding:10px;font:inherit}input[type=text]{flex:1}input[type=range]{width:100%;accent-color:var(--green)}.toggle{display:flex;align-items:center;gap:9px}.toggle input{width:18px;height:18px;accent-color:var(--green)}.meta{font-size:12px;color:var(--muted);line-height:1.5;margin:7px 0 0}.flashrow{display:flex;align-items:center;gap:10px}.flashrow input{width:20px;height:20px;accent-color:var(--green)}.toast{position:fixed;left:50%;bottom:16px;transform:translateX(-50%);padding:10px 14px;background:#1c2936;border:1px solid var(--line);border-radius:10px;opacity:0;pointer-events:none;transition:opacity .2s}.toast.show{opacity:1}@media(min-width:800px){.page{padding:22px}.video{aspect-ratio:16/10;max-height:72vh}.panel{padding:8px 18px}}
</style></head>
<body><main class="page">
<header class="top"><div class="title">ESP32-CAM</div><div class="status"><i class="dot" id="dot"></i><span id="statusText">Mengecek kamera…</span></div></header>
<div class="video"><img id="stream" alt="Live kamera"><div class="waiting" id="waiting">Menghubungkan ke kamera…</div></div>
<div class="buttons"><button class="btn main" id="refresh">⟳ Refresh koneksi</button><button class="btn" id="full">⛶</button></div>
<button class="btn settings-toggle" id="toggle" aria-expanded="false"><span>Pengaturan kamera</span><span class="arrow">⌄</span></button>
<section class="panel" id="panel">
<div class="group"><label class="label" for="cameraAddress">Alamat IP / nama kamera</label><div class="inputrow"><input type="text" id="cameraAddress" placeholder="tempel nilai CAMERA_IP di sini" autocomplete="url"><button class="btn" id="connect">Sambungkan</button></div><p class="meta">Serial Monitor menampilkan alamat kamera. Nama `esp32cam-XXXX.local` (tercetak di Serial Monitor) bisa dipakai pada jaringan yang mendukung mDNS. PIN bawaan 1234. Dashboard memakai IP ESP32-CAM di router; sambungkan HP ke Wi-Fi router yang sama. Jika dibuka dari GitHub, tekan Sambungkan dan izinkan akses jaringan lokal.</p></div>
<div class="group"><label class="label" for="framesize">Resolusi</label><select id="framesize"><option value="5">QVGA · 320×240 (lebih lancar)</option><option value="9">VGA · 640×480</option><option value="10">SVGA · 800×600</option><option value="11">XGA · 1024×768</option><option value="13">UXGA · 1600×1200</option></select></div>
<div class="group"><div class="row"><label class="label" for="quality">Kualitas gambar JPEG</label><output id="qualityVal">12</output></div><input id="quality" type="range" min="8" max="30" value="12"><p class="meta">Naikkan angka untuk mengurangi beban jaringan.</p></div>
<div class="group"><div class="row"><label class="label" for="brightness">Brightness</label><output id="brightnessVal">0</output></div><input id="brightness" type="range" min="-2" max="2" value="0"></div>
<div class="group"><div class="row"><label class="label" for="contrast">Contrast</label><output id="contrastVal">0</output></div><input id="contrast" type="range" min="-2" max="2" value="0"></div>
<div class="group"><label class="label">Senter / flash</label><div class="flashrow"><input type="checkbox" id="flashToggle"><input id="flash" type="range" min="0" max="100" value="0"><output id="flashVal">0%</output></div></div>
<div class="group row"><label class="toggle"><input id="hmirror" type="checkbox"> Mirror</label><label class="toggle"><input id="vflip" type="checkbox"> Flip</label></div>
<div class="group"><label class="label">Hotspot Wi-Fi kamera</label><button class="btn" id="resetWifi">📶 Ganti hotspot Wi-Fi</button><p class="meta">Menghapus Wi-Fi tersimpan (PIN tetap) dan me-restart kamera. Lalu sambungkan HP ke Wi-Fi <b>ESP32CAM-Setup</b> (password bawaan <b>cam12345</b>), buka <b>192.168.4.1</b>, pilih hotspot baru dan isi password. PIN dashboard juga bisa diganti di halaman itu.</p></div>
<p class="meta">Kamera harus tersambung ke Wi-Fi 2.4 GHz. HP yang membuka halaman harus berada pada jaringan yang sama.</p>
</section></main><div id="toast" class="toast"></div>
<script>
const $=id=>document.getElementById(id);let base='',toastTimer,connectTimer,streamAbort=null,previousObjectUrl='';
function flashMessage(t){const e=$('toast');e.textContent=t;e.classList.add('show');clearTimeout(toastTimer);toastTimer=setTimeout(()=>e.classList.remove('show'),2600)}
function isPrivateHost(host){if(host.endsWith('.local'))return true;const m=host.match(/^(\d{1,3})\.(\d{1,3})\.(\d{1,3})\.(\d{1,3})$/);if(!m)return false;const a=+m[1],b=+m[2];return a===10||a===192&&b===168||a===172&&b>=16&&b<=31}
function cameraOrigin(){return location.port!=='5500'&&isPrivateHost(location.hostname)}
function normalize(value){let s=value.trim();if(!s)throw Error('IP kosong');if(!/^https?:\/\
function getBase(){return base||(cameraOrigin()?location.origin:'')}
function localFetchOptions(extra={}){const o={mode:'cors',cache:'no-store',...extra};if(location.protocol==='https:')o.targetAddressSpace='local';return o}
let pin='';try{pin=localStorage.getItem('camPin')||''}catch(e){}
async function authFetch(path,timeout=5000){for(let i=0;i<2;i++){const c=new AbortController(),t=setTimeout(()=>c.abort(),timeout);let r;try{r=await fetch(getBase()+path+(path.includes('?')?'&':'?')+'pin='+encodeURIComponent(pin),localFetchOptions({signal:c.signal}))}finally{clearTimeout(t)}if(r.status===401&&i===0){const p=prompt(pin?'PIN salah. Masukkan PIN kamera:':'Masukkan PIN kamera (bawaan 1234):');if(p===null)return r;pin=p.trim();try{localStorage.setItem('camPin',pin)}catch(e){}continue}return r}}
function stopStream(){if(streamAbort){streamAbort.abort();streamAbort=null}if(previousObjectUrl){URL.revokeObjectURL(previousObjectUrl);previousObjectUrl=''}}
function updateStream(){const host=getBase();if(!host)return;stopStream();$('waiting').style.display='block';$('waiting').textContent='Menghubungkan ke kamera…';streamAbort=new AbortController();const controller=streamAbort;readMjpeg(host.replace(/:\d+$/,'')+':81/stream?pin='+encodeURIComponent(pin),controller).catch(e=>{if(streamAbort!==controller)return;if(e.name==='AbortError')return;if(e.message==='PIN'){$('waiting').style.display='block';$('waiting').textContent='PIN salah atau kamera terkunci sementara. Tekan Refresh.';return}$('waiting').style.display='block';$('waiting').textContent='Stream terputus, menyambungkan ulang…';scheduleReconnect()})}
function scheduleReconnect(){if(connectTimer)return;connectTimer=setTimeout(()=>{connectTimer=null;if(base)updateStream()},1200)}
$('stream').onload=()=>{$('waiting').style.display='none'};$('stream').onerror=()=>{$('waiting').style.display='block';$('waiting').textContent='Stream gagal. Cek IP, jaringan, dan daya kamera.'};
function concatBytes(a,b){const c=new Uint8Array(a.length+b.length);c.set(a);c.set(b,a.length);return c}
function findBytes(h,n,start=0){outer:for(let i=start;i<=h.length-n.length;i++){for(let j=0;j<n.length;j++)if(h[i+j]!==n[j])continue outer;return i}return -1}
function displayJpeg(bytes){const url=URL.createObjectURL(new Blob([bytes],{type:'image/jpeg'}));const old=previousObjectUrl;previousObjectUrl=url;$('stream').onload=()=>{$('waiting').style.display='none';if(old)URL.revokeObjectURL(old)};$('stream').src=url}
async function readMjpeg(url,controller){const res=await fetch(url,localFetchOptions({signal:controller.signal}));if(res.status===401||res.status===403)throw Error('PIN');if(!res.ok||!res.body)throw Error('stream tidak tersedia');const reader=res.body.getReader(),boundary=new TextEncoder().encode('\r\n--frameboundarycam\r\n'),headerEnd=new Uint8Array([13,10,13,10]);let buffer=new Uint8Array(0),started=false,lastFrame=Date.now(),stalled=false;const watchdog=setInterval(()=>{if(Date.now()-lastFrame>10000){stalled=true;controller.abort()}},1000);
  try{while(true){let consumed=false;
    if(!started){const p=findBytes(buffer,boundary);if(p>=0){buffer=buffer.slice(p+boundary.length);started=true;consumed=true}else if(buffer.length>boundary.length){buffer=buffer.slice(buffer.length-boundary.length)}}
    if(started){const h=findBytes(buffer,headerEnd);if(h>=0){const headers=new TextDecoder().decode(buffer.slice(0,h));const match=headers.match(/Content-Length:\s*(\d+)/i);if(match){const len=Number(match[1]),bodyStart=h+headerEnd.length;if(buffer.length>=bodyStart+len){displayJpeg(buffer.slice(bodyStart,bodyStart+len));lastFrame=Date.now();buffer=buffer.slice(bodyStart+len);started=false;consumed=true}}else{buffer=buffer.slice(h+headerEnd.length);started=false;consumed=true}}}
    if(consumed)continue;const part=await reader.read();if(part.done)break;buffer=concatBytes(buffer,part.value)
  }}catch(e){if(stalled)throw Error('Tidak ada frame kamera selama 10 detik');throw e}finally{clearInterval(watchdog)}
}
async function refresh(){const host=getBase();if(!host){$('statusText').textContent='Masukkan IP kamera di pengaturan';return false}$('statusText').textContent='Mengecek '+host+'…';$('dot').classList.remove('ok');try{const r=await authFetch('/status?t='+Date.now());if(!r.ok)throw Error('HTTP '+r.status);const s=await r.json();$('dot').classList.add('ok');$('statusText').textContent=s.wifi?'Terhubung · '+s.ip:'Kamera online · '+s.ip;if(s.quality){$('quality').value=s.quality;$('qualityVal').textContent=s.quality}if(s.flash!=null){$('flash').value=s.flash;$('flashVal').textContent=s.flash+'%';$('flashToggle').checked=s.flash>0}if(s.resolution){const m=s.resolution.match(/^(QVGA|VGA|SVGA|XGA|UXGA)/);if(m){const map={QVGA:'5',VGA:'9',SVGA:'10',XGA:'11',UXGA:'13'};$('framesize').value=map[m[1]]||'9'}}return true}catch(e){$('statusText').textContent=e.message==='HTTP 403'?'Terkunci 30 detik · PIN salah terlalu sering':e.message==='HTTP 401'?'PIN salah · tekan Refresh untuk coba lagi':e.name==='AbortError'?'Timeout · browser/router memblokir akses':'Gagal · izinkan akses lokal dan cek IP';return false}}
async function connect(){clearTimeout(connectTimer);const button=$('connect');button.disabled=true;button.textContent='Mengecek…';try{base=normalize($('cameraAddress').value);$('cameraAddress').value=new URL(base).host;localStorage.setItem('camAddress',base);const ok=await refresh();if(!ok)throw Error();updateStream();flashMessage('Kamera tersambung')}catch(e){if(e.message==='IP kosong')$('statusText').textContent='Masukkan IP kamera';flashMessage(e.message==='IP kosong'?'Masukkan IP dari Serial Monitor':'Gagal. Jika muncul prompt, izinkan akses jaringan lokal')}finally{button.disabled=false;button.textContent='Sambungkan'}}
$('refresh').onclick=async()=>{if(!base&&$('cameraAddress').value.trim())base=normalize($('cameraAddress').value);const ok=await refresh();if(ok){updateStream();flashMessage('Status diperbarui')}else flashMessage('Kamera belum tersambung')};$('connect').onclick=connect;$('cameraAddress').addEventListener('keydown',e=>{if(e.key==='Enter')connect()});$('cameraAddress').addEventListener('input',()=>{clearTimeout(connectTimer);if(location.protocol!=='https:'&&$('cameraAddress').value.trim().length>=7)connectTimer=setTimeout(connect,1000)});$('full').onclick=()=>{const v=document.querySelector('.video');if(v.requestFullscreen)v.requestFullscreen()};
$('resetWifi').onclick=async()=>{const host=getBase();if(!host){flashMessage('Sambungkan kamera dulu');return}if(!confirm('Hapus Wi-Fi tersimpan dan restart kamera?\nSetelah itu sambungkan ke Wi-Fi ESP32CAM-Setup lalu buka 192.168.4.1'))return;try{const r=await authFetch('/resetwifi');if(!r.ok)throw Error()}catch(e){flashMessage('Gagal. Cek PIN kamera');return}stopStream();$('dot').classList.remove('ok');$('statusText').textContent='Kamera restart. Sambungkan ke Wi-Fi ESP32CAM-Setup, buka 192.168.4.1';flashMessage('Kamera restart')};
$('toggle').onclick=()=>{const open=$('panel').classList.toggle('open');$('toggle').setAttribute('aria-expanded',open)};
async function setControl(name,value){const host=getBase();if(!host){flashMessage('Sambungkan kamera dulu');return}try{const r=await authFetch('/control?var='+encodeURIComponent(name)+'&val='+encodeURIComponent(value));const j=await r.json();if(!r.ok||!j.success)throw Error();flashMessage('Pengaturan disimpan')}catch(e){flashMessage('Gagal mengirim. Cek PIN / izinkan akses jaringan lokal')}}
function slider(id,name,suffix=''){const el=$(id);el.oninput=()=>$(id+'Val').textContent=el.value+suffix;el.onchange=()=>setControl(name,el.value)}
$('framesize').onchange=e=>setControl('framesize',e.target.value);slider('quality','quality');slider('brightness','brightness');slider('contrast','contrast');$('flash').oninput=()=>{$('flashVal').textContent=$('flash').value+'%'};$('flash').onchange=()=>{const value=Number($('flash').value);$('flashToggle').checked=value>0;setControl('flash',value)};$('flashToggle').onchange=e=>{const value=e.target.checked?100:0;$('flash').value=value;$('flashVal').textContent=value+'%';setControl('flash',value)};$('hmirror').onchange=e=>setControl('hmirror',e.target.checked?1:0);$('vflip').onchange=e=>setControl('vflip',e.target.checked?1:0);
const saved=localStorage.getItem('camAddress')||'';const ownCamera=cameraOrigin();base=saved?normalize(saved):(ownCamera?location.origin:'');if(base&&ownCamera){$('cameraAddress').value=new URL(base).host;refresh().then(ok=>{if(ok)updateStream()})}else{$('cameraAddress').value=saved?new URL(saved).host:'';$('statusText').textContent='Tempel IP kamera, tekan Sambungkan, lalu izinkan akses jaringan lokal'}
</script></body></html>
)HTMLPAGE";

static void addCorsHeaders(httpd_req_t* req) {
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, OPTIONS");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Private-Network", "true");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");
}
static esp_err_t corsOptionsHandler(httpd_req_t* req) {
  addCorsHeaders(req);
  return httpd_resp_send(req, nullptr, 0);
}

static bool validPin(const char* v) {
  if (!v) return false;
  size_t n = strlen(v);
  if (n < PIN_MIN_LEN || n > PIN_MAX_LEN) return false;
  for (size_t i = 0; i < n; i++) if (!isalnum((unsigned char)v[i])) return false;   
  return true;
}
static void loadPin() {
  Preferences pref; pref.begin("cam", false);
  String v = pref.getString("pin", DEFAULT_PIN); pref.end();
  if (validPin(v.c_str())) strcpy(accessPin, v.c_str());
}
static void savePin(const char* v) {
  if (!validPin(v) || strcmp(v, accessPin) == 0) return;
  Preferences pref; pref.begin("cam", false); pref.putString("pin", v); pref.end();
  strcpy(accessPin, v);
  Serial.println("PIN dashboard diperbarui.");
}

static int checkPin(httpd_req_t* req) {
  if (pinLocked) {
    if ((int32_t)(millis() - pinLockUntil) < 0) return 403;
    pinLocked = false; pinFails = 0;
  }
  char query[128], given[PIN_MAX_LEN + 8];
  size_t ql = httpd_req_get_url_query_len(req);
  if (!ql || ql >= sizeof(query) ||
      httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "pin", given, sizeof(given)) != ESP_OK) return 401;   
  if (strcmp(given, accessPin) == 0) { pinFails = 0; return 0; }
  if (++pinFails >= PIN_MAX_FAILS) { pinLocked = true; pinLockUntil = millis() + PIN_LOCK_MS; }
  return 401;
}

static bool requirePin(httpd_req_t* req) {
  int r = checkPin(req);
  if (r == 0) return true;
  httpd_resp_set_status(req, r == 403 ? "403 Forbidden" : "401 Unauthorized");
  httpd_resp_set_type(req, "application/json"); addCorsHeaders(req);
  httpd_resp_sendstr(req, "{\"success\":false}");
  return false;
}
static esp_err_t rootHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}
static esp_err_t streamHandler(httpd_req_t* req) {
  if (!requirePin(req)) return ESP_OK;
  httpd_resp_set_type(req, STREAM_TYPE);
  addCorsHeaders(req);
  char part[96];
  esp_err_t res = ESP_OK;
  while (true) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { res = ESP_FAIL; break; }
    size_t partLen = snprintf(part, sizeof(part), STREAM_PART, (unsigned)fb->len);
    res = httpd_resp_send_chunk(req, part, partLen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;
  }
  httpd_resp_send_chunk(req, nullptr, 0);
  return res;
}
static bool parseInt(const char* text, int& value) {
  if (!text || !*text) return false;
  char* end = nullptr;
  long parsed = strtol(text, &end, 10);
  if (*end != '\0' || parsed < -32768 || parsed > 32767) return false;
  value = (int)parsed;
  return true;
}
static esp_err_t controlHandler(httpd_req_t* req) {
  if (!requirePin(req)) return ESP_OK;
  char query[100], var[24], val[16];
  size_t queryLen = httpd_req_get_url_query_len(req);
  if (!queryLen || queryLen >= sizeof(query) ||
      httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
      httpd_query_key_value(query, "var", var, sizeof(var)) != ESP_OK ||
      httpd_query_key_value(query, "val", val, sizeof(val)) != ESP_OK) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid query"); return ESP_FAIL;
  }
  int value;
  if (!parseInt(val, value)) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid value"); return ESP_FAIL; }
  sensor_t* sensor = esp_camera_sensor_get();
  int result = -1;
  if (sensor && !strcmp(var, "framesize") && (value == 5 || value == 9 || value == 10 || value == 11 || value == 13)) result = sensor->set_framesize(sensor, (framesize_t)value);
  else if (sensor && !strcmp(var, "quality") && value >= 8 && value <= 30) result = sensor->set_quality(sensor, value);
  else if (sensor && !strcmp(var, "brightness") && value >= -2 && value <= 2) result = sensor->set_brightness(sensor, value);
  else if (sensor && !strcmp(var, "contrast") && value >= -2 && value <= 2) result = sensor->set_contrast(sensor, value);
  else if (sensor && !strcmp(var, "hmirror") && (value == 0 || value == 1)) result = sensor->set_hmirror(sensor, value);
  else if (sensor && !strcmp(var, "vflip") && (value == 0 || value == 1)) result = sensor->set_vflip(sensor, value);
  else if (!strcmp(var, "flash") && value >= 0 && value <= 100) {
    flashValue = value;
    uint32_t duty = (uint32_t)map(value, 0, 100, 0, 255);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(FLASH_GPIO_NUM, duty);
#else
    ledcWrite(0, duty);
#endif
    result = 0;
  }
  httpd_resp_set_type(req, "application/json"); addCorsHeaders(req);
  return httpd_resp_sendstr(req, result == 0 ? "{\"success\":true}" : "{\"success\":false}");
}
static const char* frameName() {
  sensor_t* s = esp_camera_sensor_get(); if (!s) return "Unknown";
  switch (s->status.framesize) {
    case FRAMESIZE_QVGA: return "QVGA 320x240";
    case FRAMESIZE_VGA: return "VGA 640x480";
    case FRAMESIZE_SVGA: return "SVGA 800x600";
    case FRAMESIZE_XGA: return "XGA 1024x768";
    case FRAMESIZE_UXGA: return "UXGA 1600x1200";
    default: return "Custom";
  }
}
static esp_err_t statusHandler(httpd_req_t* req) {
  if (!requirePin(req)) return ESP_OK;
  char json[240];
  bool connected = WiFi.status() == WL_CONNECTED;
  String ip = connected ? WiFi.localIP().toString() : String("-");
  sensor_t* sensor = esp_camera_sensor_get();
  int quality = sensor ? sensor->status.quality : 0;
  snprintf(json, sizeof(json), "{\"camera\":true,\"wifi\":%s,\"ap\":%s,\"ip\":\"%s\",\"rssi\":%d,\"heap\":%u,\"flash\":%d,\"quality\":%d,\"resolution\":\"%s\"}",
    connected ? "true" : "false", "false", ip.c_str(), connected ? WiFi.RSSI() : 0,
    (unsigned)ESP.getFreeHeap(), flashValue, quality, frameName());
  httpd_resp_set_type(req, "application/json"); addCorsHeaders(req); return httpd_resp_sendstr(req, json);
}

static esp_err_t resetWifiHandler(httpd_req_t* req) {
  if (!requirePin(req)) return ESP_OK;
  httpd_resp_set_type(req, "application/json"); addCorsHeaders(req);
  esp_err_t r = httpd_resp_sendstr(req, "{\"success\":true}");
  WiFiManager wm;
  wm.resetSettings();
  restartAtMs = millis() + 1500;
  if (restartAtMs == 0) restartAtMs = 1;
  return r;
}
static void copyEscaped(char* dst, size_t n, const char* src) {
  size_t j = 0;
  for (size_t i = 0; src[i] && j + 1 < n; i++) {
    char c = src[i];
    dst[j++] = (c == '<' || c == '>' || c == '&' || c == '"' || c == '\'') ? '?' : c;
  }
  dst[j] = 0;
}

static esp_err_t infoHandler(httpd_req_t* req) {
  char ssid[40], ip[20], page[1300];
  bool connected = WiFi.status() == WL_CONNECTED;
  copyEscaped(ssid, sizeof(ssid), connected ? WiFi.SSID().c_str() : "-");
  snprintf(ip, sizeof(ip), "%s", connected ? WiFi.localIP().toString().c_str() : "-");
  snprintf(page, sizeof(page),
    "<!doctype html><html><head><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'><title>ESP32-CAM Info</title></head>"
    "<body style='font:18px system-ui,sans-serif;background:#0b1017;color:#eef4fa;padding:20px;line-height:1.7'>"
    "<h2>ESP32-CAM</h2>"
    "<p>Nama kamera: <b>%s</b><br>WiFi router: <b>%s</b><br>IP kamera: <b style='color:#56e2b2;font-size:26px'>%s</b></p>"
    "<p>Pindahkan HP ke WiFi <b>%s</b>, lalu buka dashboard:<br><b>http://%s/</b><br><b>http://%s.local/</b></p>"
    "<p style='color:#9aaaba;font-size:14px'>Halaman ini hanya informasi. Hotspot ESP32CAM-Setup mati otomatis beberapa menit setelah pengaturan.</p></body></html>",
    hostName, ssid, ip, ssid, ip, hostName);
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, page, HTTPD_RESP_USE_STRLEN);
}
static void startServers() {
  httpd_config_t c = HTTPD_DEFAULT_CONFIG(); c.server_port = 80; c.ctrl_port = 32768; c.max_uri_handlers = 9; c.lru_purge_enable = true; c.recv_wait_timeout = 5; c.send_wait_timeout = 5;
  httpd_uri_t root = {.uri="/", .method=HTTP_GET, .handler=rootHandler, .user_ctx=nullptr};
  httpd_uri_t status = {.uri="/status", .method=HTTP_GET, .handler=statusHandler, .user_ctx=nullptr};
  httpd_uri_t control = {.uri="/control", .method=HTTP_GET, .handler=controlHandler, .user_ctx=nullptr};
  httpd_uri_t statusOpt = {.uri="/status", .method=HTTP_OPTIONS, .handler=corsOptionsHandler, .user_ctx=nullptr};
  httpd_uri_t controlOpt = {.uri="/control", .method=HTTP_OPTIONS, .handler=corsOptionsHandler, .user_ctx=nullptr};
  httpd_uri_t resetWifi = {.uri="/resetwifi", .method=HTTP_GET, .handler=resetWifiHandler, .user_ctx=nullptr};
  httpd_uri_t infoPage = {.uri="/info", .method=HTTP_GET, .handler=infoHandler, .user_ctx=nullptr};
  httpd_uri_t resetWifiOpt = {.uri="/resetwifi", .method=HTTP_OPTIONS, .handler=corsOptionsHandler, .user_ctx=nullptr};
  if (httpd_start(&camera_httpd, &c) == ESP_OK) {
    httpd_register_uri_handler(camera_httpd, &root); httpd_register_uri_handler(camera_httpd, &status);
    httpd_register_uri_handler(camera_httpd, &control); httpd_register_uri_handler(camera_httpd, &statusOpt); httpd_register_uri_handler(camera_httpd, &controlOpt);
    httpd_register_uri_handler(camera_httpd, &resetWifi); httpd_register_uri_handler(camera_httpd, &resetWifiOpt);
    httpd_register_uri_handler(camera_httpd, &infoPage);
  }
  httpd_config_t sc = HTTPD_DEFAULT_CONFIG(); sc.server_port = 81; sc.ctrl_port = 32769; sc.max_uri_handlers = 2; sc.lru_purge_enable = true; sc.send_wait_timeout = 5;
  httpd_uri_t stream = {.uri="/stream", .method=HTTP_GET, .handler=streamHandler, .user_ctx=nullptr};
  httpd_uri_t streamOpt = {.uri="/stream", .method=HTTP_OPTIONS, .handler=corsOptionsHandler, .user_ctx=nullptr};
  if (httpd_start(&stream_httpd, &sc) == ESP_OK) { httpd_register_uri_handler(stream_httpd, &stream); httpd_register_uri_handler(stream_httpd, &streamOpt); }
}
static bool initCamera() {
  camera_config_t c = {};
  c.ledc_channel=LEDC_CHANNEL_0; c.ledc_timer=LEDC_TIMER_0;
  c.pin_d0=Y2_GPIO_NUM; c.pin_d1=Y3_GPIO_NUM; c.pin_d2=Y4_GPIO_NUM; c.pin_d3=Y5_GPIO_NUM; c.pin_d4=Y6_GPIO_NUM; c.pin_d5=Y7_GPIO_NUM; c.pin_d6=Y8_GPIO_NUM; c.pin_d7=Y9_GPIO_NUM;
  c.pin_xclk=XCLK_GPIO_NUM; c.pin_pclk=PCLK_GPIO_NUM; c.pin_vsync=VSYNC_GPIO_NUM; c.pin_href=HREF_GPIO_NUM;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  c.pin_sccb_sda=SIOD_GPIO_NUM; c.pin_sccb_scl=SIOC_GPIO_NUM;
#else
  c.pin_sscb_sda=SIOD_GPIO_NUM; c.pin_sscb_scl=SIOC_GPIO_NUM;
#endif
  c.pin_pwdn=PWDN_GPIO_NUM; c.pin_reset=RESET_GPIO_NUM; c.xclk_freq_hz=20000000; c.pixel_format=PIXFORMAT_JPEG; c.grab_mode=CAMERA_GRAB_WHEN_EMPTY;
  if (psramFound()) { c.frame_size=FRAMESIZE_QVGA; c.jpeg_quality=20; c.fb_count=1; c.fb_location=CAMERA_FB_IN_PSRAM; }
  else { c.frame_size=FRAMESIZE_QVGA; c.jpeg_quality=20; c.fb_count=1; c.fb_location=CAMERA_FB_IN_DRAM; }
  return esp_camera_init(&c) == ESP_OK;
}

static void checkResetButton() {
  pinMode(RESET_BUTTON_PIN, INPUT_PULLUP);
  if (digitalRead(RESET_BUTTON_PIN) != LOW) return;
  Serial.println("Tombol reset WiFi terdeteksi, tahan 3 detik...");
  uint32_t t = millis();
  while (digitalRead(RESET_BUTTON_PIN) == LOW) {
    if (millis() - t >= 3000) {
      WiFiManager wm; wm.resetSettings();
      { Preferences pref; pref.begin("cam", false); pref.remove("pin"); pref.end(); }   
      Serial.println("WiFi tersimpan dihapus, PIN kembali ke default.");
      return;
    }
    delay(20);
  }
}

static void onPortalOpen(WiFiManager* wm) {
  portalUsed = true;
  Serial.println("Hotspot tersimpan tidak ditemukan / belum ada.");
  Serial.printf("Sambungkan HP ke WiFi \"%s\" (password: %s) lalu buka http://192.168.4.1\n", SETUP_AP_NAME, SETUP_AP_PASSWORD);
}


static bool connectWiFi() {
  WiFiManager wm;   
  WiFiManagerParameter pinParam("pin", "PIN dashboard (4-12 huruf/angka)", accessPin, PIN_MAX_LEN);
  wm.addParameter(&pinParam);
  wm.setSaveParamsCallback([&]() { savePin(pinParam.getValue()); });
  wm.setAPCallback(onPortalOpen);
  wm.setConnectTimeout(CONNECT_TIMEOUT_S);
  wm.setConfigPortalTimeout(PORTAL_TIMEOUT_S);
  wm.setTitle("ESP32-CAM WiFi");
  bool ok = wm.autoConnect(SETUP_AP_NAME, SETUP_AP_PASSWORD);
  if (ok) savePin(pinParam.getValue());   
  return ok;
}



static void startInfoAp() {
  WiFi.softAP(SETUP_AP_NAME, SETUP_AP_PASSWORD);
  infoApOffAt = millis() + INFO_AP_MS; if (!infoApOffAt) infoApOffAt = 1;
  Serial.printf("Info IP: sambungkan HP ke WiFi \"%s\" lalu buka http://192.168.4.1/info (aktif %d menit)\n", SETUP_AP_NAME, INFO_AP_MS / 60000);
}

static void serviceWiFi() {
  uint32_t now=millis();
  if (WiFi.status()==WL_CONNECTED) {
    wifiLostSince=0;
    if (!ipPrinted) {
      String ip=WiFi.localIP().toString();
      Serial.printf("WIFI_SSID=%s\n", WiFi.SSID().c_str());
      Serial.printf("CAMERA_IP=%s\n", ip.c_str());
      Serial.printf("DASHBOARD_URL=http://%s/\n", ip.c_str());
      ipPrinted=true;
    }
    if (!mdnsAttempted) {
      mdnsActive=MDNS.begin(hostName);
      mdnsAttempted=true;
      if(mdnsActive) Serial.printf("Nama lokal: http://%s.local/\n", hostName);
    }
    return;
  }
  if (mdnsActive) MDNS.end();
  mdnsActive=false; mdnsAttempted=false; ipPrinted=false;
  
  if (!wifiLostSince) wifiLostSince = now ? now : 1;
  else if (now - wifiLostSince > LOST_WIFI_RESTART_MS) {
    Serial.println("WiFi terputus terlalu lama, restart...");
    delay(100); ESP.restart();
  }
}
static void setupFlash() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(FLASH_GPIO_NUM,5000,8); ledcWrite(FLASH_GPIO_NUM,0);
#else
  ledcSetup(0,5000,8); ledcAttachPin(FLASH_GPIO_NUM,0); ledcWrite(0,0);
#endif
}
void setup() {
  Serial.begin(115200); delay(100); Serial.println("\nESP32-CAM Live starting"); setupFlash();
  checkResetButton();
  loadPin();
  Serial.printf("PIN dashboard: %s\n", accessPin);
  if (!initCamera()) { Serial.println("Camera init failed. Check AI Thinker board and PSRAM settings."); return; }
  sensor_t* s=esp_camera_sensor_get(); if(s){s->set_brightness(s,0);s->set_contrast(s,0);s->set_saturation(s,0);}
  
  snprintf(hostName, sizeof(hostName), "esp32cam-%04X", (unsigned)((ESP.getEfuseMac() >> 32) & 0xFFFF));
  Serial.printf("Nama kamera: %s\n", hostName);
  WiFi.mode(WIFI_STA); WiFi.setSleep(false); WiFi.setAutoReconnect(true); WiFi.setHostname(hostName);
  if (!connectWiFi()) {
    Serial.println("Portal timeout / gagal tersambung. Restart untuk mencoba lagi...");
    delay(500); ESP.restart();
  }
  WiFi.setSleep(false);   
  if (portalUsed) startInfoAp();
  startServers();   
  Serial.println("Web server port 80; stream port 81. ESP32-CAM tersambung sebagai klien WiFi.");
}
void loop() {
  serviceWiFi();
  if (infoApOffAt && (int32_t)(millis() - infoApOffAt) >= 0) { WiFi.softAPdisconnect(true); infoApOffAt = 0; Serial.println("Hotspot info dimatikan."); }
  if (restartAtMs && (int32_t)(millis() - restartAtMs) >= 0) { Serial.println("Restart (reset WiFi)..."); ESP.restart(); }
  delay(20);
}