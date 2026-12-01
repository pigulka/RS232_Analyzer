#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "web_server.h"
#include "rec_log.h"
#include "sniffer_data.h"
#include <time.h>
#include <sys/time.h>

static bool clockSet = false;
bool clock_valid() { return clockSet; }
bool clock_fmt(char* out, int n) {
  if (!clockSet) { out[0] = 0; return false; }
  time_t t = time(nullptr);
  struct tm tm; localtime_r(&t, &tm);
  strftime(out, n, "%d.%m.%Y %H:%M:%S", &tm);
  return true;
}

static WebServer* srv = nullptr;
static bool on = false;

static const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>RS232 Analyzer</title>
<style>body{background:#000;color:#ddd;font:14px monospace;margin:8px}
h1{font-size:17px;color:#0ff;margin:4px 0}table{border-collapse:collapse;margin:6px 0}
td,th{border:1px solid #333;padding:3px 8px}a{color:#fc4}#st{color:#8f8}
#lv{background:#080808;border:1px solid #333;height:60vh;overflow:auto;white-space:pre;padding:4px;margin:0}
.a{color:#0ff}.b{color:#fa0}.m{color:#f6f}.e{color:#666}button{background:#222;color:#ddd;border:1px solid #555;padding:4px 10px}</style></head>
<body><h1>RS232 ANALYZER &mdash; sniffer A&lt;&gt;B</h1><div id="st">...</div>
<table id="fl"></table>
<div><b>LIVE</b> <button onclick="P=!P;this.textContent=P?'WZNOW':'PAUZA'">PAUZA</button>
<button onclick="L.innerHTML=''">CZYSC</button> <label><input type="checkbox" id="fo" checked>przewijaj</label></div>
<pre id="lv"></pre>
<script>var S=0,P=false,L=document.getElementById('lv');
function esc(t){return t.replace(/&/g,'&amp;').replace(/</g,'&lt;')}
function row(l){var c=l[13]=='A'?'a':l[13]=='B'?'b':'m';
 if(l[0]=='T'){return '<span class=e>'+esc(l.substr(0,16))+'</span><span class='+c+'>'+esc(l.substr(16)).replace(/&lt;(..|...)&gt;/g,'<span class=e>&lt;$1&gt;</span>')+'</span>'}
 return '<span class=m>'+esc(l)+'</span>'}
function live(){if(P){setTimeout(live,500);return}
 fetch('/live?s='+S).then(r=>r.text()).then(t=>{var a=t.split('\n');var q=parseInt(a.shift());if(!isNaN(q))S=q;
 var h='';a.forEach(l=>{if(l.length)h+=row(l)+'\n'});if(h){L.insertAdjacentHTML('beforeend',h);
 if(L.childNodes.length>6000)L.innerHTML=L.innerHTML.slice(-200000);
 if(document.getElementById('fo').checked)L.scrollTop=L.scrollHeight}}).catch(()=>{}).finally(()=>setTimeout(live,500))}
function st(){fetch('/api/status').then(r=>r.json()).then(j=>{
 document.getElementById('st').textContent=(j.clk?j.clk+' | ':'')+'Baud '+j.baud+' | REC '+(j.rec?'LOG'+j.cur+' '+j.sb+' B':'wyl.')+' | limit pliku '+j.max+' B';
 var h='<tr><th>plik</th><th>rozmiar</th><th></th></tr>';
 j.f.forEach((s,i)=>{h+='<tr><td>LOG'+(i+1)+(j.rec&&j.cur==i+1?' &#9679;':'')+'</td><td>'+s+'</td><td>'+(s?'<a href="/log?n='+(i+1)+'">pobierz</a> &nbsp; <a href="/log?n='+(i+1)+'&v=1" target=_blank>pokaz</a>':'-')+'</td></tr>'});
 document.getElementById('fl').innerHTML=h}).catch(()=>{})}
fetch('/api/time?t='+Math.floor(Date.now()/1000)+'&o='+(-new Date().getTimezoneOffset()));st();setInterval(st,3000);live();</script></body></html>)HTML";

// czas z przeglądarki: /api/time?t=<epoch s>&o=<offset min>
static void hTime() {
  uint32_t t = srv->arg("t").toInt();
  int o = srv->arg("o").toInt();              // minuty na wschód od UTC
  if (t > 1700000000UL) {
    struct timeval tv = { (time_t)t, 0 };
    settimeofday(&tv, nullptr);
    char tz[16];
    snprintf(tz, sizeof(tz), "UTC%c%d:%02d", o >= 0 ? '-' : '+', abs(o) / 60, abs(o) % 60);
    setenv("TZ", tz, 1); tzset();
    clockSet = true;
    char b[24]; clock_fmt(b, sizeof(b));
    Serial.printf("[WIFI] zegar ustawiony: %s\n", b);
  }
  srv->send(200, "text/plain", clockSet ? "OK" : "ERR");
}

static void hRoot() { srv->send_P(200, "text/html", PAGE); }

static void hStatus() {
  char ck[24]; clock_fmt(ck, sizeof(ck));
  String j = "{\"clk\":\"" + String(ck) + "\",\"baud\":" + String(currentBaud) + ",\"rec\":" + (isRecording ? "1" : "0") +
             ",\"cur\":" + String(currentLogIndex + 1) + ",\"sb\":" + String(reclog_session_bytes()) +
             ",\"max\":" + String(reclog_max_size()) + ",\"f\":[";
  for (int i = 0; i < MAX_LOG_FILES; i++) { if (i) j += ","; j += String(reclog_file_size(i)); }
  j += "]}";
  srv->send(200, "application/json", j);
}

static void hLog() {
  int n = srv->arg("n").toInt() - 1;
  if (n < 0 || n >= MAX_LOG_FILES || !SPIFFS.exists(logFiles[n])) { srv->send(404, "text/plain", "brak pliku"); return; }
  if (isRecording && n == currentLogIndex) reclog_flush();
  fs::File f = SPIFFS.open(logFiles[n], FILE_READ);
  if (!srv->hasArg("v"))
    srv->sendHeader("Content-Disposition", "attachment; filename=\"LOG" + String(n + 1) + ".txt\"");
  srv->streamFile(f, "text/plain; charset=utf-8");
  f.close();
}

static void hLive() {
  uint32_t since = srv->arg("s").toInt();
  String out;
  out.reserve(2048);
  String body;
  uint32_t seq = reclog_live_get(since, out);
  body.reserve(out.length() + 12);
  body = String(seq) + "\n" + out;
  srv->send(200, "text/plain; charset=utf-8", body);
}

void wifi_begin() {
  if (on) return;
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);
  if (!srv) {
    srv = new WebServer(80);
    srv->on("/", hRoot);
    srv->on("/api/status", hStatus);
    srv->on("/log", hLog);
    srv->on("/live", hLive);
    srv->on("/api/time", hTime);
    srv->onNotFound([] { srv->send(404, "text/plain", "404"); });
  }
  srv->begin();
  on = true;
  Serial.printf("[WIFI] AP %s / %s  http://%s\n", WIFI_SSID, WIFI_PASS, WiFi.softAPIP().toString().c_str());
}

void wifi_end() {
  if (!on) return;
  srv->stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  on = false;
  Serial.println("[WIFI] OFF");
}

void wifi_loop() { if (on && srv) srv->handleClient(); }
bool wifi_on() { return on; }
static bool suspended = false;
void wifi_suspend() { if (on) { wifi_end(); suspended = true; } }
void wifi_resume()  { if (suspended) { suspended = false; if (wifi_cfg_enabled()) wifi_begin(); } }
int  wifi_clients() { return on ? WiFi.softAPgetStationNum() : 0; }

bool wifi_cfg_enabled() {
  fs::File f = SPIFFS.open("/wifi.cfg", FILE_READ);
  if (!f) return true;
  int c = f.read(); f.close();
  return c != '0';
}
void wifi_set_enabled(bool e) {
  fs::File f = SPIFFS.open("/wifi.cfg", FILE_WRITE);
  if (f) { f.print(e ? '1' : '0'); f.close(); }
  if (e) wifi_begin(); else wifi_end();
}

