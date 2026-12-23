// Wi-Fi setup by showing a Wi-Fi QR code to the camera. Runs only if the saved Wi-Fi does not connect at boot.
#pragma once
#include <Preferences.h>
#include <DNSServer.h>
#include "mbedtls/base64.h"
#include <WebServer.h>
#include "quirc.h"
#define FLASH_PIN 4    // white LED
#define RED_PIN   33   // small red LED, LOW = on

static char wSsid[33], wPass[65];
static volatile bool scanDone = false;

static void blink(int n, int ms) {
  for (int i = 0; i < n; i++) { analogWrite(FLASH_PIN, 40); delay(ms); analogWrite(FLASH_PIN, 0); delay(ms); }
}

static bool tryWifi(const char *s, const char *p, uint32_t ms) {
  WiFi.disconnect(); delay(200);
  WiFi.begin(s, p);
  uint32_t t = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t < ms) delay(200);
  return WiFi.status() == WL_CONNECTED;
}

// copies one field of "WIFI:T:WPA;S:name;P:pass;;", handling \; \: \\ escapes
static bool qrField(const char *q, char key, char *out, size_t max) {
  if (strncmp(q, "WIFI:", 5)) return false;
  for (const char *p = q + 5; *p;) {
    bool hit = p[0] == key && p[1] == ':';
    size_t n = 0;
    while (*p && *p != ';') {
      if (*p == '\\' && p[1]) p++;
      if (hit && n < max + 2) { if (n >= 2 && n - 2 < max - 1) out[n - 2] = *p; n++; }
      p++;
    }
    if (hit) { out[n < 2 ? 0 : min(n - 2, max - 1)] = 0; return true; }
    if (*p) p++;
  }
  return false;
}

// ---- saved networks: the last 3 are remembered ----
static void saveWifi(const String &s, const String &p) {
  Preferences pr; pr.begin("vigil", false);
  String os[3], op[3]; for (int i = 0; i < 3; i++) { os[i] = pr.getString(("s" + String(i)).c_str(), ""); op[i] = pr.getString(("p" + String(i)).c_str(), ""); }
  pr.putString("s0", s); pr.putString("p0", p);
  for (int i = 0, n = 1; i < 3 && n < 3; i++) if (os[i].length() && os[i] != s) { pr.putString(("s" + String(n)).c_str(), os[i]); pr.putString(("p" + String(n)).c_str(), op[i]); n++; }
  pr.end();
}
static bool trySaved(uint32_t ms) {
  Preferences pr; pr.begin("vigil", false);
  if (!pr.isKey("s0") && pr.isKey("ssid")) { pr.putString("s0", pr.getString("ssid", "")); pr.putString("p0", pr.getString("pass", "")); }   // saved by older versions
  for (int i = 0; i < 4; i++) {
    String s = i < 3 ? pr.getString(("s" + String(i)).c_str(), "") : String(WIFI_SSID);
    String p = i < 3 ? pr.getString(("p" + String(i)).c_str(), "") : String(WIFI_PASS);
    if (!s.length()) continue;
    strlcpy(wSsid, s.c_str(), sizeof wSsid); strlcpy(wPass, p.c_str(), sizeof wPass);
    Serial.printf("Wi-Fi: trying \"%s\"\n", wSsid);
    if (tryWifi(wSsid, wPass, ms)) { pr.end(); return true; }
  }
  pr.end(); return false;
}
static void useNew(const String &s, const String &p) {
  Serial.printf("Trying new Wi-Fi \"%s\"\n", s.c_str());
  blink(1, 100);
  if (tryWifi(s.c_str(), p.c_str(), 20000)) { saveWifi(s, p); Serial.println("Wi-Fi saved, restarting"); blink(3, 600); ESP.restart(); }
  Serial.println("Could not connect (wrong password, or 5 GHz network)");
  WiFi.disconnect(); blink(10, 60);
}
// network added from the app while the camera was online
static void wifiFromApp(const char *m) {
  char es[64], ep[100], s[36] = "", p[68] = ""; size_t n = 0;
  if (!jget(m, "s", es, sizeof es) || !jget(m, "p", ep, sizeof ep)) return;
  if (mbedtls_base64_decode((uint8_t *)s, 32, &n, (const uint8_t *)es, strlen(es)) || !n) return;
  s[n] = 0; n = 0;
  if (mbedtls_base64_decode((uint8_t *)p, 64, &n, (const uint8_t *)ep, strlen(ep))) return;
  p[n] = 0; saveWifi(s, p);
  Serial.printf("Wi-Fi \"%s\" saved from the app\n", s);
}
// while offline, go round the saved networks
static void nextSaved() {
  static int i = 0; Preferences pr; pr.begin("vigil", false);
  for (int k = 0; k < 4; k++) {
    i = (i + 1) % 4;
    String s = i < 3 ? pr.getString(("s" + String(i)).c_str(), "") : String(WIFI_SSID);
    if (!s.length()) continue;
    String p = i < 3 ? pr.getString(("p" + String(i)).c_str(), "") : String(WIFI_PASS);
    strlcpy(wSsid, s.c_str(), sizeof wSsid); strlcpy(wPass, p.c_str(), sizeof wPass); break;
  }
  pr.end();
}
// wifi.txt on the SD card: line 1 = name, line 2 = password. Deleted after reading.
static void wifiFromSd() {
  if (SD_MMC.begin("/sdcard", true)) {
    File f = SD_MMC.open("/wifi.txt");
    if (f) {
      String s = f.readStringUntil('\n'), p = f.readStringUntil('\n'); f.close();
      if (s.startsWith("\xEF\xBB\xBF")) s.remove(0, 3);   // Notepad marker
      s.replace("\r", ""); p.replace("\r", "");
      if (s.length()) { saveWifi(s, p); SD_MMC.remove("/wifi.txt"); Serial.println("Wi-Fi taken from wifi.txt"); }
    }
  }
  SD_MMC.end(); pinMode(FLASH_PIN, OUTPUT); digitalWrite(FLASH_PIN, LOW);
}
static String esc(String s) { s.replace("&", "&amp;"); s.replace("<", "&lt;"); s.replace("\"", "&quot;"); return s; }

// ---- setup page: tap a network, type the password ----
static String netList() {
  String o; int n = WiFi.scanNetworks();            // ESP32 radio is 2.4 GHz only, so every result is usable
  for (int i = 0, shown = 0; i < n && shown < 20; i++) {
    String s = WiFi.SSID(i); bool dup = !s.length();
    for (int k = 0; k < i && !dup; k++) dup = WiFi.SSID(k) == s;
    if (dup) continue;
    shown++;
    int r = WiFi.RSSI(i); bool open = WiFi.encryptionType(i) == WIFI_AUTH_OPEN;
    o += "<button type=button class=n data-s=\"" + esc(s) + "\" data-o=" + (open ? "1" : "0") + "><span>" + esc(s) +
         "</span><small>" + (r > -60 ? "Strong" : r > -72 ? "Good" : "Weak") + (open ? ", open" : "") + "</small></button>";
  }
  WiFi.scanDelete();
  return o.length() ? o : String("<p>No Wi-Fi found. Tap Scan again.</p>");
}
static const char PAGE_HEAD[] PROGMEM = R"H(<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>Vigil Wi-Fi</title><style>
:root{color-scheme:light dark}body{font:17px system-ui,sans-serif;max-width:420px;margin:auto;padding:20px}
input,button,a.b{display:block;width:100%;box-sizing:border-box;font:inherit;padding:15px;margin:8px 0;border:1px solid #8886;border-radius:12px;background:transparent;color:inherit;text-align:center;text-decoration:none}
button.n{display:flex;justify-content:space-between;gap:8px;text-align:left;overflow-wrap:anywhere}button.on{border:2px solid #0a7cff}
#go{background:#0a7cff;color:#fff;border:0}small{opacity:.65;white-space:nowrap}</style>
<h2>Vigil Wi-Fi</h2><p>अपना Wi-Fi दबाएँ, पासवर्ड डालें, Connect दबाएँ।<br>Tap your Wi-Fi, enter the password, tap Connect.</p>)H";
static const char PAGE_TAIL[] PROGMEM = R"T(<a class=b href="/?scan=1">Scan again / दोबारा खोजें</a>
<form method=post action=/save><input name=s id=s placeholder="Wi-Fi name" maxlength=32 autocapitalize=none autocorrect=off required>
<input name=p id=p type=password placeholder=Password maxlength=64 autocapitalize=none>
<button type=button id=eye>Show password</button><button id=go>Connect</button></form>
<script>
var s=document.getElementById('s'),p=document.getElementById('p');
[].forEach.call(document.querySelectorAll('.n'),function(b){b.onclick=function(){
[].forEach.call(document.querySelectorAll('.n'),function(x){x.className='n'});b.className='n on';
s.value=b.getAttribute('data-s');p.value='';if(b.getAttribute('data-o')!='1'){p.focus();p.scrollIntoView({block:'center'})}}});
document.getElementById('eye').onclick=function(){p.type=p.type=='password'?'text':'password'};
</script>)T";

// ---- setup mode: phone hotspot page AND QR camera at the same time ----
static void scanTask(void *arg) {
  camera_config_t c = *(camera_config_t *)arg;
  c.pixel_format = PIXFORMAT_RGB565; c.frame_size = FRAMESIZE_VGA; c.fb_count = 1;
  c.fb_location = CAMERA_FB_IN_PSRAM; c.grab_mode = CAMERA_GRAB_LATEST;
  WiFi.disconnect(); WiFi.mode(WIFI_AP_STA);
  String options = netList();
  WiFi.softAP("Vigil-Setup", "vigil1234");
  static String newS, newP, note = "Choose your Wi-Fi";
  DNSServer dns; dns.start(53, "*", WiFi.softAPIP());
  WebServer web(80);
  web.on("/", [&]() {
    if (web.hasArg("scan")) options = netList();
    web.sendHeader("Cache-Control", "no-store");
    web.send(200, "text/html", String(FPSTR(PAGE_HEAD)) + "<p><b>" + note + "</b></p>" + options + FPSTR(PAGE_TAIL));
  });
  // Android, iPhone and Windows all test for internet with their own address: send each one to our page
  web.onNotFound([&]() { web.sendHeader("Location", "http://192.168.4.1/"); web.send(302, "text/plain", "Vigil Wi-Fi"); });
  web.on("/save", HTTP_POST, [&]() {
    newS = web.arg("s"); newP = web.arg("p");
    note = "Last try did not connect. Check the password (2.4 GHz only).";
    web.send(200, "text/html", "<meta name=viewport content='width=device-width'><h2>Connecting…</h2><p>3 long white flashes = connected. 10 quick flashes = failed, join Vigil-Setup again.");
  });
  web.begin();
  struct quirc *q = quirc_new();
  struct quirc_code *code = (struct quirc_code *)ps_malloc(sizeof(struct quirc_code));
  struct quirc_data *data = (struct quirc_data *)ps_malloc(sizeof(struct quirc_data));
  bool cam = q && code && data && quirc_resize(q, 640, 480) >= 0 && esp_camera_init(&c) == ESP_OK;
  Serial.printf("SETUP MODE (3 min): join hotspot Vigil-Setup / vigil1234 and open 192.168.4.1%s\n", cam ? ", or show a Wi-Fi QR" : "");
  uint32_t t0 = millis(), retry = millis(); bool inv = false;
  while (millis() - t0 < 180000 || WiFi.softAPgetStationNum()) {
    if (millis() - t0 > 600000) break;
    digitalWrite(RED_PIN, (millis() / 1000) % 2);   // slow blink = waiting for you
    dns.processNextRequest(); web.handleClient();
    if (newS.length()) { delay(500); useNew(newS, newP); newS = ""; }
    if (!WiFi.softAPgetStationNum() && millis() - retry > 45000) {   // router may just be booting late
      if (trySaved(8000)) break;
      WiFi.disconnect(); retry = millis();
    }
    camera_fb_t *fb = cam ? esp_camera_fb_get() : nullptr;
    if (!fb) { delay(20); continue; }
    int w, h; uint8_t *g = quirc_begin(q, &w, &h);
    inv = !inv;                                      // every other frame: dark-mode QR
    if (fb->len >= (size_t)w * h * 2)
      for (int i = 0; i < w * h; i++) {
        uint16_t v = (fb->buf[2 * i] << 8) | fb->buf[2 * i + 1];
        uint8_t y = (v >> 3) & 0xFC; g[i] = inv ? 255 - y : y;
      }
    esp_camera_fb_return(fb); quirc_end(q);
    for (int i = 0; i < quirc_count(q); i++) {
      quirc_extract(q, i, code);
      quirc_decode_error_t e = quirc_decode(code, data);
      if (e) { quirc_flip(code); e = quirc_decode(code, data); }
      char s[33] = "", p[65] = "";
      if (e || !qrField((char *)data->payload, 'S', s, sizeof s) || !s[0]) continue;
      qrField((char *)data->payload, 'P', p, sizeof p);
      useNew(s, p);
    }
  }
  web.stop(); dns.stop(); WiFi.softAPdisconnect(true); WiFi.mode(WIFI_STA);
  if (cam) esp_camera_deinit();
  if (q) quirc_destroy(q);
  free(code); free(data);
  scanDone = true;
  vTaskDelete(nullptr);
}

static void wifiSetup(camera_config_t cam) {
  pinMode(RED_PIN, OUTPUT); digitalWrite(RED_PIN, LOW);   // solid red = connecting
  WiFi.mode(WIFI_STA);
  wifiFromSd();
  if (trySaved(12000)) { digitalWrite(RED_PIN, HIGH); blink(2, 150); return; }
  static camera_config_t c; c = cam;
  scanDone = false;
  if (xTaskCreatePinnedToCore(scanTask, "qr", 40960, &c, 1, nullptr, 1) == pdPASS)
    while (!scanDone) delay(100);
  digitalWrite(RED_PIN, HIGH);
  if (WiFi.status() != WL_CONNECTED) WiFi.begin(wSsid, wPass);
}
