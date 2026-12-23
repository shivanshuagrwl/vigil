/*
  Vigil - a small shop/home camera on an AI-Thinker ESP32-CAM.

  Live view, motion-marked recording to SD card, Wi-Fi setup from your phone,
  and an optional relay connection for viewing from outside your network.

  Board: "AI Thinker ESP32-CAM". Serial Monitor: 115200, line ending "Newline".
  Read README.md before flashing. Edit only the CONFIG block below.
*/
#include <WiFi.h>
#include <sys/time.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <time.h>
#include <vector>
#include <algorithm>
#include "esp_camera.h"
#include "img_converters.h"
#include "esp_log.h"
#include "SD_MMC.h"
#include "FS.h"
#include <NetworkClientSecure.h>
#include "esp_heap_caps.h"

// ================= CONFIG: EDIT THESE =================
#define WIFI_SSID     ""      // leave empty to choose Wi-Fi from your phone (setup mode)
#define WIFI_PASS     ""
#define WEB_USER      "admin"
#define WEB_PASS      "change-me"      // password for the local web page. Change it.
#define TZ_INFO       "UTC0"      // your time zone as a POSIX TZ string, e.g. "CET-1CEST,M3.5.0,M10.5.0/3"
// Relay (optional). RELAY_KEY must match the key your relay expects.
#define RELAY_HOST    "your-relay.example.workers.dev"      // only needed if you run your own relay
#define RELAY_KEY     "PUT_CAM_KEY_HERE"      // leave as is for local-only use

#define EXTMEM_LIMIT  512           // bytes. malloc() bigger than this uses PSRAM first. Set 0 to turn this off.
#define PROFILE       4             // 4 = FAST (240x176), 2 = SMOOTH (320x240), 1 = QUALITY (640x480)
#define LOCAL_WEB     1      // 1 = web page at http://<camera-ip>/ . Set 0 if you use a relay (saves RAM).
#define ENCODERS      1             // 1 or 2 JPEG encoder tasks. If it crashes or runs out of memory, set 1.

#if PROFILE == 1
  #define FRAME_SIZE  FRAMESIZE_VGA
  #define FRAME_W     640
  #define FRAME_H     480
  #define JPEG_Q      60            // 1-100, higher = better quality, bigger files
#elif PROFILE == 4
  #define FRAME_SIZE  FRAMESIZE_HQVGA  // 240x176: 45% fewer pixels than QVGA, so faster JPEG
  #define FRAME_W     240
  #define FRAME_H     176
  #define JPEG_Q      75
#elif PROFILE == 3
  #define FRAME_SIZE  FRAMESIZE_HVGA   // 480x320, middle ground. If camera init fails, use 1 or 2.
  #define FRAME_W     480
  #define FRAME_H     320
  #define JPEG_Q      70
#else
  #define FRAME_SIZE  FRAMESIZE_QVGA
  #define FRAME_W     320
  #define FRAME_H     240
  #define JPEG_Q      75
#endif

#define VIEW          5      // PROFILE 4, GC2145 only. 3 = narrow, 6 = widest (fewer fps)
#define SENSOR_PLL    0x82      // GC2145 sensor speed. 0x82 = driver default on ESP32. Higher is faster but can break frames.
int viewNow = VIEW, pllNow = SENSOR_PLL;   // can be changed from the Serial Monitor, see tuneFromSerial()
#define XCLK_HZ       16000000      // 16 MHz was the fastest clock with complete frames
#define CLIP_SECONDS  60
#define KEEP_FREE_PCT 7
#define PIR_PIN       13
#define PIR_WARMUP_MS 60000
#define MAX_JPEG      (160 * 1024)
#define MAX_FRAMES    2400
// ======================================================

// ---- types and globals (declared ONCE, before any function) ----
struct Frame { uint8_t *buf; uint32_t len; };
struct Job { camera_fb_t *fb; uint32_t seq; uint32_t ms; };
struct Ent { String name; uint32_t size; bool dir; };

WebServer server(80);
QueueHandle_t recQ, encQ;
SemaphoreHandle_t liveMtx;
uint8_t *liveBuf = nullptr, *tmpBuf = nullptr;
volatile uint32_t liveLen = 0, liveSeq = 0, nextOut = 0;
volatile uint32_t statDropped = 0, statWriteErr = 0, lastMotionMs = 0, avgJpegKB = 0;
volatile uint32_t statFrames = 0, statBytes = 0, lastWriteMs = 0;
volatile float grabFps = 0;
uint64_t cardBytes = 0, usedBytes = 0;
volatile bool sdOk = false;
volatile uint32_t liveMs = 0, msGrab = 0, msEnc = 0, msWrite = 0, openFails = 0;
uint32_t bootId = 0, lastStat = 0, lastFrames = 0, lastBytes = 0;

// ---- clip state (only touched by recTask) ----
File clipFile;
String clipPath;
volatile bool clipOpen = false;
bool clipMotion = false;
uint32_t nFrames = 0, moviBytes = 0, maxFrameLen = 0, clipStartMs = 0;
uint32_t idxOff[MAX_FRAMES], idxLen[MAX_FRAMES];

// ================= small helpers =================
static void put32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
static void put16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static void fcc(uint8_t *p, const char *s) { memcpy(p, s, 4); }
static bool timeValid() { return time(nullptr) > 1700000000; }

static String nowString() {
  if (!timeValid()) return "no-time";
  time_t n = time(nullptr); struct tm t; localtime_r(&n, &t);
  char b[24]; strftime(b, sizeof b, "%d-%b %H:%M:%S", &t);
  return String(b);
}

// ================= AVI (MJPEG) writer =================
static uint8_t aviHdr[224];
static void buildHeader(uint32_t frames, uint32_t usPer, uint32_t moviB, uint32_t fileSize, uint32_t maxFrame) {
  uint8_t *h = aviHdr; memset(h, 0, 224);
  fcc(h + 0, "RIFF"); put32(h + 4, fileSize - 8); fcc(h + 8, "AVI ");
  fcc(h + 12, "LIST"); put32(h + 16, 192); fcc(h + 20, "hdrl");
  fcc(h + 24, "avih"); put32(h + 28, 56);
  put32(h + 32, usPer); put32(h + 44, 0x10); put32(h + 48, frames); put32(h + 56, 1);
  put32(h + 60, maxFrame); put32(h + 64, FRAME_W); put32(h + 68, FRAME_H);
  fcc(h + 88, "LIST"); put32(h + 92, 116); fcc(h + 96, "strl");
  fcc(h + 100, "strh"); put32(h + 104, 56);
  fcc(h + 108, "vids"); fcc(h + 112, "MJPG");
  put32(h + 128, usPer); put32(h + 132, 1000000); put32(h + 140, frames);
  put32(h + 144, maxFrame); put32(h + 148, 0xFFFFFFFF);
  put16(h + 160, FRAME_W); put16(h + 162, FRAME_H);
  fcc(h + 164, "strf"); put32(h + 168, 40);
  put32(h + 172, 40); put32(h + 176, FRAME_W); put32(h + 180, FRAME_H);
  put16(h + 184, 1); put16(h + 186, 24); fcc(h + 188, "MJPG"); put32(h + 192, FRAME_W * FRAME_H * 3);
  fcc(h + 212, "LIST"); put32(h + 216, moviB + 4); fcc(h + 220, "movi");
}

// ================= SD helpers =================
static void listDir(const String &path, std::vector<Ent> &out) {
  File d = SD_MMC.open(path);
  if (!d) return;
  if (!d.isDirectory()) { d.close(); return; }
  for (File e = d.openNextFile(); e; e = d.openNextFile()) {
    String n = e.name(); int s = n.lastIndexOf('/'); if (s >= 0) n = n.substring(s + 1);
    out.push_back({n, (uint32_t)e.size(), e.isDirectory()});
    e.close();
  }
  d.close();
}
static bool byNameAsc(const Ent &a, const Ent &b) { return a.name < b.name; }
static bool byNameDesc(const Ent &a, const Ent &b) { return a.name > b.name; }

static void deleteTree(const String &path) {
  for (;;) {
    File d = SD_MMC.open(path);
    if (!d) return;
    std::vector<String> names; std::vector<bool> isDir;
    for (int i = 0; i < 40; i++) {
      File e = d.openNextFile(); if (!e) break;
      names.push_back(String(e.path())); isDir.push_back(e.isDirectory()); e.close();
    }
    d.close();
    if (names.empty()) return;
    int removed = 0;
    for (size_t i = 0; i < names.size(); i++) {
      if (isDir[i]) { deleteTree(names[i]); if (SD_MMC.rmdir(names[i])) removed++; }
      else if (SD_MMC.remove(names[i])) removed++;
    }
    if (!removed) return;   // nothing could be deleted, avoid endless loop
  }
}

static bool deleteOldest() {
  std::vector<Ent> days; listDir("/vigil", days);
  std::sort(days.begin(), days.end(), byNameAsc);
  for (auto &d : days) {
    if (!d.dir) continue;
    String dp = String("/vigil/") + d.name;
    std::vector<Ent> fl; listDir(dp, fl);
    std::sort(fl.begin(), fl.end(), byNameAsc);
    for (auto &f : fl) {
      if (f.dir) continue;
      String fp = dp + "/" + f.name;
      if (clipOpen && fp == clipPath) continue;
      if (SD_MMC.remove(fp)) {
        usedBytes = usedBytes > f.size ? usedBytes - f.size : 0;
        if (fl.size() == 1) SD_MMC.rmdir(dp);
        return true;
      }
    }
    if (fl.empty()) SD_MMC.rmdir(dp);
  }
  return false;
}

static void ensureSpace() {
  uint64_t limit = cardBytes / 100 * (100 - KEEP_FREE_PCT);
  int guard = 0;
  while (usedBytes > limit && guard++ < 30) {
    if (!deleteOldest()) { Serial.println("WARN: card is full of non-VIGIL data. Use WIPE at boot."); break; }
  }
}

// ================= clip open / write / close =================
static void makePath(String &dir, String &path) {
  if (timeValid()) {
    time_t n = time(nullptr); struct tm t; localtime_r(&n, &t);
    char d[12], f[12]; strftime(d, sizeof d, "%Y%m%d", &t); strftime(f, sizeof f, "%H%M%S", &t);
    dir = String("/vigil/") + d; path = dir + "/" + f + ".avi";
  } else {
    // no clock yet (e.g. router still booting after a power cut): unique name per boot so nothing gets overwritten
    char f[40]; snprintf(f, sizeof f, "%08lx_%06lu", (unsigned long)bootId, (unsigned long)(millis() / 1000));
    dir = "/vigil/notime"; path = dir + "/" + f + ".avi";
  }
}

static bool openClip() {
  if (!sdOk) return false;
  ensureSpace();
  String dir; makePath(dir, clipPath);
  SD_MMC.mkdir("/vigil"); SD_MMC.mkdir(dir);
  clipFile = SD_MMC.open(clipPath, FILE_WRITE);
  if (!clipFile) return false;
  uint8_t z[224] = {0}; clipFile.write(z, 224);
  nFrames = 0; moviBytes = 0; maxFrameLen = 0; clipMotion = false; clipStartMs = millis();
  clipOpen = true;
  return true;
}

static void closeClip() {
  if (!clipOpen) return;
  clipOpen = false;
  uint32_t n = nFrames;
  if (n == 0) { clipFile.close(); SD_MMC.remove(clipPath); return; }
  uint32_t durMs = millis() - clipStartMs; if (!durMs) durMs = 1;
  uint32_t usPer = (uint32_t)((uint64_t)durMs * 1000 / n);
  uint8_t h[8]; fcc(h, "idx1"); put32(h + 4, n * 16); clipFile.write(h, 8);
  static uint8_t ib[16 * 64];
  for (uint32_t i = 0; i < n;) {
    uint32_t m = n - i < 64 ? n - i : 64;
    for (uint32_t j = 0; j < m; j++) {
      uint8_t *e = ib + 16 * j;
      fcc(e, "00dc"); put32(e + 4, 0x10); put32(e + 8, idxOff[i + j]); put32(e + 12, idxLen[i + j]);
    }
    clipFile.write(ib, 16 * m); i += m;
  }
  uint32_t fileSize = 224 + moviBytes + 8 + 16 * n;
  buildHeader(n, usPer, moviBytes, fileSize, maxFrameLen);
  clipFile.seek(0); clipFile.write(aviHdr, 224);
  clipFile.close();
  usedBytes += fileSize;
  if (clipMotion) { String np = clipPath; np.replace(".avi", "_M.avi"); SD_MMC.rename(clipPath, np); }
}

static uint8_t *dmaBuf = nullptr;
static uint8_t *rdBuf = nullptr;             // separate 4 KB DMA buffer for playback reads (dmaBuf belongs to the recorder)            // 4 KB internal DMA-capable bounce buffer, allocated once at boot
static size_t sdPut(const uint8_t *p, size_t n) {
  size_t done = 0;
  while (done < n) {
    size_t c = n - done; if (c > 4096) c = 4096;
    memcpy(dmaBuf, p + done, c);
    size_t w = clipFile.write(dmaBuf, c);
    done += w;
    if (w != c) break;
  }
  return done;
}

static void writeFrame(const Frame &f) {
  uint8_t ch[8]; fcc(ch, "00dc"); put32(ch + 4, f.len);
  uint32_t pos = 224 + moviBytes;
  uint32_t w0 = millis();
  size_t w = sdPut(ch, 8);
  w += sdPut(f.buf, f.len);
  if (f.len & 1) { uint8_t z = 0; sdPut(&z, 1); }
  if (w != 8 + (size_t)f.len) statWriteErr++;
  idxOff[nFrames] = pos - 220; idxLen[nFrames] = f.len; nFrames++;
  moviBytes += 8 + f.len + (f.len & 1);
  if (f.len > maxFrameLen) maxFrameLen = f.len;
  lastWriteMs = millis();
  msWrite = (msWrite * 7 + (millis() - w0)) / 8;
}

// ================= tasks =================
// grabTask only takes raw frames from the camera and hands them to the encoder tasks.
void grabTask(void *) {
  int fails = 0; uint32_t seq = 0;
  for (;;) {
    uint32_t g0 = millis();
    camera_fb_t *fb = esp_camera_fb_get();
    msGrab = (msGrab * 7 + (millis() - g0)) / 8;
    if (!fb) {
      if (++fails >= 10) { Serial.println("camera not delivering frames, restarting"); delay(500); ESP.restart(); }
      vTaskDelay(50); continue;
    }
    fails = 0;
    Job j = {fb, seq, millis()};
    if (xQueueSend(encQ, &j, pdMS_TO_TICKS(2000)) != pdTRUE) { esp_camera_fb_return(fb); statDropped++; continue; }
    seq++;
  }
}

// encTask turns raw frames into JPEG. With 2 tasks the two CPU cores work in parallel.
// Frames are released in order (nextOut), so the video never jumps backwards.
static volatile bool encPause = false;
static volatile int encActive = ENCODERS;
static TaskHandle_t encH[2] = {nullptr, nullptr};

void encTask(void *arg) {
  Job j;
  const int idx = (int)(intptr_t)arg;
  for (;;) {
    if (idx >= encActive) { encH[idx] = nullptr; vTaskDelete(NULL); }
    while (encPause) vTaskDelay(pdMS_TO_TICKS(20));
    if (xQueueReceive(encQ, &j, portMAX_DELAY) != pdTRUE) continue;
    uint8_t *jpg = nullptr; size_t jl = 0;
    uint32_t e0 = millis();
    bool ok = frame2jpg(j.fb, JPEG_Q, &jpg, &jl);
    msEnc = (msEnc * 7 + (millis() - e0)) / 8;
    esp_camera_fb_return(j.fb);
    uint32_t w0 = millis();
    while (nextOut != j.seq && millis() - w0 < 3000) vTaskDelay(1);
    if (ok && jpg) {
      if (jl <= MAX_JPEG && xSemaphoreTake(liveMtx, 50) == pdTRUE) {
        memcpy(liveBuf, jpg, jl); liveLen = jl; liveMs = j.ms; liveSeq++;
        xSemaphoreGive(liveMtx);
      }
      Frame f = {jpg, (uint32_t)jl};
      if (xQueueSend(recQ, &f, 0) != pdTRUE) { free(jpg); statDropped++; }
      statFrames++; statBytes += jl;
    } else if (jpg) {
      free(jpg);
    }
    nextOut = j.seq + 1;
    vTaskDelay(2);   // lets the idle task run, otherwise the watchdog reboots the board
  }
}

static void startEnc(int i) {
  if (xTaskCreatePinnedToCore(encTask, "enc", 8192, (void *)(intptr_t)i, 0, &encH[i], i == 0 ? 1 : 0) != pdPASS) Serial.printf("JPEG encoder %d could not start (not enough RAM), will retry\n", i);
}

void recTask(void *) {
  Frame f; uint32_t lastErrLog = 0;
  for (;;) {
    if (xQueueReceive(recQ, &f, pdMS_TO_TICKS(1500)) != pdTRUE) {
      if (clipOpen && millis() - clipStartMs >= CLIP_SECONDS * 1000UL) closeClip();
      continue;
    }
    if (millis() > PIR_WARMUP_MS && digitalRead(PIR_PIN)) { clipMotion = true; lastMotionMs = millis(); }
    if (!clipOpen && !openClip()) {
      free(f.buf);
      if (sdOk && ++openFails >= 20) {      // SD went bad: unmount, loop() will mount it again
        Serial.println("SD keeps failing, remounting"); openFails = 0; sdOk = false; SD_MMC.end();
      }
      if (millis() - lastErrLog > 10000) { lastErrLog = millis(); Serial.println(sdOk ? "cannot open clip on SD (card full of other data? type WIPE at boot)" : "SD not mounted, live view only"); }
      continue;                              // no sleep here, so the queue never backs up
    }
    openFails = 0;
    writeFrame(f);
    free(f.buf);
    if (statWriteErr >= 5) { Serial.println("SD write errors, restarting"); closeClip(); delay(500); ESP.restart(); }
    if (millis() - clipStartMs >= CLIP_SECONDS * 1000UL || nFrames >= MAX_FRAMES) closeClip();
  }
}

// ================= web UI =================
const char INDEX_HTML[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>VIGIL</title>
<style>body{margin:0;background:#0e1014;color:#eee;font-family:system-ui,sans-serif}
header{padding:14px 16px;font-weight:600}canvas{width:100%;max-width:720px;display:block;margin:0 auto;border-radius:12px;background:#000}
.card{max-width:720px;margin:12px auto;padding:12px 16px;background:#191c23;border-radius:12px;font-size:14px;line-height:1.7}
a{color:#8aa4f0}</style></head><body><header>VIGIL &middot; live</header>
<canvas id="v" width="640" height="480"></canvas><div class="card" id="st">loading...</div>
<div class="card"><a href="/clips">Recordings</a> &middot; <a href="/snap" target="_blank">Snapshot</a></div>
<script>
const v=document.getElementById('v'),st=document.getElementById('st'),ctx=v.getContext('2d');
const DELAY=4000;            // show video 4 s behind live; raise to 8000 for an even steadier picture
let last='',q=[],t0=null,m0=0,cur=null;
async function poll(){
  try{const r=await fetch('/snap?s='+last,{cache:'no-store'});
    if(r.status===200){
      last=r.headers.get('X-Seq')||'';const ms=+r.headers.get('X-Ms');
      const b=await createImageBitmap(await r.blob());
      const now=performance.now();
      if(t0===null||t0+(ms-m0)<now){t0=now+DELAY;m0=ms;}
      q.push({b:b,at:t0+(ms-m0)});
      if(q.length>150)q.shift().b.close();
      setTimeout(poll,10);return;}
  }catch(e){}
  setTimeout(poll,60);
}
function draw(){
  const now=performance.now();
  if(!cur&&q.length)cur=q.shift();
  while(q.length&&q[0].at<=now){if(cur)cur.b.close();cur=q.shift();}
  if(cur){
    if(v.width!==cur.b.width){v.width=cur.b.width;v.height=cur.b.height;}
    ctx.globalAlpha=1;ctx.drawImage(cur.b,0,0);
    const nx=q[0];
    if(nx){const a=Math.min(1,Math.max(0,(now-cur.at)/(nx.at-cur.at)));ctx.globalAlpha=a;ctx.drawImage(nx.b,0,0);ctx.globalAlpha=1;}
  }
  requestAnimationFrame(draw);
}
async function u(){try{const j=await (await fetch('/status')).json();
st.innerHTML=j.time+' &middot; '+j.fps+' fps &middot; '+j.kb+' KB/frame<br>SD: '+j.usedMB+' / '+j.totalMB+' MB<br>Clip: '+j.clip+
'<br>Last motion: '+j.motion+' &middot; Wi-Fi '+j.rssi+' dBm &middot; dropped '+j.dropped}catch(e){}}
poll();draw();u();setInterval(u,3000);
</script></body></html>)HTML";

static bool auth() {
  if (!server.authenticate(WEB_USER, WEB_PASS)) { server.requestAuthentication(); return false; }
  return true;
}

static String statusJson() {
  String m = lastMotionMs ? String((millis() - lastMotionMs) / 1000) + " s ago" : "none";
  String s = "{\"type\":\"status\",\"time\":\"" + nowString() + "\",\"fps\":" + String(grabFps, 1) + ",\"kb\":" + String(avgJpegKB) +
             ",\"usedMB\":" + String((uint32_t)(usedBytes / 1048576ULL)) + ",\"totalMB\":" + String((uint32_t)(cardBytes / 1048576ULL)) +
             ",\"clip\":\"" + (clipOpen ? clipPath : String("-")) + "\",\"motion\":\"" + m + "\",\"rssi\":" + String(WiFi.RSSI()) +
             ",\"dropped\":" + String(statDropped) + "}";
  return s;
}
static void handleStatus() {
  if (!auth()) return;
  server.send(200, "application/json", statusJson());
}

// /snap          -> newest JPEG
// /snap?s=<seq>  -> 204 if there is no newer frame than <seq>, else the newest JPEG (header X-Seq)
static void handleSnap() {
  if (!auth()) return;
  if (!liveLen) { server.send(503, "text/plain", "no frame yet"); return; }
  String a = server.arg("s");
  if (a.length() && (uint32_t)a.toInt() == liveSeq) { server.send(204, "text/plain", ""); return; }
  uint32_t n = 0, sq = 0, ms = 0;
  if (xSemaphoreTake(liveMtx, 500) == pdTRUE) { n = liveLen; sq = liveSeq; ms = liveMs; memcpy(tmpBuf, liveBuf, n); xSemaphoreGive(liveMtx); }
  if (!n) { server.send(503, "text/plain", "busy"); return; }
  server.sendHeader("Cache-Control", "no-cache");
  server.sendHeader("X-Seq", String(sq));
  server.sendHeader("X-Ms", String(ms));
  server.sendHeader("Access-Control-Expose-Headers", "X-Seq, X-Ms");
  server.send_P(200, "image/jpeg", (const char *)tmpBuf, n);
}

// MJPEG stream (for VLC etc). The web page itself uses /snap, because this handler blocks the web server.
static void handleStream() {
  if (!auth()) return;
  WiFiClient c = server.client();
  c.print("HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\nCache-Control: no-cache\r\n\r\n");
  uint32_t last = 0;
  while (c.connected()) {
    if (liveSeq != last) {
      uint32_t n = 0;
      if (xSemaphoreTake(liveMtx, 200) == pdTRUE) { n = liveLen; last = liveSeq; memcpy(tmpBuf, liveBuf, n); xSemaphoreGive(liveMtx); }
      if (n) {
        c.printf("--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)n);
        c.write(tmpBuf, n); c.print("\r\n");
      }
    }
    delay(20);
  }
}

static void handleClips() {
  if (!auth()) return;
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html", "");
  server.sendContent("<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'><body style='background:#0e1014;color:#eee;font-family:system-ui;padding:16px'>"
                     "<a style='color:#8aa4f0' href='/'>&larr; live</a><h3>Recordings (newest first, _M = motion)</h3>");
  std::vector<Ent> days; listDir("/vigil", days);
  std::sort(days.begin(), days.end(), byNameDesc);
  int shown = 0;
  for (auto &d : days) {
    if (!d.dir || shown >= 300) continue;
    String dp = String("/vigil/") + d.name;
    std::vector<Ent> fl; listDir(dp, fl);
    std::sort(fl.begin(), fl.end(), byNameDesc);
    server.sendContent("<h4>" + d.name + "</h4>");
    String chunk;
    for (auto &f : fl) {
      if (f.dir || shown >= 300) continue;
      String fp = dp + "/" + f.name;
      bool m = f.name.indexOf("_M") >= 0;
      chunk += "<div><a style='color:" + String(m ? "#ffb74d" : "#8aa4f0") + "' href='/dl?f=" + fp + "'>" + f.name + "</a> " + String(f.size / 1024) + " KB" + (m ? " &#9679; motion" : "") + "</div>";
      shown++;
      if (chunk.length() > 1500) { server.sendContent(chunk); chunk = ""; }
    }
    server.sendContent(chunk);
  }
  if (!shown) server.sendContent("<p>No clips yet. The first clip appears after about a minute.</p>");
  server.sendContent("</body>");
  server.sendContent("");
}

static void handleDl() {
  if (!auth()) return;
  String f = server.arg("f");
  if (!f.startsWith("/vigil/") || f.indexOf("..") >= 0) { server.send(400, "text/plain", "bad path"); return; }
  if (clipOpen && f == clipPath) { server.send(409, "text/plain", "clip still recording"); return; }
  File file = SD_MMC.open(f);
  if (!file) { server.send(404, "text/plain", "not found"); return; }
  String name = f.substring(f.lastIndexOf('/') + 1);
  server.sendHeader("Content-Disposition", "attachment; filename=\"" + name + "\"");
  server.streamFile(file, "video/x-msvideo");
  file.close();
}

void webTask(void *) {
  for (;;) { server.handleClient(); vTaskDelay(2); }
}

static void maybeWipe() {
  Serial.println("\nType WIPE then Enter within 10 s to ERASE EVERYTHING on the SD card. Otherwise it starts normally.");
  uint32_t t = millis(); String s;
  while (millis() - t < 10000) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\n' || c == '\r') {
        s.trim();
        if (s == "WIPE") {
          Serial.println("Wiping card... this can take several minutes, do not unplug.");
          deleteTree("/");
          Serial.println("Wipe done.");
          return;
        }
        s = "";
      } else s += c;
    }
    delay(20);
  }
}

static bool sdInit(bool allowWipe) {
  const int freqs[] = {20000, 10000, 4000};   // kHz, fast first, then slower for flaky wiring/power
  bool ok = false;
  for (int f = 0; f < 3 && !ok; f++) for (int t = 0; t < 2 && !ok; t++) {
    ok = SD_MMC.begin("/sdcard", true, false, freqs[f]);
    if (ok) Serial.printf("SD mounted at %d kHz\n", freqs[f]);
    else { Serial.printf("SD mount failed at %d kHz, retrying\n", freqs[f]); SD_MMC.end(); delay(700); }
  }
  if (!ok) return false;
  pinMode(4, OUTPUT); digitalWrite(4, LOW);
  cardBytes = SD_MMC.cardSize();
  Serial.printf("SD ok: %llu MB\n", cardBytes / 1048576ULL);
  if (allowWipe) maybeWipe();
  Serial.println("Counting used space (a few seconds)...");
  usedBytes = SD_MMC.usedBytes();
  Serial.printf("Used: %llu MB, free: %llu MB\n", usedBytes / 1048576ULL, (cardBytes - usedBytes) / 1048576ULL);
  pinMode(PIR_PIN, INPUT);
  return true;
}

// ================= setup / loop =================
// ================= relay client (live from anywhere) =================
// ---- MINIWS BEGIN  (tiny RFC6455 client: handshake, masked frames out, text/ping/close in)
#ifndef WS_RAND
#define WS_RAND() esp_random()
#endif
template <class C> struct MiniWS {
  C *c = nullptr;
  uint8_t rx[520]; size_t rxLen = 0; uint32_t lastRx = 0;
  uint8_t sb[32 + 1100];

  bool readExact(uint8_t *b, size_t n, uint32_t tmo) {
    size_t got = 0; uint32_t t0 = millis();
    while (got < n) {
      if (c->available() > 0) {
        int r = c->read(b + got, n - got);
        if (r > 0) { got += r; t0 = millis(); continue; }
      } else if (!c->connected()) return false;
      if (millis() - t0 > tmo) return false;
      delay(1);
    }
    return true;
  }
  bool writeAll(const uint8_t *p, size_t n) {
    size_t s = 0; uint32_t t0 = millis();
    while (s < n) {
      size_t w = c->write(p + s, n - s);
      if (w > 0) { s += w; t0 = millis(); continue; }
      if (!c->connected() || millis() - t0 > 10000) return false;
      delay(2);
    }
    return true;
  }
  static void b64(const uint8_t *in, size_t n, char *out) {
    static const char T[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t o = 0;
    for (size_t i = 0; i < n; i += 3) {
      uint32_t v = in[i] << 16 | (i + 1 < n ? in[i + 1] << 8 : 0) | (i + 2 < n ? in[i + 2] : 0);
      out[o++] = T[v >> 18 & 63]; out[o++] = T[v >> 12 & 63];
      out[o++] = i + 1 < n ? T[v >> 6 & 63] : '='; out[o++] = i + 2 < n ? T[v & 63] : '=';
    }
    out[o] = 0;
  }
  bool handshake(const char *host, const char *path) {
    uint8_t k[16]; for (int i = 0; i < 16; i++) k[i] = WS_RAND() & 0xff;
    char kb[32]; b64(k, 16, kb);
    char req[512];
    int n = snprintf(req, sizeof req, "GET %s HTTP/1.1\r\nHost: %s\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n", path, host, kb);
    if (n <= 0 || !writeAll((const uint8_t *)req, n)) return false;
    char head[16] = {0}; size_t hl = 0; uint32_t tail = 0, t0 = millis(); bool done = false;
    while (!done && millis() - t0 < 8000) {
      if (c->available() > 0) {
        int ch = c->read(); if (ch < 0) continue;
        if (hl < sizeof(head) - 1) head[hl++] = ch;
        tail = (tail << 8) | (uint8_t)ch;
        if (tail == 0x0d0a0d0a) done = true;
      } else { if (!c->connected()) return false; delay(5); }
    }
    lastRx = millis();
    return done && memcmp(head, "HTTP/1.1 101", 12) == 0;
  }
  // payload must have at least 14 writable bytes in front of it. It is masked in place.
  bool sendFrame(uint8_t op, uint8_t *payload, size_t len) {
    uint32_t m = WS_RAND(); uint8_t mk[4]; memcpy(mk, &m, 4);
    for (size_t i = 0; i < len; i++) payload[i] ^= mk[i & 3];
    uint8_t *p = payload - 4; memcpy(p, mk, 4);
    size_t hl;
    if (len < 126) { p -= 2; p[0] = 0x80 | op; p[1] = 0x80 | len; hl = 6; }
    else if (len < 65536) { p -= 4; p[0] = 0x80 | op; p[1] = 0x80 | 126; p[2] = len >> 8; p[3] = len; hl = 8; }
    else { p -= 10; p[0] = 0x80 | op; p[1] = 0x80 | 127; p[2] = p[3] = p[4] = p[5] = 0; p[6] = len >> 24; p[7] = len >> 16; p[8] = len >> 8; p[9] = len; hl = 14; }
    return writeAll(p, hl + len);
  }
  bool sendSmall(uint8_t op, const uint8_t *d, size_t len) {
    if (len > 1100) len = 1100;
    memcpy(sb + 16, d, len);
    return sendFrame(op, sb + 16, len);
  }
  // 0 = nothing, 1 = text message in rx/rxLen, -1 = connection closed/broken
  int poll() {
    if (c->available() <= 0) return c->connected() ? 0 : -1;
    uint8_t h[2]; if (!readExact(h, 2, 3000)) return -1;
    uint8_t op = h[0] & 0x0f; bool masked = h[1] & 0x80; uint32_t len = h[1] & 0x7f;
    if (len == 126) { uint8_t e[2]; if (!readExact(e, 2, 3000)) return -1; len = e[0] << 8 | e[1]; }
    else if (len == 127) { uint8_t e[8]; if (!readExact(e, 8, 3000)) return -1; len = (uint32_t)e[4] << 24 | e[5] << 16 | e[6] << 8 | e[7]; }
    uint8_t mk[4] = {0, 0, 0, 0}; if (masked && !readExact(mk, 4, 3000)) return -1;
    size_t keep = len < 512 ? len : 512;
    if (keep && !readExact(rx, keep, 3000)) return -1;
    for (size_t i = len - keep; i > 0;) { uint8_t t[64]; size_t n = i < 64 ? i : 64; if (!readExact(t, n, 3000)) return -1; i -= n; }
    if (masked) for (size_t i = 0; i < keep; i++) rx[i] ^= mk[i & 3];
    lastRx = millis();
    if (op == 0x8) return -1;
    if (op == 0x9) { return sendSmall(0xA, rx, keep > 125 ? 125 : keep) ? 0 : -1; }
    if (op == 0x1) { rxLen = keep; rx[keep] = 0; return 1; }
    return 0;
  }
};
// ---- MINIWS END

// ---- HIST BEGIN  (history helpers: command parsing, clip names, AVI reader)
static bool digitsOnly(const char *s) { if (!*s) return false; for (; *s; s++) if (*s < '0' || *s > '9') return false; return true; }
// copies the string value of "key":"value" from a flat JSON text. false if missing or too long.
static bool jget(const char *m, const char *key, char *out, size_t cap) {
  char pat[24]; snprintf(pat, sizeof pat, "\"%s\":\"", key);
  const char *p = strstr(m, pat); if (!p) return false;
  p += strlen(pat); size_t n = 0;
  while (*p && *p != '"') { if (n + 1 >= cap) return false; out[n++] = *p++; }
  out[n] = 0; return *p == '"';
}
static int jgetInt(const char *m, const char *key, int def) {
  char pat[24]; snprintf(pat, sizeof pat, "\"%s\":", key);
  const char *p = strstr(m, pat); if (!p) return def;
  p += strlen(pat); int v = 0; bool any = false;
  while (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); p++; any = true; }
  return any ? v : def;
}
// "145128" or "145128_M"
static bool validClip(const char *c) {
  size_t n = strlen(c);
  if (n != 6 && n != 8) return false;
  for (int i = 0; i < 6; i++) if (c[i] < '0' || c[i] > '9') return false;
  return n == 6 || (c[6] == '_' && c[7] == 'M');
}
// file name "145128.avi" / "145128_M.avi" -> "145128" / "145128_M"
static bool clipStem(const char *name, char *out, size_t cap) {
  size_t n = strlen(name);
  if (n < 10 || strcmp(name + n - 4, ".avi") != 0) return false;
  char stem[16]; size_t sl = n - 4; if (sl >= sizeof stem) return false;
  memcpy(stem, name, sl); stem[sl] = 0;
  if (!validClip(stem) || sl + 1 > cap) return false;
  memcpy(out, stem, sl + 1); return true;
}
static uint32_t rd32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

// Reads our MJPEG AVI clips frame by frame. F needs: read(uint8_t*,size_t), seek(uint32_t), operator bool.
template <class F> struct AviPlay {
  F f; uint8_t *dma = nullptr; size_t dmaSz = 4096; uint32_t intervalMs = 120;
  bool readN(uint8_t *dst, size_t n) {
    while (n) {
      size_t c = n > dmaSz ? dmaSz : n;
      if (f.read(dma, c) != c) return false;
      memcpy(dst, dma, c); dst += c; n -= c;
    }
    return true;
  }
  void begin() {
    uint8_t h[4]; intervalMs = 120;   // unfinished clip (power cut): assume about 8 fps
    if (f.seek(32) && readN(h, 4)) { uint32_t ms = rd32(h) / 1000; if (ms >= 20 && ms <= 5000) intervalMs = ms; }
    f.seek(224);
  }
  // jumps over n frames without reading the pictures
  void skip(uint32_t n) {
    uint8_t h[8];
    while (n--) {
      size_t at = f.position();
      if (!readN(h, 8) || memcmp(h, "00dc", 4) != 0) { f.seek(at); return; }
      uint32_t len = rd32(h + 4);
      f.seek(at + 8 + len + (len & 1));
    }
  }
  // writes the next JPEG to dst, returns its length, 0 = end of clip / broken
  uint32_t next(uint8_t *dst, uint32_t maxLen) {
    uint8_t h[8];
    if (!readN(h, 8) || memcmp(h, "00dc", 4) != 0) return 0;
    uint32_t len = rd32(h + 4);
    if (!len || len > maxLen || !readN(dst, len)) return 0;
    if (len & 1) { uint8_t pad; readN(&pad, 1); }
    return len;
  }
};
// ---- HIST END


static NetworkClientSecure wsTls;
static MiniWS<NetworkClientSecure> ws;
static volatile bool relayUp = false, relayLive = false;
static volatile uint32_t relaySent = 0, relayFail = 0;
static uint8_t *relayBuf = nullptr;   // frame buffer, payload starts at +32 (room for the WebSocket header in front)

// ---- playback state (all used from relayTask only)
static volatile bool playing = false;
static AviPlay<File> av;
static uint32_t playNextAt = 0, playMs = 0, playStepMs = 250;
static char playDay[12] = "", playClip[16] = "";

static void relayClose(const char *why) {
  if (playing) { if (av.f) av.f.close(); playing = false; }
  wsTls.stop(); relayUp = false; relayLive = false;
  Serial.printf("Relay closed: %s (will retry)\n", why);
}
static volatile int relayLastErr = 0;
static volatile bool relayMemFail = false;
static bool relayOpen(bool starved) {
  if (starved) {
    Serial.println("Relay: low RAM, stopping the JPEG encoders for a few seconds to make the secure connection");
    encPause = true; vTaskDelay(pdMS_TO_TICKS(900));        // let a running encode finish
    for (int i = 0; i < 2; i++) if (encH[i]) { vTaskDelete(encH[i]); encH[i] = nullptr; }
  }
  wsTls.stop(); wsTls.setTimeout(starved ? 8 : 10); wsTls.useBuiltinCACertBundle();
  Serial.printf("Relay: connecting to %s ... (free heap %u, largest block %u)\n", RELAY_HOST, (unsigned)ESP.getFreeHeap(),
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  bool ok = false; relayLastErr = 0; relayMemFail = false;
  if (!wsTls.connect(RELAY_HOST, 443)) {
    char eb[100] = {0}; int ec = wsTls.lastError(eb, sizeof eb); relayLastErr = ec;
    relayMemFail = (strstr(eb, "llocation") != nullptr);
    Serial.printf("Relay: TLS connect failed. error %d: %s (free heap %u)\n", ec, eb, (unsigned)ESP.getFreeHeap());
  } else {
    ws.c = &wsTls;
    char path[160]; snprintf(path, sizeof path, "/ws/cam?key=%s", RELAY_KEY);
    if (!ws.handshake(RELAY_HOST, path)) { Serial.println("Relay: handshake rejected (check CAM_KEY)"); wsTls.stop(); }
    else { relayUp = true; relayLive = false; ok = true; Serial.printf("Relay connected (free heap %u)\n", (unsigned)ESP.getFreeHeap()); }
  }
  if (starved) { for (int i = 0; i < encActive; i++) startEnc(i); encPause = false; }
  return ok;
}

static void sendJson(const char *s) { ws.sendSmall(0x1, (const uint8_t *)s, strlen(s)); }

static void playEnd(const char *why, bool notify) {
  if (av.f) av.f.close();
  playing = false;
  if (!notify) return;
  char b[160]; snprintf(b, sizeof b, "{\"type\":\"play\",\"state\":\"%s\",\"day\":\"%s\",\"clip\":\"%s\"}", why, playDay, playClip);
  sendJson(b);
}

// one frame of the clip being played. false = clip finished (or unreadable)
static bool playStep() {
  uint32_t len = av.next(relayBuf + 32 + 4, MAX_JPEG - 8);
  if (!len) return false;
  put32(relayBuf + 32, playMs);
  if (!ws.sendFrame(0x2, relayBuf + 32, len + 4)) { relayFail++; relayClose("send failed"); return true; }
  playMs += playStepMs; playNextAt += playStepMs;
  if ((int32_t)(millis() - playNextAt) > 500) playNextAt = millis();   // do not burst after a stall
  return true;
}

// commands from the app: days / clips / play / stop
static void relayCmd(const char *cmd, const char *m) {
  char day[12] = {0}, clip[16] = {0};
  bool hasDay = jget(m, "day", day, sizeof day) && strlen(day) == 8 && digitsOnly(day);
  char *o = (char *)relayBuf + 32;

  if (!strcmp(cmd, "days")) {
    size_t n = snprintf(o, 64, "{\"type\":\"days\",\"days\":\"");
    File d = SD_MMC.open("/vigil");
    if (d && d.isDirectory()) {
      for (File e = d.openNextFile(); e && n < 4000; e = d.openNextFile()) {
        const char *nm = e.name();
        if (e.isDirectory() && strlen(nm) == 8 && digitsOnly(nm)) n += snprintf(o + n, 16, "%s,", nm);
      }
    }
    if (d) d.close();
    o[n++] = '"'; o[n++] = '}';
    ws.sendFrame(0x1, (uint8_t *)o, n);
  }
  else if (!strcmp(cmd, "clips") && hasDay) {
    const size_t cap = MAX_JPEG - 128;
    char act[16] = {0};
    if (clipOpen) {
      String pre = String("/vigil/") + day + "/";
      if (clipPath.startsWith(pre)) { String nm = clipPath.substring(pre.length()); nm.replace(".avi", ""); strncpy(act, nm.c_str(), sizeof act - 1); }
    }
    size_t n = snprintf(o, 200, "{\"type\":\"clips\",\"day\":\"%s\",\"active\":\"%s\",\"list\":\"", day, act);
    char path[24]; snprintf(path, sizeof path, "/vigil/%s", day);
    File d = SD_MMC.open(path);
    if (d && d.isDirectory()) {
      bool isDir;   // names only: much faster than opening every file
      for (String p = d.getNextFileName(&isDir); p.length() && n < cap; p = d.getNextFileName(&isDir)) {
        String base = p.substring(p.lastIndexOf('/') + 1);
        char stem[16]; if (clipStem(base.c_str(), stem, sizeof stem)) n += snprintf(o + n, 16, "%s,", stem);
      }
    }
    if (d) d.close();
    o[n++] = '"'; o[n++] = '}';
    ws.sendFrame(0x1, (uint8_t *)o, n);
  }
  else if (!strcmp(cmd, "play") && hasDay && jget(m, "clip", clip, sizeof clip) && validClip(clip)) {
    if (playing) playEnd("", false);
    int sp = jgetInt(m, "speed", 1); if (sp != 2 && sp != 4 && sp != 8) sp = 1;
    strncpy(playDay, day, sizeof playDay - 1); strncpy(playClip, clip, sizeof playClip - 1);
    char path[48]; snprintf(path, sizeof path, "/vigil/%s/%s.avi", day, clip);
    if (clipOpen && clipPath == path) { playEnd("busy", true); return; }
    av.f = SD_MMC.open(path, FILE_READ);
    if (!av.f) { playEnd("error", true); return; }
    av.dma = rdBuf; av.dmaSz = 4096; av.begin();
    int at = jgetInt(m, "at", 0); if (at > 59) at = 59;
    av.skip((uint32_t)at * 1000 / av.intervalMs);   // start where the timeline was left
    playStepMs = av.intervalMs / sp; if (playStepMs < 1) playStepMs = 1;
    playMs = 0; playNextAt = millis(); playing = true;
    char b[200]; snprintf(b, sizeof b, "{\"type\":\"play\",\"state\":\"start\",\"day\":\"%s\",\"clip\":\"%s\",\"ms\":%u,\"speed\":%d}", day, clip, (unsigned)av.intervalMs, sp);
    sendJson(b);
    Serial.printf("Playing %s (%u ms/frame, %dx)\n", path, (unsigned)av.intervalMs, sp);
  }
  else if (!strcmp(cmd, "stop")) { bool was = playing; playEnd("stop", false); char b[100]; snprintf(b, sizeof b, "{\"type\":\"play\",\"state\":\"stop\"}"); sendJson(b); (void)was; }
}

static bool relaySlow = false;   // nobody watching: 2 frames/s, only for cloud history
static uint32_t lastSlow = 0;

static void wifiFromApp(const char *m);   // in wifi_qr.h
static void nextSaved();

// Some routers block time servers (NTP, UDP 123). Ordinary web replies carry the date, so read it from there.
static void timeFromWeb() {
  static uint32_t last = 0;
  if (timeValid() || (last && millis() - last < 15000)) return;
  last = millis();
  WiFiClient c;
  if (!c.connect(RELAY_HOST, 80)) { Serial.println("Time: no NTP and cannot reach the server, check the router's internet"); return; }
  c.printf("HEAD / HTTP/1.1\r\nHost: %s\r\nConnection: close\r\n\r\n", RELAY_HOST);
  c.setTimeout(3000);
  for (int i = 0; i < 30 && (c.connected() || c.available()); i++) {
    String h = c.readStringUntil('\n');
    char mon[4] = ""; int d, y, hh, mm, ss;
    if (!h.substring(0, 5).equalsIgnoreCase("date:") || sscanf(h.c_str() + 5, " %*3s, %d %3s %d %d:%d:%d", &d, mon, &y, &hh, &mm, &ss) != 6) continue;
    const char *at = strstr("JanFebMarAprMayJunJulAugSepOctNovDec", mon);
    if (!at) break;
    int m = (at - "JanFebMarAprMayJunJulAugSepOctNovDec") / 3 + 1;
    // days since 1970-01-01 (the header is in UTC)
    int yy = y - (m <= 2), era = yy / 400, yoe = yy - era * 400, doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    long days = era * 146097L + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719468;
    struct timeval tv = { (time_t)(days * 86400 + hh * 3600 + mm * 60 + ss), 0 };
    settimeofday(&tv, nullptr);
    Serial.println("Time: set from the web");
    break;
  }
  c.stop();
}

void relayTask(void *) {
  uint32_t lastSeq = 0, lastStatus = 0, lastNote = 0, lastPing = 0, nextTry = 0, noStarveUntil = 0, lastEncCheck = 0; bool preferStarved = true;
  for (;;) {
    if (!relayUp) {
      if (WiFi.status() == WL_CONNECTED) timeFromWeb();
      if (WiFi.status() == WL_CONNECTED && time(nullptr) > 1700000000 && (int32_t)(millis() - nextTry) >= 0) {
        bool ok = false;
        if (!preferStarved) { ok = relayOpen(false); if (!ok && relayMemFail) { preferStarved = true; Serial.println("Relay: not enough RAM with the encoders running, will connect with them stopped"); } }
        if (!ok && preferStarved && (int32_t)(millis() - noStarveUntil) >= 0) {
          ok = relayOpen(true);                       // recording pauses for a few seconds here, only when (re)connecting
          if (!ok) noStarveUntil = millis() + (relayMemFail ? 600000 : 60000);   // do not keep interrupting recording
        }
        if (ok) { lastStatus = 0; lastPing = millis(); }
        else nextTry = millis() + 15000;
      } else vTaskDelay(pdMS_TO_TICKS(500));
    } else {
      int r;
      for (int k = 0; k < 8 && (r = ws.poll()) == 1; k++) {
        const char *m = (const char *)ws.rx;
        char cmdName[12];
        if (strstr(m, "\"cmd\":\"wifi\"")) { wifiFromApp(m); continue; }
        if (jget(m, "cmd", cmdName, sizeof cmdName) && strcmp(cmdName, "live") != 0) { relayCmd(cmdName, m); continue; }
        relaySlow = strstr(m, "\"slow\":true") != nullptr;
        if (strstr(m, "\"on\":true")) { if (!relayLive) Serial.println("Relay: sending frames"); relayLive = true; }
        else if (strstr(m, "\"on\":false")) { if (relayLive) Serial.println("Relay: nobody watching, upload paused"); relayLive = false; }
      }
      if (r < 0) { relayClose("connection lost"); nextTry = millis() + 3000; continue; }
      if (millis() - ws.lastRx > 90000) { relayClose("no answer from server"); nextTry = millis() + 3000; continue; }

      bool sentSomething = false;
      if (relayLive && !playing && liveSeq != lastSeq && (!relaySlow || millis() - lastSlow >= 500)) {
        lastSlow = millis();
        uint32_t n = 0, sq = 0, ms = 0;
        if (xSemaphoreTake(liveMtx, 200) == pdTRUE) { n = liveLen; sq = liveSeq; ms = liveMs; if (n) memcpy(relayBuf + 32 + 4, liveBuf, n); xSemaphoreGive(liveMtx); }
        if (n) {
          put32(relayBuf + 32, ms); lastSeq = sq;
          if (ws.sendFrame(0x2, relayBuf + 32, n + 4)) { relaySent++; sentSomething = true; }
          else { relayFail++; relayClose("send failed"); nextTry = millis() + 3000; continue; }
        }
      }
      if (relayUp && playing && (int32_t)(millis() - playNextAt) >= 0) {
        if (!playStep()) playEnd("end", true);
        sentSomething = true;
      }
      if (relayUp && millis() - lastStatus > 10000) {
        lastStatus = millis(); String j = statusJson();
        if (!ws.sendSmall(0x1, (const uint8_t *)j.c_str(), j.length())) { relayClose("status send failed"); nextTry = millis() + 3000; continue; }
      }
      if (relayUp && millis() - lastPing > 20000) {
        lastPing = millis();
        if (!ws.sendSmall(0x9, (const uint8_t *)"v", 1)) { relayClose("ping failed"); nextTry = millis() + 3000; continue; }
      }
      if (!sentSomething) vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (millis() - lastEncCheck > 20000) {
      lastEncCheck = millis();
      if (!encPause) for (int i = 0; i < encActive; i++) if (!encH[i]) startEnc(i);
    }
    if (millis() - lastNote > 30000) { lastNote = millis(); Serial.printf("Relay: up=%d live=%d sent=%u failed=%u heap=%u\n", (int)relayUp, (int)relayLive, (unsigned)relaySent, (unsigned)relayFail, (unsigned)ESP.getFreeHeap()); }
    vTaskDelay(1);
  }
}

// Card talks fine but its file system is unreadable (corrupted). Format only if YOU confirm over Serial.
static bool offerFormat() {
  Serial.println("\nSD file system is unreadable. Type FORMAT then Enter within 20 s to ERASE and format the card as FAT32.");
  Serial.println("Otherwise nothing is touched (so a power cut in the field can never wipe your footage).");
  uint32_t t = millis(); String s;
  while (millis() - t < 20000) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\n' || c == '\r') {
        s.trim();
        if (s == "FORMAT") {
          Serial.println("Formatting... can take 1-3 minutes, do not unplug.");
          SD_MMC.end();
          bool ok = SD_MMC.begin("/sdcard", true, true, 20000);
          SD_MMC.end();
          Serial.println(ok ? "Format done." : "Format FAILED.");
          return ok;
        }
        s = "";
      } else s += c;
    }
    delay(20);
  }
  return false;
}

#include "wifi_qr.h"

// The stock GC2145 driver reads only the middle 720x528 of the 1600x1200 sensor for 240x176. Read a bigger area and shrink it more.
static void widenView() {
#if PROFILE == 4
  sensor_t *s = esp_camera_sensor_get();
  if (!s || s->id.PID != GC2145_PID) { Serial.println("View: not a GC2145, left as it is"); return; }
  int w = FRAME_W * viewNow, h = FRAME_H * viewNow, row = (1200 - h) / 2, col = (1600 - w) / 2;
  const int r[][2] = {
    {0xfe, 0}, {0x90, 1},
    {0x09, row >> 8}, {0x0a, row & 255}, {0x0b, col >> 8}, {0x0c, col & 255},
    {0x0d, (h + 8) >> 8}, {0x0e, (h + 8) & 255}, {0x0f, (w + 16) >> 8}, {0x10, (w + 16) & 255},
    {0x99, viewNow * 0x11}, {0x9b, 0}, {0x9c, 0}, {0x9d, 0}, {0x9e, 0}, {0x9f, 0}, {0xa0, 0}, {0xa1, 0}, {0xa2, 0},
    {0x95, 0}, {0x96, FRAME_H}, {0x97, 0}, {0x98, FRAME_W}
  };
  for (auto &x : r) s->set_reg(s, x[0], 0xff, x[1]);
  s->set_reg(s, 0xf8, 0xff, pllNow);
  Serial.printf("View %d: reading %dx%d, sensor speed 0x%02x\n", viewNow, w, h, pllNow);
#endif
}

// Serial Monitor: type v3..v6 (view) or p82..p87 (sensor speed), then Enter. Not saved after a restart.
static void tuneFromSerial() {
  if (!Serial.available()) return;
  String t = Serial.readStringUntil('\n'); t.trim();
  if (t.length() < 2) return;
  int n = strtol(t.c_str() + 1, nullptr, t[0] == 'p' ? 16 : 10);
  if (t[0] == 'v' && n >= 3 && n <= 6) viewNow = n;
  else if (t[0] == 'p' && n >= 0x82 && n <= 0x87) pllNow = n;
  else return;
  widenView();
}

void setup() {
  Serial.begin(115200);
  delay(2000);
  esp_log_level_set("*", ESP_LOG_ERROR);
  bootId = esp_random();
  if (EXTMEM_LIMIT > 0) heap_caps_malloc_extmem_enable(EXTMEM_LIMIT);
  dmaBuf = (uint8_t *)heap_caps_malloc(4096, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  rdBuf = (uint8_t *)heap_caps_malloc(4096, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!dmaBuf || !rdBuf) { Serial.println("DMA buffer alloc failed"); delay(5000); ESP.restart(); }
  Serial.printf("\n##### VIGIL ##### reset reason %d, profile %d, encoders %d\n", (int)esp_reset_reason(), PROFILE, ENCODERS);

  pinMode(PIR_PIN, INPUT);   // after SD mount, because GPIO 13 is also an SD data pin

  WiFi.mode(WIFI_STA); WiFi.setSleep(false); WiFi.setAutoReconnect(true);
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = 5; c.pin_d1 = 18; c.pin_d2 = 19; c.pin_d3 = 21; c.pin_d4 = 36; c.pin_d5 = 39; c.pin_d6 = 34; c.pin_d7 = 35;
  c.pin_xclk = 0; c.pin_pclk = 22; c.pin_vsync = 25; c.pin_href = 23;
  c.pin_sccb_sda = 26; c.pin_sccb_scl = 27; c.pin_pwdn = 32; c.pin_reset = -1;
  c.xclk_freq_hz = XCLK_HZ; c.pixel_format = PIXFORMAT_RGB565; c.frame_size = FRAME_SIZE;
  c.jpeg_quality = 12; c.fb_count = ENCODERS + 2; c.fb_location = CAMERA_FB_IN_PSRAM; c.grab_mode = CAMERA_GRAB_LATEST;
  wifiSetup(c);
  configTzTime(TZ_INFO, "pool.ntp.org", "time.google.com");
  if (!strstr(RELAY_KEY, "PUT_CAM")) {
    // Make the secure connection NOW, while almost all RAM is still free (TLS needs ~45 KB in one go).
    // The camera and the other tasks start afterwards. Waits at most 15 s for Wi-Fi + time, then carries on without it.
    uint32_t tw = millis();
    while ((WiFi.status() != WL_CONNECTED || time(nullptr) < 1700000000) && millis() - tw < 15000) delay(100);
    if (WiFi.status() == WL_CONNECTED && time(nullptr) > 1700000000) relayOpen(false);
  }
  if (esp_camera_init(&c) != ESP_OK) { Serial.println("Camera init FAILED (if ENCODERS is 2, try 1), restarting in 10 s"); delay(10000); ESP.restart(); }
  widenView();

  liveBuf = (uint8_t *)ps_malloc(MAX_JPEG); tmpBuf = (uint8_t *)ps_malloc(MAX_JPEG);
  liveMtx = xSemaphoreCreateMutex(); recQ = xQueueCreate(6, sizeof(Frame)); encQ = xQueueCreate(1, sizeof(Job));
  if (!liveBuf || !tmpBuf) { Serial.println("PSRAM alloc failed"); delay(5000); ESP.restart(); }

#if LOCAL_WEB
  server.on("/", []() { if (!auth()) return; server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/status", handleStatus); server.on("/snap", handleSnap); server.on("/stream", handleStream);
  server.on("/clips", handleClips); server.on("/dl", handleDl);
  server.begin();
#endif

  lastWriteMs = millis();
  xTaskCreatePinnedToCore(grabTask, "grab", 4096, nullptr, 2, nullptr, 1);
  for (int i = 0; i < ENCODERS; i++) startEnc(i);
  xTaskCreatePinnedToCore(recTask, "rec", 8192, nullptr, 2, nullptr, 0);
#if LOCAL_WEB
  xTaskCreatePinnedToCore(webTask, "web", 8192, nullptr, 0, nullptr, 0);
#endif
  relayBuf = (uint8_t *)ps_malloc(MAX_JPEG + 64);
  if (relayBuf && !strstr(RELAY_KEY, "PUT_CAM")) xTaskCreatePinnedToCore(relayTask, "relay", 10240, nullptr, 0, nullptr, 0);
  else Serial.println("Relay not configured (edit RELAY_KEY). Local live view only.");
  lastStat = millis();
  Serial.println("Running. Live view is up (open the IP shown below once Wi-Fi connects).");
  sdOk = sdInit(true);
  if (!sdOk && offerFormat()) sdOk = sdInit(false);
  if (!sdOk) Serial.println("SD mount FAILED. Live view only, will keep retrying every 30 s.");
}

// wireless upload from the Arduino IDE (same Wi-Fi). Password = your RELAY_KEY.
static volatile bool otaBusy = false;
static void otaLoop() {
  if (strstr(RELAY_KEY, "PUT_CAM")) return;   // no wireless upload with the public placeholder password
  static bool ready = false;
  if (!ready && WiFi.status() == WL_CONNECTED) {
    ArduinoOTA.setHostname("vigil-cam");
    ArduinoOTA.setPassword(RELAY_KEY);
    ArduinoOTA.onStart([]() { otaBusy = true; Serial.println("OTA: receiving new firmware"); });
    ArduinoOTA.onError([](ota_error_t e) { otaBusy = false; Serial.printf("OTA failed %d\n", (int)e); });
    ArduinoOTA.begin(); ready = true;
  }
  if (ready) ArduinoOTA.handle();
}

// restarts the board by itself when it is stuck, so nobody has to press RST
static void guardTask(void *) {
  uint32_t frame = 0, frameAt = millis(), sent = 0, sentAt = millis();
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(2000));
    if (otaBusy) { frameAt = sentAt = millis(); continue; }
    if (liveSeq != frame) { frame = liveSeq; frameAt = millis(); }
    // only after the relay has worked once since boot, so an internet outage cannot cause a restart loop
    if (relaySent != sent || playing || WiFi.status() != WL_CONNECTED) { sent = relaySent; sentAt = millis(); }   // history playback is not a stall
    if (millis() - frameAt > 40000) { Serial.println("GUARD: camera stopped giving frames, restarting"); delay(200); ESP.restart(); }
    if (sent > 0 && millis() - sentAt > 180000) { Serial.println("GUARD: nothing uploaded for 3 min, restarting"); delay(200); ESP.restart(); }
  }
}

// Self-repair for someone who cannot use a computer. NOINIT memory survives ESP.restart().
RTC_NOINIT_ATTR static uint32_t wifiOnce, relayOnce;
#define ONCE 0x56494731u
static void selfHeal() {
  static uint32_t wifiOk = millis(), relayOk = millis();   // start counting when loop() starts
  if (WiFi.status() == WL_CONNECTED) { wifiOk = millis(); wifiOnce = 0; } else relayOk = millis();
  if (relayUp) { relayOk = millis(); relayOnce = 0; }
  // Wi-Fi gone for 3 min: restart once, which opens the Vigil-Setup hotspot
  if (millis() - wifiOk > 180000 && wifiOnce != ONCE) { wifiOnce = ONCE; Serial.println("HEAL: no Wi-Fi, restarting into setup mode"); delay(300); ESP.restart(); }
  // Wi-Fi fine but no cloud for 10 min: restart once
  if (millis() - relayOk > 600000 && relayOnce != ONCE && !strstr(RELAY_KEY, "PUT_CAM")) { relayOnce = ONCE; Serial.println("HEAL: no cloud link, restarting"); delay(300); ESP.restart(); }
}

void loop() {
  tuneFromSerial();
  static bool guarded = false;
  if (!otaBusy) selfHeal();
  otaLoop();
  if (!guarded) { guarded = xTaskCreatePinnedToCore(guardTask, "guard", 3072, nullptr, 3, nullptr, 1) == pdPASS; }
  static uint32_t lastChk = 0, lastLog = 0, offlineSince = 0; static bool ipShown = false;

  // fps / size stats every 5 s
  if (millis() - lastStat >= 5000) {
    uint32_t dt = millis() - lastStat, fr = statFrames, by = statBytes;
    uint32_t df = fr - lastFrames;
    grabFps = df * 1000.0f / dt;
    avgJpegKB = df ? (by - lastBytes) / df / 1024 : 0;
    lastFrames = fr; lastBytes = by; lastStat = millis();
  }

  // SD not mounted (power cut, loose card): try again every 30 s
  static uint32_t lastSd = 0;
  if (!sdOk && millis() - lastSd > 30000) {
    lastSd = millis();
    if (sdInit(false)) { sdOk = true; Serial.println("SD recovered, recording resumes"); }
  }

  // Wi-Fi + watchdogs every 10 s
  if (millis() - lastChk > 10000) {
    lastChk = millis();
    if (WiFi.status() != WL_CONNECTED) {
      if (!offlineSince) offlineSince = millis();
      WiFi.reconnect(); ipShown = false;
      if (millis() - offlineSince > 60000) { nextSaved(); WiFi.disconnect(); WiFi.begin(wSsid, wPass); offlineSince = millis(); }   // moves on to the next saved network
    } else {
      offlineSince = 0;
      if (!ipShown) { ipShown = true; Serial.printf("Wi-Fi ok. http://%s/\n", WiFi.localIP().toString().c_str()); }
    }
    if (sdOk && millis() > 180000 && millis() - lastWriteMs > 120000) {
      Serial.println("nothing saved to SD for 2 min, restarting"); delay(300); ESP.restart();
    }
    if (ESP.getFreeHeap() < 12000) {
      Serial.println("heap almost empty, restarting"); delay(300); ESP.restart();
    }
  }

  if (millis() - lastLog > 10000) {
    lastLog = millis();
    Serial.printf("[%s] %.1f fps, %u KB/frame, grab %u ms, jpeg %u ms, sdwrite %u ms, clip=%s, used %llu/%llu MB, dropped %u, heap %u, psram %u\n",
      nowString().c_str(), (float)grabFps, (unsigned)avgJpegKB, (unsigned)msGrab, (unsigned)msEnc, (unsigned)msWrite, clipOpen ? clipPath.c_str() : "-",
      usedBytes / 1048576ULL, cardBytes / 1048576ULL, (unsigned)statDropped, (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram());
  }
  delay(200);
}
