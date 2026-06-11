/*
 * ============================================================
 * XIAO ESP32-S3 Sense — Drone Mosquito Egg Detector & Sprayer
 * Features:
 * • SoftAP  (fixed IP 192.168.4.1)
 * • MJPEG live-stream   → /stream
 * • Snapshot            → /capture
 * • Egg-raft detection  → /detect (Marks targets with red circles)
 * • Mission Control UI  → / (Drone-optimized status dashboard)
 * ============================================================
 */

#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>
#include <esp_timer.h>
#include <img_converters.h>
#include <fb_gfx.h>

// ─── SoftAP credentials ──────────────────────────────────────
const char* AP_SSID     = "Drone-Egg-Hunter";
const char* AP_PASSWORD = "12345678"; 

// ─── Fixed IP for SoftAP ─────────────────────────────────────
IPAddress AP_IP      (192, 168, 4, 1);
IPAddress AP_GATEWAY (192, 168, 4, 1);
IPAddress AP_SUBNET  (255, 255, 255, 0);

// ─── Detection Settings (Tuned for dark mosquito egg rafts) ──
int g_threshold    = 90;    // Mosquito eggs are usually dark/black rafts
int g_minDotArea   = 15;    // Minimum size of an egg raft cluster
int g_maxDotArea   = 4000;  // Maximum size depending on drone altitude
bool g_sprayStatus = false; // Simulated spray pump status

// ─── Spray Pump GPIO Hardware Pin ───────────────────────────
#define PUMP_PIN 2 // আপনার ড্রোন রিলে বা পাম্পের আসল GPIO পিন নম্বর এখানে দিন

// ─── XIAO ESP32-S3 Sense camera pin-map ──────────────────────
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  10
#define SIOD_GPIO_NUM  40
#define SIOC_GPIO_NUM  39
#define Y9_GPIO_NUM    48
#define Y8_GPIO_NUM    11
#define Y7_GPIO_NUM    12
#define Y6_GPIO_NUM    14
#define Y5_GPIO_NUM    16
#define Y4_GPIO_NUM    18
#define Y3_GPIO_NUM    17
#define Y2_GPIO_NUM    15
#define VSYNC_GPIO_NUM 38
#define HREF_GPIO_NUM  47
#define PCLK_GPIO_NUM  13

WebServer server(80);

// ─── Camera init ─────────────────────────────────────────────
bool initCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;   
  config.frame_size   = FRAMESIZE_QVGA;  // 320×240
  config.jpeg_quality = 12;
  config.fb_count     = 2;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) return false;

  sensor_t* s = esp_camera_sensor_get();
  s->set_vflip(s, 1);      // Flip for drone bottom-facing orientation
  s->set_hmirror(s, 0);
  return true;
}

// ─── Simple circle draw on RGB565 buffer ─────────────────────
void drawCircleRGB565(uint8_t* buf, int W, int H, int cx, int cy, int r, uint16_t color) {
  int x = r, y = 0, err = 0;
  while (x >= y) {
    int pts[8][2] = {
      {cx+x,cy+y},{cx-x,cy+y},{cx+x,cy-y},{cx-x,cy-y},
      {cx+y,cy+x},{cx-y,cy+x},{cx+y,cy-x},{cx-y,cy-x}
    };
    for (auto& p : pts) {
      int px = p[0], py = p[1];
      if (px >= 0 && px < W && py >= 0 && py < H) {
        int idx = (py * W + px) * 2;
        buf[idx]   = (color >> 8) & 0xFF;
        buf[idx+1] = color & 0xFF;
      }
    }
    y++;
    err += 1 + 2*y;
    if (2*(err-x) + 1 > 0) { x--; err += 1 - 2*x; }
  }
}

struct Dot { int cx, cy, r, brightness; };

// ─── Core Image Processing ───────────────────────────────────
std::vector<uint8_t> detectAndMark(std::vector<Dot>& dotsOut) {
  dotsOut.clear();
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return {};

  const int W = fb->width, H = fb->height;
  size_t rgbLen = W * H * 2;
  uint8_t* rgb = (uint8_t*)ps_malloc(rgbLen);
  if (!rgb) { esp_camera_fb_return(fb); return {}; }

  bool ok = jpg2rgb565(fb->buf, fb->len, rgb, JPG_SCALE_NONE);
  esp_camera_fb_return(fb);
  if (!ok) { free(rgb); return {}; }

  uint8_t* gray = (uint8_t*)ps_malloc(W * H);
  if (!gray) { free(rgb); return {}; }
  for (int i = 0; i < W * H; i++) {
    uint16_t px = ((uint16_t)rgb[i*2] << 8) | rgb[i*2+1];
    int r5 = (px >> 11) & 0x1F;
    int g6 = (px >>  5) & 0x3F;
    int b5 =  px        & 0x1F;
    gray[i] = (uint8_t)((r5 * 8 * 299 + g6 * 4 * 587 + b5 * 8 * 114) / 1000);
  }

  int* label = (int*)ps_calloc(W * H, sizeof(int));
  if (!label) { free(gray); free(rgb); return {}; }

  int blobId = 0;
  std::vector<Dot> blobs;

  for (int y = 0; y < H; y++) {
    for (int x = 0; x < W; x++) {
      int idx = y * W + x;
      if (label[idx] != 0) continue;
      if (gray[idx] > g_threshold) {
        label[idx] = -1;
        continue;
      }
      blobId++;
      int sumX = 0, sumY = 0, count = 0;
      int minX = x, maxX = x, minY = y, maxY = y;
      int sumBrightness = 0;

      std::vector<int> stack;
      stack.reserve(64);
      stack.push_back(idx);
      label[idx] = blobId;

      while (!stack.empty()) {
        int cur = stack.back(); stack.pop_back();
        int cx = cur % W, cy = cur / W;
        sumX += cx; sumY += cy;
        sumBrightness += gray[cur];
        count++;
        if (cx < minX) minX = cx; if (cx > maxX) maxX = cx;
        if (cy < minY) minY = cy; if (cy > maxY) maxY = cy;

        int nx[4] = {cx-1, cx+1, cx, cx};
        int ny[4] = {cy,   cy,   cy-1, cy+1};
        for (int d = 0; d < 4; d++) {
          int nxi = nx[d], nyi = ny[d];
          if (nxi < 0 || nxi >= W || nyi < 0 || nyi >= H) continue;
          int ni = nyi * W + nxi;
          if (label[ni] != 0) continue;
          if (gray[ni] <= g_threshold) {
            label[ni] = blobId;
            stack.push_back(ni);
          } else {
            label[ni] = -1;
          }
        }
      }

      if (count >= g_minDotArea && count <= g_maxDotArea) {
        Dot d;
        d.cx = sumX / count;
        d.cy = sumY / count;
        int bw = maxX - minX + 1, bh = maxY - minY + 1;
        d.r  = (bw > bh ? bw : bh) / 2 + 2;
        d.brightness = sumBrightness / count;
        blobs.push_back(d);
      }
    }
  }
  free(label);
  free(gray);

  uint16_t RED = 0xF800; // Target lock color

  for (auto& d : blobs) {
    drawCircleRGB565(rgb, W, H, d.cx, d.cy, d.r, RED);
    drawCircleRGB565(rgb, W, H, d.cx, d.cy, 1, RED);
    dotsOut.push_back(d);
  }

  uint8_t* jpegBuf = nullptr;
  size_t   jpegLen = 0;
  bool jpgOk = fmt2jpg(rgb, rgbLen, W, H, PIXFORMAT_RGB565, 80, &jpegBuf, &jpegLen);
  free(rgb);

  if (!jpgOk || !jpegBuf) return {};
  std::vector<uint8_t> result(jpegBuf, jpegBuf + jpegLen);
  free(jpegBuf);
  return result;
}

// ─── HTTP Web UI Dashboard ───────────────────────────────────
void handleRoot() {
  String html = R"rawhtml(
<!DOCTYPE html><html lang="en">
<head><meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Drone Mission Control</title>
<style>
  *{box-sizing:border-box;margin:0;padding:0}
  body{font-family:'Segoe UI',sans-serif;background:#0a0a0f;color:#e2e8f0;padding-bottom:30px}
  header{background:#111122;padding:15px;border-bottom:3px solid #3b82f6;display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:10px}
  .brand{display:flex;align-items:center;gap:10px}
  .logo{width:12px;height:12px;background:#ef4444;border-radius:50%;animation:pulse 1.5s infinite}
  @keyframes pulse{0%{transform:scale(0.9);opacity:1}50%{transform:scale(1.2);opacity:0.4}100%{transform:scale(0.9);opacity:1}}
  header h1{font-size:1.2rem;color:#f8fafc;font-weight:700;text-transform:uppercase;letter-spacing:1px}
  .subtitle{font-size:0.75rem;color:#64748b}
  .grid{display:grid;grid-template-columns:1fr 1fr;gap:15px;padding:15px;max-width:1100px;margin:auto}
  @media(max-width:768px){.grid{grid-template-columns:1fr}}
  .card{background:#111122;border-radius:8px;padding:15px;border:1px solid #1e293b;box-shadow:0 4px 6px -1px rgba(0,0,0,0.5)}
  .card h2{font-size:0.8rem;text-transform:uppercase;letter-spacing:.1em;color:#94a3b8;margin-bottom:12px;border-left:3px solid #3b82f6;padding-left:8px}
  .full{grid-column:1/-1}
  img{width:100%;height:auto;border-radius:6px;border:1px solid #334155;background:#000}
  
  /* Telemetry Layout */
  .telemetry-group{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:15px}
  .tel-box{background:#1e1e38;padding:12px;border-radius:6px;text-align:center;border:1px solid #2d2d54}
  .tel-label{font-size:0.7rem;color:#94a3b8;text-transform:uppercase}
  .tel-val{font-size:1.8rem;font-weight:700;margin-top:2px;font-family:monospace}
  .text-danger{color:#ef4444}
  .text-success{color:#10b981}
  .text-ready{color:#3b82f6}
  
  /* Control Elements */
  .btn{display:inline-block;width:100%;padding:12px;border-radius:6px;border:none;cursor:pointer;font-size:0.9rem;font-weight:700;text-transform:uppercase;text-align:center;transition:0.2s;text-decoration:none}
  .btn-spray-on{background:#ef4444;color:#fff;box-shadow:0 0 15px rgba(239,68,68,0.4)}
  .btn-spray-on:hover{background:#dc2626}
  .btn-blue{background:#3b82f6;color:#fff;margin-top:15px}
  .btn-blue:hover{background:#2563eb}
  
  label{font-size:0.8rem;color:#94a3b8;display:block;margin-top:10px}
  input[type=range]{width:100%;margin:6px 0;accent-color:#3b82f6}
  .range-container{display:flex;align-items:center;justify-content:space-between;gap:10px}
  .range-container span{font-family:monospace;font-weight:bold;color:#f8fafc}
</style>
</head>
<body>
<header>
  <div class="brand">
    <div class="logo"></div>
    <div>
      <h1>Aero-Mosquito Hunter</h1>
      <div class="subtitle">XIAO ESP32-S3 Drone Target Acquisition System</div>
    </div>
  </div>
</header>

<div class="grid">
  <div class="card">
    <h2>Fpv Targeting Stream</h2>
    <img src="/detect_img" id="targeting-feed" alt="Drone Target Video">
  </div>

  <div class="card">
    <h2>Mission Telemetry</h2>
    <div class="telemetry-group">
      <div class="tel-box">
        <div class="tel-label">Egg Rafts Found</div>
        <div id="egg-count" class="tel-val text-ready">0</div>
      </div>
      <div class="tel-box">
        <div class="tel-label">Spray System</div>
        <div id="spray-status" class="tel-val text-success">OFF</div>
      </div>
    </div>
    
    <h2>Weapon & Pump Control</h2>
    <button id="btn-manual-spray" class="btn btn-spray-on" onclick="toggleSpray()">⚡ Manual Spray Trigger</button>
  </div>

  <div class="card full">
    <h2>CV Target Acquisition Parameters</h2>
    <div style="display:grid; grid-template-columns: repeat(auto-fit, minmax(250px, 1fr)); gap:20px;">
      <div>
        <label>Dark Threshold (Egg Raft Density):</label>
        <div class="range-container">
          <input type="range" id="thresh" min="10" max="200" value=")rawhtml" + String(g_threshold) + R"rawhtml(" oninput="updateVal('tval',this.value)">
          <span id="tval">)rawhtml" + String(g_threshold) + R"rawhtml("</span>
        </div>
      </div>
      <div>
        <label>Min Target Size (Filters Water Noise):</label>
        <div class="range-container">
          <input type="range" id="minarea" min="5" max="100" value=")rawhtml" + String(g_minDotArea) + R"rawhtml(" oninput="updateVal('mval',this.value)">
          <span id="mval">)rawhtml" + String(g_minDotArea) + R"rawhtml("</span>
        </div>
      </div>
      <div>
        <label>Max Target Size (Egg Raft Cluster Limit):</label>
        <div class="range-container">
          <input type="range" id="maxarea" min="50" max="5000" value=")rawhtml" + String(g_maxDotArea) + R"rawhtml(" oninput="updateVal('xval',this.value)">
          <span id="xval">)rawhtml" + String(g_maxDotArea) + R"rawhtml("</span>
        </div>
      </div>
    </div>
    <button class="btn btn-blue" onclick="applySettings()">Update Drone CV Engine</button>
  </div>
</div>

<script>
function updateVal(id, v) { document.getElementById(id).textContent = v; }

function telemetryLoop() {
  fetch('/detect').then(r=>r.json()).then(d=>{
    // Process image refresh
    document.getElementById('targeting-feed').src = '/detect_img?t=' + Date.now();
    
    // Update target count dashboard
    let countBox = document.getElementById('egg-count');
    countBox.textContent = d.count;
    if(d.count > 0) {
      countBox.className = "tel-val text-danger";
    } else {
      countBox.className = "tel-val text-ready";
    }
    
    // Update spray feedback status
    let sprayBox = document.getElementById('spray-status');
    sprayBox.textContent = d.spray_active ? "SPRAYING" : "READY";
    sprayBox.className = d.spray_active ? "tel-val text-danger" : "tel-val text-success";
  }).catch(e=>console.log(e));
}

function applySettings(){
  let t = document.getElementById('thresh').value;
  let mn = document.getElementById('minarea').value;
  let mx = document.getElementById('maxarea').value;
  fetch('/config?threshold='+t+'&minarea='+mn+'&maxarea='+mx)
    .then(r=>r.text()).then(txt=>alert(txt));
}

function toggleSpray(){
  fetch('/toggle_spray').then(r=>r.text()).then(txt=>{
    console.log(txt);
  });
}

// Ultra-fast drone update loop (Every 500ms for responsiveness)
setInterval(telemetryLoop, 500);
</script>
</body></html>
)rawhtml";
  server.send(200, "text/html", html);
}

void handleConfig() {
  if (server.hasArg("threshold")) g_threshold  = constrain(server.arg("threshold").toInt(), 5, 250);
  if (server.hasArg("minarea"))   g_minDotArea  = constrain(server.arg("minarea").toInt(), 1, 500);
  if (server.hasArg("maxarea"))   g_maxDotArea  = constrain(server.arg("maxarea").toInt(), 10, 10000);
  server.send(200, "text/plain", "Drone Vision Updated Core Parameters Successfully!");
}

static std::vector<uint8_t> g_lastDetect;

// ─── 🛠️ Modified Detect Function (Auto Spray Stopped) ───────────────────
void handleDetect() {
  std::vector<Dot> dots;
  g_lastDetect = detectAndMark(dots);

  // অটো-স্প্রে কোড সম্পূর্ণ নিষ্ক্রিয় করা হলো। 
  // ডিম পেলেও ড্রোন নিজে থেকে পাম্প চালু করবে না।

  String json = "{\"threshold\":" + String(g_threshold) +
                ",\"count\":"    + String(dots.size()) +
                ",\"spray_active\":" + (g_sprayStatus ? "true" : "false") +
                ",\"dots\":[";
  for (size_t i = 0; i < dots.size(); i++) {
    if (i) json += ",";
    json += "{\"cx\":" + String(dots[i].cx) + ",\"cy\":" + String(dots[i].cy) + "}";
  }
  json += "]}";
  server.send(200, "application/json", json);
}

void handleDetectImg() {
  if (g_lastDetect.empty()) {
    std::vector<Dot> dots;
    g_lastDetect = detectAndMark(dots);
  }
  server.sendHeader("Cache-Control", "no-cache");
  server.send_P(200, "image/jpeg", (const char*)g_lastDetect.data(), g_lastDetect.size());
}

// ─── ⚡ Manual Spray Trigger Logic ────────────────────────────────────
void handleToggleSpray() {
  g_sprayStatus = !g_sprayStatus;
  
  if (g_sprayStatus) {
    digitalWrite(PUMP_PIN, HIGH); // ম্যানুয়াল কমান্ডে পাম্প চালু হবে
  } else {
    digitalWrite(PUMP_PIN, LOW);  // ম্যানুয়াল কমান্ডে পাম্প বন্ধ হবে
  }
  
  server.send(200, "text/plain", g_sprayStatus ? "Manual Spray ON" : "Manual Spray OFF");
}

void handleCapture() {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) { server.send(500, "text/plain", "Capture Fail"); return; }
  server.send_P(200, "image/jpeg", (const char*)fb->buf, fb->len);
  esp_camera_fb_return(fb);
}

void handleStream() {
  WiFiClient client = server.client();
  String response = "HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";
  client.print(response);

  while (client.connected()) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { delay(30); continue; }
    String part = "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + String(fb->len) + "\r\n\r\n";
    client.print(part);
    client.write(fb->buf, fb->len);
    client.print("\r\n");
    esp_camera_fb_return(fb);
    delay(30);
  }
}

// ─── Setup ───────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  
  // পাম্পের পিন আউটপুট হিসেবে ডিক্লেয়ার করা হলো
  pinMode(PUMP_PIN, OUTPUT);
  digitalWrite(PUMP_PIN, LOW); // শুরুতে পাম্প বন্ধ থাকবে
  
  if (!initCamera()) {
    while (true) delay(1000);
  }

  WiFi.=-mode(WIFI_AP);
  WiFi.softAPConfig(AP_IP, AP_GATEWAY, AP_SUBNET);
  WiFi.softAP(AP_SSID, AP_PASSWORD);

  server.on("/",           handleRoot);
  server.on("/stream",     handleStream);
  server.on("/capture",    handleCapture);
  server.on("/detect",     handleDetect);
  server.on("/detect_img", handleDetectImg);
  server.on("/config",     handleConfig);
  server.on("/toggle_spray", handleToggleSpray);
  server.begin();
}

void loop() {
  server.handleClient();
}
