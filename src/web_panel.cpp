#include "web_panel.h"
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include "config.h"
#include "panel_html.h"
#include "settings.h"
#include "shared.h"

namespace {
WebServer http(80);
WebSocketsServer ws(81);
constexpr float RC_V_MAX = 0.40f;       // m/s at full stick
constexpr float RC_YAW_MAX = 2.2f;      // rad/s at full stick
uint32_t lastTele = 0;

void sendParams(int client) {
  sbr::Params p;
  portENTER_CRITICAL(&gShared.mux);
  p = gShared.pending;
  portEXIT_CRITICAL(&gShared.mux);
  char buf[96];
  for (int i = 0; i < NPARAMS; i++) {
    snprintf(buf, sizeof(buf), "D,%s,%.5f,%.5f,%.5f", PARAMS[i].name, p.*(PARAMS[i].field), PARAMS[i].lo, PARAMS[i].hi);
    ws.sendTXT(client, buf);
  }
}

void onEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t len) {
  if (type == WStype_CONNECTED) { sendParams(num); return; }
  if (type != WStype_TEXT || len == 0) return;
  char msg[64];
  size_t n = min(len, sizeof(msg) - 1);
  memcpy(msg, payload, n);
  msg[n] = 0;
  if (msg[0] == 'J') {
    float x = 0, y = 0;
    if (sscanf(msg, "J,%f,%f", &x, &y) == 2) {
      gShared.vCmd = constrain(y, -1.f, 1.f) * RC_V_MAX;
      gShared.yawCmd = -constrain(x, -1.f, 1.f) * RC_YAW_MAX;
      gShared.lastCmdMs = millis();
      if (gShared.mode == 1 && (fabsf(x) > 0.3f || fabsf(y) > 0.3f)) gShared.mode = 0;   // touching the stick = back to RC
    }
  } else if (msg[0] == 'M') {
    gShared.mode = (msg[2] == '1') ? 1 : 0;
  } else if (msg[0] == 'A') {
    gShared.armReq = true;
  } else if (msg[0] == 'S' && msg[1] == 0) {
    gShared.stopReq = true;
  } else if (strncmp(msg, "SAVE", 4) == 0) {
    portENTER_CRITICAL(&gShared.mux);
    sbr::Params p = gShared.pending;
    portEXIT_CRITICAL(&gShared.mux);
    saveParams(p);
  } else if (strncmp(msg, "GET", 3) == 0) {
    sendParams(num);
  } else if (msg[0] == 'P') {
    char name[16];
    float v;
    if (sscanf(msg, "P,%15[^,],%f", name, &v) == 2) {
      portENTER_CRITICAL(&gShared.mux);
      bool ok = setParam(gShared.pending, name, v);
      if (ok) gShared.paramsDirty = true;
      portEXIT_CRITICAL(&gShared.mux);
    }
  }
}
}  // namespace

void webPanelBegin() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASS, 6, 0, 2);
  http.on("/", []() { http.send_P(200, "text/html", PANEL_HTML); });
  http.begin();
  ws.begin();
  ws.onEvent(onEvent);
  Serial.printf("WiFi AP '%s'  ->  http://%s/\n", WIFI_SSID, WiFi.softAPIP().toString().c_str());
}

void webPanelLoop() {
  http.handleClient();
  ws.loop();
  uint32_t now = millis();
  if (now - lastTele >= 100 && ws.connectedClients() > 0) {
    lastTele = now;
    char buf[112];
    snprintf(buf, sizeof(buf), "T,%.2f,%.3f,%.3f,%u,%d,%.2f,%.2f,%d", gShared.tiltDeg, gShared.speed, gShared.u,
             (unsigned)gShared.state, (int)gShared.mode, gShared.vbat, gShared.linePos, gShared.lineLost ? 1 : 0);
    ws.broadcastTXT(buf);
  }
}
