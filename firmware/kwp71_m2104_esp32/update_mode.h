// Firmware update over Wi-Fi. Holding the screen restarts the board into this
// mode, and setup() then runs it instead of everything else: no K-line, no
// microphone, no SD card. So Wi-Fi is never on while the reader is working.
//
// The new version is written to the spare app partition. The running one stays
// the boot version until the whole file is in and its checksum is right.
#pragma once
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include "esp_ota_ops.h"

#define UPDATE_SSID        "Alfa145-Update"
#define UPDATE_IDLE_MS     600000UL    // back to the dashboard after 10 min unused
#define UPDATE_CONFIRM_MS  20000UL     // a new version has to run this long to stay
#define UPDATE_MAGIC       0x0A145F1AUL

// Kept across ESP.restart(); random after power-on, hence a magic number.
RTC_NOINIT_ATTR uint32_t updateRequest;

WebServer updServer(80);
String    updPass;
String    updError;                    // why the last upload failed, "" = it didn't
bool      updStarted = false;          // this upload was accepted and is being written
bool      updDone = false;
int       updPct = -1;
unsigned long updSeenAt = 0;

// The core would otherwise accept a new version before setup() has even run.
// Unconfirmed, the bootloader goes back to the previous version at the next
// restart, so a version that crashes at start-up undoes itself.
extern "C" bool verifyRollbackLater() { return true; }

void updateConfirm() {
  esp_ota_img_states_t st;
  if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &st) == ESP_OK &&
      st == ESP_OTA_IMG_PENDING_VERIFY) {
    esp_ota_mark_app_valid_cancel_rollback();
    Serial.println("[UPDATE] new version confirmed");
  }
}

void updateRestart() {
  updateConfirm();                     // it got this far, so it works
  updateRequest = UPDATE_MAGIC;
  ESP.restart();
}

// Is this the start of an ESP32 app? The bootloader and the merged file sit in
// the same build folder, and either one would leave the board without an app.
bool updateIsApp(const uint8_t *b, size_t n) {
  return n >= 36 && b[0] == 0xE9 && b[12] == 0 && b[13] == 0 &&      // chip 0 = ESP32
         b[32] == 0x32 && b[33] == 0x54 && b[34] == 0xCD && b[35] == 0xAB;
}

void updateScreen() {
  tft.fillScreen(COL_BG);
  drawText("UPDATE MODE", 160, 28, MC_DATUM, 4, TFT_GREEN, COL_BG, 0);
  drawText("1. Join this Wi-Fi network", 12, 62, ML_DATUM, 2, COL_LABEL, COL_BG, 0);
  drawText(UPDATE_SSID, 28, 82, ML_DATUM, 2, TFT_WHITE, COL_BG, 0);
  drawText("Password", 12, 106, ML_DATUM, 2, COL_LABEL, COL_BG, 0);
  drawText(updPass, 100, 106, ML_DATUM, 4, TFT_WHITE, COL_BG, 0);
  drawText("2. Open in the browser", 12, 134, ML_DATUM, 2, COL_LABEL, COL_BG, 0);
  drawText("http://" + WiFi.softAPIP().toString(), 28, 154, ML_DATUM, 2, TFT_WHITE, COL_BG, 0);
  if (updError.length())
    drawText(updError, 160, 186, MC_DATUM, 2, TFT_RED, COL_BG, 300);
  drawText("tap to go back to the dashboard", 160, 226, MC_DATUM, 1, COL_LABEL, COL_BG, 0);
}

void updateProgress(size_t done) {
  size_t total = updServer.clientContentLength();
  int pct = total ? min((int)(done * 100ULL / total), 100) : 0;
  if (pct == updPct) return;
  if (updPct < 0) {
    tft.fillScreen(COL_BG);
    drawText("UPDATING", 160, 60, MC_DATUM, 4, TFT_GREEN, COL_BG, 0);
    drawText("keep the power on", 160, 180, MC_DATUM, 2, COL_LABEL, COL_BG, 0);
    tft.drawRect(28, 104, 264, 24, COL_LABEL);
  }
  updPct = pct;
  tft.fillRect(30, 106, 260 * pct / 100, 20, TFT_GREEN);
  drawText(String(pct) + " %", 160, 148, MC_DATUM, 2, TFT_WHITE, COL_BG, 60);
}

void updateFail(const String &why) {
  if (Update.isRunning()) Update.abort();
  updStarted = false;
  if (!updError.length()) updError = why;      // the first reason is the real one
  Serial.println("[UPDATE] failed: " + why);
}

void updateUpload() {
  HTTPUpload &u = updServer.upload();
  updSeenAt = millis();
  if (u.status == UPLOAD_FILE_START) {
    updError = ""; updStarted = false; updDone = false; updPct = -1;
    // A page on another site must not be able to post a file to this address.
    String origin = updServer.header("Origin");
    if (origin.length() && origin != "http://" + updServer.header("Host"))
      return updateFail("Refused: wrong web page");
    updStarted = true;
  } else if (u.status == UPLOAD_FILE_WRITE && updStarted) {
    if (!Update.isRunning()) {                 // first piece
      if (!updateIsApp(u.buf, u.currentSize)) return updateFail("This is not the update file");
      if (!Update.begin()) return updateFail(Update.errorString());
    }
    if (Update.write(u.buf, u.currentSize) != u.currentSize)
      return updateFail(Update.errorString());
    updateProgress(u.totalSize + u.currentSize);
  } else if (u.status == UPLOAD_FILE_END && updStarted) {
    if (!Update.isRunning()) return updateFail("The file is empty");
    if (!Update.end(true)) return updateFail(Update.errorString());    // checks the checksum
    updStarted = false;
    updDone = true;
  } else if (u.status == UPLOAD_FILE_ABORTED) {
    updateFail("Connection lost, try again");
    updateScreen();                            // no reply handler runs after this
  }
}

void updateMode() {
  Serial.println("[UPDATE] update mode");
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  // New for every session, so there is no password in the source code. Drawn
  // with the radio on, which is what makes esp_random() truly random.
  char pass[9];
  snprintf(pass, sizeof(pass), "%08lu", (unsigned long)(esp_random() % 100000000UL));
  updPass = pass;
  if (!WiFi.softAP(UPDATE_SSID, updPass, 1, 0, 2)) {
    drawText("Wi-Fi did not start", 160, 120, MC_DATUM, 2, TFT_RED, COL_BG, 320);
    delay(3000);
    ESP.restart();
  }

  static const char *headers[] = {"Origin", "Host"};
  updServer.collectHeaders(headers, 2);
  updServer.on("/", HTTP_GET, []() {
    updSeenAt = millis();
    updServer.send(200, "text/html",
      "<!doctype html><meta name=viewport content='width=device-width'>"
      "<title>Alfa 145 update</title>"
      "<body style='font:18px sans-serif;max-width:30em;margin:2em auto;padding:0 1em'>"
      "<h1>Alfa 145 update</h1><p>Choose <b>kwp71_m2104_esp32.ino.bin</b>.</p>"
      "<form method=post action=/update enctype=multipart/form-data "
      "onsubmit=\"b.disabled=1;b.textContent='Updating, see the screen in the car'\">"
      "<p><input type=file name=f required><p>"
      "<button id=b style='font-size:1em;padding:.6em 1em'>Update</button></form>");
  });
  updServer.on("/update", HTTP_POST, []() {
    updServer.sendHeader("Connection", "close");
    if (updDone) {
      updServer.send(200, "text/plain", "Done. The reader restarts with the new version.");
      tft.fillScreen(COL_BG);
      drawText("DONE", 160, 110, MC_DATUM, 4, TFT_GREEN, COL_BG, 0);
      Serial.println("[UPDATE] done, restarting");
      delay(1500);
      ESP.restart();
    }
    if (!updError.length()) updError = "No file received";
    updServer.send(400, "text/plain", "Not updated: " + updError + ". Go back and try again.");
    updateScreen();
  }, updateUpload);
  updServer.begin();
  updateScreen();

  // The finger that started this is still on the screen: wait for it to lift,
  // and only then does a new press mean "go back".
  unsigned long changedAt = millis();
  bool lifted = false;
  updSeenAt = millis();
  while (millis() - updSeenAt < UPDATE_IDLE_MS) {
    updServer.handleClient();
    bool down = digitalRead(TOUCH_IRQ_PIN) == LOW;
    if (down != lifted) changedAt = millis();          // not (yet) what is waited for
    else if (millis() - changedAt > 300) {
      if (lifted) break;
      lifted = true;
      changedAt = millis();
    }
    delay(2);
  }
  ESP.restart();
}
