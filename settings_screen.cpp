// =====================================================================
//  USTAWIENIA – lista parametrów zmienianych dotknięciem wiersza
//  Klawisze: BACK | HOME | SAVE | DEFAULT
// =====================================================================
#include <FS.h>
#include <SPIFFS.h>
#include "UI_ProDraw.h"
#include "UI_ProTheme.h"
#include "layout_const.h"
#include "app_screens.h"
#include "settings_screen.h"
#include "settings_store.h"
#include "sniffer_screen.h"     // DispMode, displayModeA/B
#include "frame_screen.h"       // FrameSettings
#include "uart_ports.h"
#include "passthrough.h"
#include "web_server.h"

extern TFT_eSPI tft;
extern AppScreen currentScreen;
extern int currentBaud;
extern bool bridgeEnabled;
extern bool settingsModified;
extern FrameSettings frameSettings;
extern int snifferSoftkeyOffsetX;
extern void drawMainMenu();

// Używane w Snifferze (ręczna zmiana prędkości)
bool baudManualLocked = false;
uint32_t lastManualBaud = 9600;

// Układ "A": wiersze po lewej, klawisze funkcyjne w prawym bezelu
static const int ROW_X = 4;
static const int ROW_W = BEZEL_X - 4 - ROW_X;   // 396
static const int ROW_Y0 = 26;
static const int ROW_H = 37;
static const int ROW_SP = 4;
static const int ROWS = 7;

static const uint16_t GAP_OPTIONS[] = { 10, 20, 50, 100, 200, 500 };
static const int GAP_N = sizeof(GAP_OPTIONS) / sizeof(GAP_OPTIONS[0]);

static const char* dispName(int m) {
  return m == DISP_HEX ? "HEX" : m == DISP_MIXED ? "MIXED" : "ASCII";
}

static void rowText(int row, char* label, size_t ll, char* value, size_t vl) {
  switch (row) {
    case 0: snprintf(label, ll, "Predkosc (baud)");      snprintf(value, vl, "%d", currentBaud); break;
    case 1: snprintf(label, ll, "Odswiezanie ekranu");   snprintf(value, vl, "%s", refreshSpeedLabel(getRefreshSpeedIdx())); break;
    case 2: snprintf(label, ll, "Mostek A <-> B");       snprintf(value, vl, "%s", bridgeEnabled ? "ON" : "OFF"); break;
    case 3: snprintf(label, ll, "Panel A - tryb");       snprintf(value, vl, "%s", dispName(displayModeA)); break;
    case 4: snprintf(label, ll, "Panel B - tryb");       snprintf(value, vl, "%s", dispName(displayModeB)); break;
    case 5: snprintf(label, ll, "Przerwa konca ramki");  snprintf(value, vl, "%lu ms", (unsigned long)frameSettings.timeoutMs); break;
    case 6: snprintf(label, ll, "Wi-Fi " WIFI_SSID);
            if (wifi_on()) snprintf(value, vl, "ON %d", wifi_clients()); else snprintf(value, vl, "OFF"); break;
  }
}

static void drawRow(int row, bool pressed = false) {
  int y = ROW_Y0 + row * (ROW_H + ROW_SP);
  char label[40], value[24];
  rowText(row, label, sizeof(label), value, sizeof(value));

  uint16_t vc = (row == 2 && !bridgeEnabled) ? INS_ALARM : INS_OK;
  if (row == 0) vc = INS_WARN;
  if (row == 3) vc = INS_CH_A;
  if (row == 4) vc = INS_CH_B;

  const uint16_t bg = pressed ? vc : INS_KEY_BG;
  tft.fillRoundRect(ROW_X, y, ROW_W, ROW_H, 4, bg);
  tft.drawRoundRect(ROW_X, y, ROW_W, ROW_H, 4, pressed ? TFT_WHITE : INS_KEY_EDGE);
  if (!pressed) {
    tft.drawFastHLine(ROW_X + 4, y + 1, ROW_W - 8, INS_KEY_HI);
    tft.fillRect(ROW_X + 2, y + 6, 3, ROW_H - 12, vc);
  }
  tft.setTextFont(2);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(pressed ? TFT_BLACK : KS.text_primary, bg);
  tft.drawString(label, ROW_X + 14, y + ROW_H / 2);

  // wartość w "okienku" jak na wyświetlaczu przyrządu
  tft.setTextFont(4);
  int vw = tft.textWidth(value) + 16;
  int vx = ROW_X + ROW_W - 8 - vw;
  if (!pressed) tft.fillRoundRect(vx, y + 4, vw, ROW_H - 8, 3, KS.bg);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(pressed ? TFT_BLACK : vc, pressed ? bg : KS.bg);
  tft.drawString(value, vx + vw / 2, y + ROW_H / 2 + 1, 4);
}

static void drawHeader() {
  UI_DrawStatusFrame();
  tft.setTextFont(2);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(KS.text_primary, INS_STATUS_BG);
  tft.drawString("USTAWIENIA", 6, 12);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(settingsModified ? TFT_ORANGE : KS.text_disabled, INS_STATUS_BG);
  tft.drawString(settingsModified ? "niezapisane zmiany" : "zapisane", 476, 12);
}

void drawSettingsScreen() {
  tft.fillScreen(KS.bg);
  drawHeader();
  for (int r = 0; r < ROWS; r++) drawRow(r);

  snifferSoftkeyOffsetX = BEZEL_X;
  drawSoftkeys_A2("SAVE", "DEFAULT", INS_OK, TFT_ORANGE);
}

// Zmiana wartości wiersza (cyklicznie)
static void cycleRow(int row) {
  switch (row) {
    case 0: {
      int i = 0;
      while (i < SETTINGS_BAUDS_N && SETTINGS_BAUDS[i] != (uint32_t)currentBaud) i++;
      i = (i + 1) % SETTINGS_BAUDS_N;
      currentBaud = (int)SETTINGS_BAUDS[i];
      uartSetBaudBoth(currentBaud);
      break;
    }
    case 1:
      setRefreshSpeedIdx((getRefreshSpeedIdx() + 1) % 3);
      break;
    case 2:
      bridgeEnabled = !bridgeEnabled;
      passthrough_set(bridgeEnabled);
      break;
    case 3:
      displayModeA = (DispMode)((displayModeA + 1) % 3);
      break;
    case 4:
      displayModeB = (DispMode)((displayModeB + 1) % 3);
      break;
    case 5: {
      int i = 0;
      while (i < GAP_N && GAP_OPTIONS[i] != frameSettings.timeoutMs) i++;
      frameSettings.timeoutMs = GAP_OPTIONS[(i + 1) % GAP_N];
      break;
    }
    case 6:                                  // zapisywane od razu (/wifi.cfg)
      wifi_set_enabled(!wifi_on());
      drawRow(row);
      return;
  }
  settingsModified = true;
  drawRow(row);
  drawHeader();
}

void settings_handleTouch(int x, int y) {
  int soft = UI_SoftkeyIndexAt(x, y);
  if (soft >= 0) UI_FlashSoftkey(soft);

  if (soft == 0 || soft == 1) {          // BACK / HOME
    currentScreen = SCREEN_MAIN;
    drawMainMenu();
    return;
  }
  if (soft == 2) {                       // SAVE
    bool ok = settingsSave();
    UI_PopupOk(ok ? "Ustawienia zapisane" : "BLAD zapisu!");
    drawSettingsScreen();
    return;
  }
  if (soft == 3) {                       // DEFAULT
    settingsApplyDefaults();
    settingsModified = true;
    drawSettingsScreen();
    return;
  }

  // Wiersze
  // Wiersze – strefa od lewej krawędzi do bezela, przerwy należą do najbliższego wiersza
  if (x < BEZEL_X - 3 && y >= ROW_Y0 - 4) {
    int row = (y - ROW_Y0 + ROW_SP / 2) / (ROW_H + ROW_SP);
    if (row >= ROWS) row = ROWS - 1;
    drawRow(row, true);
    delay(120);
    cycleRow(row);
  }
}

void settings_loop() {
  // liczba podłączonych do Wi-Fi
  static uint32_t t = 0; static int last = -1;
  if (millis() - t < 1000) return;
  t = millis();
  int c = wifi_on() ? wifi_clients() : -1;
  if (c != last) { last = c; drawRow(6); }
}
