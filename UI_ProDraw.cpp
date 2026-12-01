#include <FS.h>
#include <SPIFFS.h>
#include "app_screens.h"
#include <TFT_eSPI.h>
#include "UI_ProDraw.h"
#include "UI_ProTheme.h"
#include "layout_const.h"
#include "rs232_auto_detect.h"
#include "sniffer_state.h"
#include "web_server.h"



extern bool snifferFreeze;



extern bool isRecording;
extern int currentLogIndex;
extern TFT_eSPI tft;
extern AppScreen currentScreen;
extern KeyColorScheme KS;

void UI_PopupOk(const char* msg);
void UI_PopupInfo(const char* msg);
void UI_PopupError(const char* msg);
// ================================================
// Deklaracje z innych modułów (widoków ekranów)
// ================================================
extern void drawSnifferScreen_A2();
extern void drawTerminalScreen();
extern void drawFrameScreen();
// Stałe ekranów (enum AppScreen)
extern AppScreen currentScreen;
extern int snifferSoftkeyOffsetX;


// Globalne obiekty (przychodzą z main.ino)
bool UI_TopBarEnabled = false;  // lub false, jak wolisz

//---------------------------------------------
// AUTO-LAYOUT SOFTKEYS
//---------------------------------------------

// DEFINICJE ZMIENNYCH (tylko raz!!!)
int SK_W = 0, SK_H = 0, SK_R = 0;
int SK_Y = 0;
int SK_BACK_X = 0, SK_HOME_X = 0, SK_INFO_X = 0, SK_OPT_X = 0;

bool UI_LeftMenuEnabled = true;  // domyślnie TRUE dla SNIFFERA


// odstęp między przyciskami
static const int SK_SP = 8;

// Zwraca numer przycisku (0–5) lub -1 jeśli brak
int LeftMenu_Hit(int x, int y) {
  // Strefa od lewej krawędzi ekranu do panelu, przerwy należą do najbliższego klawisza
  if (x < 0 || x >= PANEL_X - 2) return -1;
  if (y < LEFT_MENU_Y0 - 4) return -1;
  int i = (y - LEFT_MENU_Y0 + LEFT_MENU_SP / 2) / (LEFT_MENU_H + LEFT_MENU_SP);
  if (i < 0) i = 0;
  if (i > 6) i = 6;
  return i;
}

extern bool UI_LeftMenuEnabled;



void UI_LayoutSoftkeys(int /*rightEdge*/) {
  // wysokość i zaokrąglenie
  SK_H = 32;
  SK_R = 6;

  SK_Y = 320 - SK_H - 2;   // 286..318 – w całości na ekranie, 2 px pod panelem B

  SK_W = 80;
  int W_OPT = 86;
  const int sp = SK_SP;  // odstęp

  // Jeśli lewy pasek aktywny (tylko w SN IFFERZE)
  if (UI_LeftMenuEnabled) {
    SK_BACK_X = 97;  // miejsce po pasku 90 px
  } else {
    // Pełna szerokość ekranu → softkeys od lewej
    SK_BACK_X = 5;
  }

  SK_HOME_X = SK_BACK_X + SK_W + sp;
  SK_INFO_X = SK_HOME_X + SK_W + sp;
  SK_OPT_X = SK_INFO_X + SK_W + sp;

  // Korekta OPT jeśli wychodzi poza ekran
  int maxX = SK_OPT_X + W_OPT;
  if (maxX > 480 - 6) {
    int delta = maxX - (480 - 6);
    SK_OPT_X -= delta;
  }
}




// =====================================================================
// KLAWISZ W STYLU PRZYRZĄDU
// =====================================================================
void UI_DrawKey(int x, int y, int w, int h, const char* label, uint16_t accent,
                bool pressed, const char* sub)
{
  if (label == nullptr) label = "";   // drawString(NULL) = crash
  const uint16_t bg = pressed ? accent : INS_KEY_BG;
  tft.fillRoundRect(x, y, w, h, 4, bg);
  tft.drawRoundRect(x, y, w, h, 4, pressed ? TFT_WHITE : INS_KEY_EDGE);
  if (!pressed) {
    tft.drawFastHLine(x + 4, y + 1, w - 8, INS_KEY_HI);      // połysk
    tft.fillRect(x + 2, y + 5, 3, h - 10, accent);            // listwa-akcent
  }
  const uint16_t tc = pressed ? TFT_BLACK : accent;
  tft.setTextDatum(MC_DATUM);
  if (sub && sub[0]) {
    tft.setTextColor(tc, bg);
    tft.drawString(label, x + w / 2 + 2, y + h / 2 - 6, 2);
    tft.setTextColor(pressed ? TFT_BLACK : INS_DIM, bg);
    tft.drawString(sub, x + w / 2 + 2, y + h / 2 + 9, 1);
  } else {
    tft.setTextColor(tc, bg);
    tft.drawString(label, x + w / 2 + 2, y + h / 2, 2);
  }
}

// Pasek statusu: czarne tło 0..21, jasna linia 2 px (22..23), przerwa do paneli
// Ikonka Wi-Fi (4 słupki): szara = wyłączone, żółta = AP działa, zielona = klient połączony.
// Rysowana w prawym rogu (x = SCREEN_W-20..-4); napisy po prawej stronie paska kończą się przy SCREEN_W-24.
void UI_WifiIconUpdate(bool force) {
  static int8_t last = -1;
  const int st = !wifi_on() ? 0 : (wifi_clients() > 0 ? 2 : 1);
  if (!force && st == last) return;
  last = st;
  const uint16_t col = st == 0 ? INS_DIM : (st == 1 ? INS_WARN : INS_OK);
  const int x0 = SCREEN_W - 20, yb = 18;
  tft.fillRect(x0 - 1, 2, 18, UI_STATUS_H - 4, INS_STATUS_BG);
  for (int i = 0; i < 4; i++) {
    const int h = 4 + i * 3;
    if (st == 0) tft.drawRect(x0 + i * 4, yb - h + 1, 3, h, col);   // wyłączone – sam kontur
    else         tft.fillRect(x0 + i * 4, yb - h + 1, 3, h, col);
  }
}

void UI_DrawStatusFrame() {
  tft.fillRect(0, 0, SCREEN_W, UI_STATUS_H, INS_STATUS_BG);
  tft.fillRect(0, UI_STATUS_H, SCREEN_W, 2, INS_STATUS_SEP);
  tft.fillRect(0, UI_STATUS_H + 2, SCREEN_W, 2, KS.bg);
  UI_WifiIconUpdate(true);
}

// =====================================================================
// GEOMETRIA KLAWISZY FUNKCYJNYCH
//  - Sniffer / Ustawienia / Test kabla: prawy bezel (pionowa kolumna)
//  - pozostałe ekrany: stary dolny pasek 6 x 54 px
// Indeks "semantyczny" (sem) jest wspólny: 0 AUTO/BACK, 1 HOME,
// 2 btn3, 3 REC/btn4, 4 READ, 5 FREEZE.
// =====================================================================
static const int SKA_W  = 54;
static const int SKA_SP = 5;

static const int BZ_SNIF_N = 6;
static const int bzSnifOrder[BZ_SNIF_N] = { 0, 3, 4, 5, 2, 1 };   // AUTO, REC, READ, FREEZE, MED, HOME
static const int BZ_GEN_N  = 4;
static const int bzGenOrder[BZ_GEN_N]   = { 2, 3, 0, 1 };         // btn3, btn4, BACK, HOME

// Dolny pasek: offset pozostawiony przez ekran z bezelem (404) nie może wypchnąć klawiszy poza ekran
static int skOffset() {
  if (snifferSoftkeyOffsetX >= BEZEL_X - 4) snifferSoftkeyOffsetX = LEFT_MENU_X + LEFT_MENU_W + 10;
  return snifferSoftkeyOffsetX;
}

bool UI_BezelActive() {
  return currentScreen == SCREEN_SNIFFER ||
         currentScreen == SCREEN_SETTINGS ||
         currentScreen == SCREEN_CABLE;
}

static void bezelLayout(const int*& order, int& n, int& kh) {
  if (currentScreen == SCREEN_SNIFFER) { order = bzSnifOrder; n = BZ_SNIF_N; }
  else                                 { order = bzGenOrder;  n = BZ_GEN_N;  }
  const int total = SCREEN_H - BEZEL_Y0 - 2;
  kh = (total - (n - 1) * BEZEL_SP) / n;
}

bool UI_BezelKeyRect(int sem, int& x, int& y, int& w, int& h) {
  if (UI_BezelActive()) {
    const int* order; int n, kh;
    bezelLayout(order, n, kh);
    for (int s = 0; s < n; s++) {
      if (order[s] != sem) continue;
      x = BEZEL_X; w = BEZEL_W; h = kh;
      y = BEZEL_Y0 + s * (kh + BEZEL_SP);
      return true;
    }
    return false;
  }
  if (sem < 0 || sem > 5) return false;
  x = skOffset() + sem * (SKA_W + SKA_SP);
  y = SK_Y; w = SKA_W; h = SK_H;
  return true;
}

int UI_SoftkeyIndexAt(int x, int y) {
  if (UI_BezelActive()) {
    // Strefa dotyku sięga do prawej krawędzi ekranu i do połowy przerw –
    // nie ma "martwych" pasków między klawiszami.
    if (x < BEZEL_X - 3 || y < BEZEL_Y0 - 4) return -1;
    const int* order; int n, kh;
    bezelLayout(order, n, kh);
    int slot = (y - BEZEL_Y0 + BEZEL_SP / 2) / (kh + BEZEL_SP);
    if (slot < 0) slot = 0;
    if (slot >= n) slot = n - 1;
    return order[slot];
  }
  if (y < SK_Y || y >= SK_Y + SK_H) return -1;
  int rel = x - skOffset();
  if (rel < 0) return -1;
  int idx = rel / (SKA_W + SKA_SP);
  if (idx > 5) return -1;
  if (rel - idx * (SKA_W + SKA_SP) >= SKA_W) return -1;   // przerwa między klawiszami
  return idx;
}

// Zgodność ze starym API: 1 = BACK, 2 = HOME, 3 = klawisz 3, 4 = klawisz 4, 0 = nic
int UI_CheckSoftkeys(int x, int y) {
  int idx = UI_SoftkeyIndexAt(x, y);
  return (idx >= 0 && idx <= 3) ? idx + 1 : 0;
}

// Ostatnio narysowane etykiety (do podświetlenia po dotknięciu)
static const char* skLabel[6];
static const char* skSub[6];
static uint16_t    skColor[6];
static bool        skValid[6];

static void drawSoftKeySem(int sem, const char* label, uint16_t color,
                           const char* sub, bool pressed)
{
  int x, y, w, h;
  if (!UI_BezelKeyRect(sem, x, y, w, h)) return;
  skLabel[sem] = label; skSub[sem] = sub; skColor[sem] = color; skValid[sem] = true;
  if (UI_BezelActive()) {
    UI_DrawKey(x, y, w, h, label, color, pressed, sub);
  } else {
    if (label == nullptr) label = "";
    tft.fillRoundRect(x, y, w, h, 6, pressed ? color : KS.bg_panel);
    tft.drawRoundRect(x, y, w, h, 6, KS.btn_border);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(pressed ? TFT_BLACK : color);
    tft.drawString(label, x + w / 2, y + h / 2, 2);
  }
}

void UI_FlashSoftkey(int sem) {
  if (sem < 0 || sem > 5 || !skValid[sem]) return;
  drawSoftKeySem(sem, skLabel[sem], skColor[sem], skSub[sem], true);
  delay(120);
  drawSoftKeySem(sem, skLabel[sem], skColor[sem], skSub[sem], false);
}

void drawSoftkeys_A2(const char* btn3, const char* btn4,
                     uint16_t color3, uint16_t color4)
{
  for (int i = 0; i < 6; i++) skValid[i] = false;

  if (UI_BezelActive()) {
    // tło bezela (przerwy między klawiszami)
    tft.fillRect(BEZEL_X, BEZEL_Y0, BEZEL_W, SCREEN_H - BEZEL_Y0, KS.bg);
  }

  // Etykiety muszą żyć po wyjściu z funkcji (UI_FlashSoftkey) – kopie statyczne
  static char b3[12], b4[12];
  snprintf(b3, sizeof(b3), "%s", btn3 ? btn3 : "");
  snprintf(b4, sizeof(b4), "%s", btn4 ? btn4 : "");

  if (currentScreen == SCREEN_SNIFFER) {
    const char* label = "AUTO";
    uint16_t col = INS_DIM;
    switch (rs232_auto_state()) {
      case AUTO_LISTENING: label = "AUTO.."; col = TFT_ORANGE; break;
      case AUTO_DETECTED:  label = "APPLY";  col = INS_OK;     break;
      case AUTO_TIMEOUT:   label = "AUTO!";  col = INS_ALARM;  break;
      default: break;
    }
    drawSoftKeySem(0, label, col, "BAUD", false);
    drawSoftKeySem(1, "HOME", KS.text_primary, "MENU", false);
    drawSoftKeySem(2, b3, color3, "REFRESH", false);
    static char recSub[10];
    snprintf(recSub, sizeof(recSub), "LOG %d", currentLogIndex + 1);
    drawSoftKeySem(3, isRecording ? "STOP" : "REC",
                   isRecording ? INS_ALARM : INS_OK, recSub, false);
    drawSoftKeySem(4, "READ", KS.text_primary, "PODGLAD", false);
    drawSoftKeySem(5, snifferFreeze ? "RUN" : "FREEZE",
                   snifferFreeze ? INS_OK : INS_ALARM, "DISPLAY", false);
    return;
  }

  drawSoftKeySem(0, "BACK", KS.text_primary, nullptr, false);
  drawSoftKeySem(1, "HOME", KS.text_primary, nullptr, false);
  drawSoftKeySem(2, b3, color3, nullptr, false);

  int x, y, w, h;
  if (b4[0]) drawSoftKeySem(3, b4, color4, nullptr, false);
  else if (UI_BezelKeyRect(3, x, y, w, h)) tft.fillRect(x, y, w, h, KS.bg);

  if (!UI_BezelActive()) {
    // klawisze 4..5 nieużywane poza Snifferem
    tft.fillRect(skOffset() + 4 * (SKA_W + SKA_SP), SK_Y, 2 * SKA_W + SKA_SP, SK_H, KS.bg);
  }
}



void UI_DrawTopBar(const char* title) {
  tft.fillRect(0, 0, 480, 24, KS.bg_header);

  tft.setTextColor(KS.text_primary);
  tft.setTextDatum(ML_DATUM);
  tft.drawString(title, 10, 12, 2);
}

int SoftKeys_Hit(int x, int y) {
  // Zachowujemy jedną „prawdę” o softkeyach
  return UI_CheckSoftkeys(x, y);
}




// ======================================================
// UNIWERSALNY POPUP Z IKONĄ – WERSJA WYŚRODKOWANA
// ======================================================
static void drawPopupBase(const char* msg, const char* icon, uint16_t bgColor, uint16_t borderColor, uint16_t textColor) {
  const int w = 280;  // szerokość okna
  const int h = 95;   // wysokość okna

  // Środek względem całego obszaru danych (bez topbara i softkeyów)
  const int visibleTop = 24;           // jeśli masz topbar – jego wysokość
  const int visibleBottom = 320 - 40;  // zostaw trochę miejsca na softkeys
  const int visibleHeight = visibleBottom - visibleTop;

  // Teraz pozycjonowanie w pionie względem paneli A i B
  const int x = (SCREEN_W - w) / 2;
  const int y = visibleTop + (visibleHeight - h) / 2;

  // Przyciemnienie tła (półprzezroczyste)
  tft.fillRect(0, visibleTop, SCREEN_W, visibleHeight, KS.bg & 0x7BEF);

  // Ramka i tło popupu
  tft.fillRoundRect(x, y, w, h, 10, bgColor);
  tft.drawRoundRect(x, y, w, h, 10, borderColor);

  // Ikona po lewej
  tft.setTextColor(borderColor);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(icon, x + 35, y + (h / 2) - 2, 4);  // font 4 – duży symbol

  // Tekst po prawej
  tft.setTextColor(textColor);
  tft.setTextDatum(ML_DATUM);
  tft.drawString(msg, x + 65, y + (h / 2) - 2, 2);

  delay(800);

  // Odśwież aktualny ekran
  switch (currentScreen) {
    case SCREEN_SNIFFER: drawSnifferScreen_A2(); break;
    case SCREEN_TERMINAL: drawTerminalScreen(); break;
    case SCREEN_FRAME: drawFrameScreen(); break;
    default:
      tft.fillRoundRect(x, y, w, h, 10, KS.bg);
      break;
  }
}


// ======================================================
// POPUP – OK / INFO / ERROR – wersje wywołań uproszczonych
// ======================================================

void UI_PopupOk(const char* msg) {
  drawPopupBase(msg, "✓", KS.bg_panel, KS.accentA, KS.text_primary);
}

void UI_PopupInfo(const char* msg) {
  drawPopupBase(msg, "ℹ", KS.bg_panel, TFT_CYAN, KS.text_primary);
}

void UI_PopupError(const char* msg) {
  drawPopupBase(msg, "⚠", KS.bg_panel, TFT_RED, KS.text_primary);
}
