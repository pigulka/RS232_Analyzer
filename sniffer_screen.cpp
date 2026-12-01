#include <FS.h>      // DEFINIUJE typ File
#include <SPIFFS.h>  // dopiero potem SPIFFS
#include "sniffer_logs.h"
#include "app_screens.h"
#include "sniffer_data.h"
#include "sniffer_screen.h"
#include "UI_ProDraw.h"
#include "UI_ProTheme.h"
#include <TFT_eSPI.h>
#include <HardwareSerial.h>
#include "layout_const.h"
#include "UI_ProDraw.h"  // ← zapewnia TOPBAR_H i STATUS_H
#include "cabletest_screen.h"
#include <Adafruit_FT6206.h>
#include "osc_pro_i2s.h"
#include "rs232_auto_detect.h"

#include "sniffer_state.h"
#include "passthrough.h"
#include "uart_ports.h"
#include "frame_screen.h"

#define BAUD_COUNT 12
#define AUTO_SHOW_RESULT_MS 3500


extern Adafruit_FT6206 ts;

#define MARKER_HOLD_MS 1500  // 1.5 s

static bool markerTriggered = false;
static uint32_t touchHoldStart = 0;

static const uint32_t AUTO_TOUCH_DEBOUNCE = 600;  // ms
void triggerStatusFlash();
void triggerStatusFlash(const String& msg, uint16_t color, uint16_t ms = 250);
void showAutoInfo(const char* msg, uint16_t color, uint16_t ms = 1200);





extern bool baudManualLocked;
extern uint32_t lastManualBaud;
extern bool autoOverlayActive;

void drawAutoOverlay(const char* l1,
                     const char* l2,
                     const char* l3,
                     uint16_t color);



// Dodaj deklaracje dla sniffer_data.cpp
extern int byteCountA;
extern int byteCountB;
extern bool rxA, txA;
extern bool rxB, txB;
extern unsigned long lastRxA, lastTxA;
extern unsigned long lastRxB, lastTxB;


#ifndef SNIFFER_PORTS_ACTIVE_EXTERN
#define SNIFFER_PORTS_ACTIVE_EXTERN
extern bool snifferPortsActive;  // Deklaracja
#endif

void insertMarker();
void logCompletedLine(int window, const char* text);
void logview_open(int fileIdx);
static bool recKeyLongPress();
static int recPickFile();
void snifferStopRecording();
void snifferLogService();
void checkFrameGap();
void loadLogFileForRead();
void deleteCurrentLogFile();
void drawScrollBar_ReadLog();
void drawSoftkeys_ReadLogVertical();
void showSavePopup();
void drawRecIndicator();
void activateFrameAnalyzerPort();
void clearFrameBuffer();
void resetDataScroll();


// DEFINICJE GLOBALNE


unsigned long lastFreezeToggle = 0;
const unsigned long freezeDebounce = 300;  // 300 ms między przełączeniami
bool isInsideSnifferPanels(int x, int y);  // <<< DODANE
void showAutoInfo();



bool snifferFreeze = false;

const int SCROLLBAR_X = 460;
const int SCROLLBAR_Y = 100;
const int SCROLLBAR_W = 12;
const int SCROLLBAR_H = 220;
// --- READLOG LAYOUT ---
const int READLOG_HEADER_Y = 70;
const int READLOG_LOGAREA_Y = 100;
const int READLOG_SCROLLBAR_W = 16;

// --- Scrollbar (drag) ---
bool scrollDragging = false;
int scrollDragStartY = 0;
int scrollStartOffset = 0;

static uint32_t lastByteTimeA = 0;
static uint32_t lastByteTimeB = 0;



// --- READ LOG LAYOUT (READ screen) ---
// Układ: [LOG AREA] [BUTTONS (pion)] [SCROLLBAR]
static const int READ_SCROLL_W = 14;       // szerokość paska przewijania (zawsze przy prawej krawędzi)
static const int READ_RIGHT_PANEL_W = 70;  // szerokość kolumny przycisków pionowych (BACK/UP/DOWN/DEL)

// Przyciski pionowe
static const int READ_BTN_H = 40;    // wysokość przycisku
static const int READ_BTN_SP = 6;    // odstęp między przyciskami
static const int READ_BTN_Y0 = 120;  // start pionowej kolumny (poniżej selectorów)

// Obszar logów (bez przycisków i bez scrollbara)
static const int READ_AREA_X = 0;
static const int READ_AREA_Y = 100;
static const int READ_AREA_H = 220;

// Wyliczane X/W
static const int READ_SCROLL_X = 480 - READ_SCROLL_W;                    // zawsze na prawej krawędzi
static const int READ_BTN_X = 480 - READ_SCROLL_W - READ_RIGHT_PANEL_W;  // kolumna przycisków tuż obok scrollbara
static const int READ_AREA_W = READ_BTN_X - READ_AREA_X;                 // log area kończy się przed przyciskami



extern void activateSnifferPorts();
extern void deactivateSnifferPorts();




// ============================================
// READ LOG – zmienne globalne + prototypy
// ============================================

// Numeracja globalna linii
unsigned long globalLogLine = 0;
extern bool isRecording;

#include <vector>

extern int snifferSoftkeyOffsetX;


// Aktualnie wyświetlane przesunięcie (UP/DOWN)


// Ile linii mieści ekran


// Prototypy funkcji (forward declarations)
void drawSnifferReadLogScreen();
void drawSnifferReadLogPage();
void drawSoftkeys_ReadLog();
void readlog_handleTouch(int x, int y);
// Dodaj te deklaracje na samym początku pliku (po includes):
int snifferSoftkeyOffsetX = 0;
// --- Forward declarations nowych ekranów ---
void drawSnifferSavedScreen();
void drawSnifferReadScreen();
void drawSnifferReadLogScreen();
bool openLogFile();
void rotateLogIfNeeded();
#ifndef REFRESH_SPEED_DEFINED
#define REFRESH_SPEED_DEFINED
enum RefreshSpeed {
  REFRESH_FAST = 0,
  REFRESH_MEDIUM,
  REFRESH_SLOW
};
#endif
extern RefreshSpeed currentRefreshSpeed;
extern int refreshInterval;
extern bool settingsModified;

// Deklaracje funkcji
void changeRefreshSpeed();
void saveSettingsToSPIFFS();



extern bool bridgeEnabled;
// Deklaracje funkcji używanych dalej
void addByteToBuffer(int port, uint8_t c);
void showInfoPopup(const String& msg, uint16_t color = TFT_YELLOW);

// ====== Deklaracje z głównego pliku .ino ======

extern String statusFlashText;
extern uint16_t statusFlashColor;

// --- Zmienne z pliku głównego .ino ---
extern int baudRates[];
extern int baudIndex;
extern int currentBaud;

extern unsigned long baudFlashStart;
extern bool baudFlashActive;
extern const int BAUD_FLASH_TIME;

// --- zmienna pomocnicza do odświeżania statusbara ---
static unsigned long lastStatusUpdate = 0;  // czas ostatniego odświeżenia

// TE LINIE MUSZĄ BYĆ:
DispMode displayModeA = DISP_ASCII;
DispMode displayModeB = DISP_ASCII;

char linesA[MAX_LINES][MAX_LINE_LEN + 1] = { { 0 } };
char linesB[MAX_LINES][MAX_LINE_LEN + 1] = { { 0 } };

int currentLineA = 0, posInLineA = 0;
int currentLineB = 0, posInLineB = 0;

bool windowsDirty[2] = { false, false };

static bool calibrationMode = false;
static bool testTouchMode = false;







void clearPanelArea(int panelY);

extern HardwareSerial SerialPortA;
extern HardwareSerial SerialPortB;
extern TFT_eSPI tft;


// Bufor linii dla panelu A (max 32 znaków w jednej linii × max 32 linii)
String panelA_lines[40];
String panelB_lines[40];


// szerokość kratki — dopasowana do Twojej siatki
static const int CELL_W = 20;
// wysokość kratki
static const int CELL_H = SNIFFER_LINE_HEIGHT;

void someFunction() {
  Serial.printf("Ports active: %d\n", snifferPortsActive);  // Użycie
}

// W sniffer_screen.cpp dodaj:
void addStatusMsg(const char* msg) {
  Serial.println(msg);  // Tymczasowo tylko do Serial Monitor
}



void drawSnifferData() {

  if (autoOverlayActive) return;

  // UWAGA: "FREEZE" ma zatrzymać TYLKO rysowanie na TFT.
  // Odczyt UART, buforowanie oraz logowanie mają działać dalej.

  // Panel A – zawsze przetwarzaj bajty (aktualizuje bufory + log)
  for (int i = 0; i < portA_len; i++) {
    displayByteWithScroll(portA_buffer[i], 0, displayModeA);
  }
  portA_len = 0;

  // Panel B – zawsze przetwarzaj bajty (aktualizuje bufory + log)
  for (int i = 0; i < portB_len; i++) {
    displayByteWithScroll(portB_buffer[i], 1, displayModeB);
  }
  portB_len = 0;

  // Jeśli FREEZE aktywny – NIE rysuj nic na TFT.
  // Bufory i windowsDirty zostają ustawione i po "RUN" wszystko się odmaluje.
  if (snifferFreeze) return;

  // Odśwież tylko jeśli dirty
  if (windowsDirty[0]) redrawWindow(0, PANEL_A_Y, TFT_CYAN);
  if (windowsDirty[1]) redrawWindow(1, PANEL_B_Y, TFT_ORANGE);
}






void clearPanelArea(int panelY) {
  // Czyści tylko obszar danych (pod nagłówkiem panelu)
  const int ch = (panelY == PANEL_A_Y) ? 0 : 1;
  windowsDirty[ch] = true;
  redrawWindow(ch, panelY, 0);
}


// ======================================================
// PROTOTYPY
// ======================================================
extern void drawMainMenu();  // Deklaracja funkcji z main.ino
void drawSnifferScreen_A2();
void drawLeftMenu_A2();
void drawSnifferTopBar_A2();
void drawStatusBar_A2();
void drawSoftkeys_A2();

void drawPortPanel_A();
void drawPortPanel_B();
void drawDataGrid_A2(int x, int y, int w, int h);
void drawWatermark(const char* text, int x, int y, int w, int h);
void drawIndicator(int x, int y, bool active, uint16_t color);


void handleLeftMenuButton(int idx);
void sniffer_handleTouch(int x, int y);
void drawIndicatorsA();
void drawIndicatorsB();
void drawLeftMenuKey(int i, bool pressed);


extern TFT_eSPI tft;
extern AppScreen currentScreen;
extern KeyColorScheme KS;


// ======================================================
// STAŁE UI
// ======================================================
static const int TOPBAR_H = 6;
static const int STATUS_H = 24;

void sniffer_nextMode() {
  snifferMode = (SnifferMode)((snifferMode + 1) % 3);
  switch (snifferMode) {
    case MODE_ASCII: addStatusMsg("MODE: ASCII");     break;
    case MODE_HEX:   addStatusMsg("MODE: HEX");       break;
    case MODE_BOTH:  addStatusMsg("MODE: ASCII+HEX"); break;
  }
  drawPortPanel_A();
  drawPortPanel_B();
}

void drawSnifferScreen_A2() {
  UI_TopBarEnabled = false;
  UI_LeftMenuEnabled = true;

  tft.fillScreen(KS.bg);
  Serial.printf("[UI] Drawing sniffer screen, ports active: %d\n", snifferPortsActive);

  // pasek statusu, lewe menu, panele A/B (z nagłówkiem i diodami)
  drawStatusBar_A2();
  drawLeftMenu_A2();
  drawPortPanel_A();
  drawPortPanel_B();

  // prawy bezel – klawisze funkcyjne
  snifferSoftkeyOffsetX = BEZEL_X;
  UI_LayoutSoftkeys(SCREEN_W);

  const char* refreshLabel = "MED";
  uint16_t refreshColor = INS_WARN;
  switch (currentRefreshSpeed) {
    case REFRESH_FAST:   refreshLabel = "FAST"; refreshColor = INS_OK;     break;
    case REFRESH_MEDIUM: refreshLabel = "MED";  refreshColor = INS_WARN;   break;
    case REFRESH_SLOW:   refreshLabel = "SLOW"; refreshColor = TFT_ORANGE; break;
  }
  drawSoftkeys_A2(refreshLabel, "SAVE", refreshColor, TFT_DARKGREEN);

  if (!snifferPortsActive) {
    const int cx = PANEL_X + PANEL_W / 2;
    const int cy = PANEL_B_Y - 3;
    tft.fillRoundRect(cx - 120, cy - 14, 240, 28, 4, KS.bg);
    tft.drawRoundRect(cx - 120, cy - 14, 240, 28, 4, INS_WARN);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(INS_WARN, KS.bg);
    tft.drawString("TAP PANEL TO ACTIVATE RS232", cx, cy, 2);
  }

  windowsDirty[0] = windowsDirty[1] = false;
}



void drawSnifferTopBar_A2() {
  // W układzie A tryb wyświetlania jest w nagłówkach paneli, a reszta w pasku statusu
  drawStatusBar_A2();
}

// ======================================================
// LEWY PANEL: 7 przycisków  MENU
// ======================================================
static void leftMenuKeyInfo(int i, const char*& label, const char*& sub, uint16_t& col) {
  static char baudSub[10];
  sub = nullptr;
  col = KS.text_primary;
  switch (i) {
    case 0:
      label = "MODE";
      sub = (displayModeA == DISP_HEX) ? "HEX" : (displayModeA == DISP_MIXED) ? "MIXED" : "ASCII";
      col = INS_CH_A;
      break;
    case 1:
      snprintf(baudSub, sizeof(baudSub), "%d", currentBaud);
      label = isBaudLocked() ? "LOCK" : "BAUD";
      sub = baudSub;
      col = isBaudLocked() ? INS_DIM : INS_WARN;
      break;
    case 2: label = "TEST";   sub = "CABLE"; break;
    case 3:
      label = "BRIDGE";
      sub = bridgeEnabled ? "ON" : "OFF";
      col = bridgeEnabled ? INS_OK : INS_DIM;
      break;
    case 4: label = "OSC";    sub = "SCOPE"; break;
    case 5: label = "CLS";    sub = "CLEAR"; col = INS_CH_B; break;
    default: label = "FRAME"; sub = "ANALYZ"; break;
  }
}

void drawLeftMenuKey(int i, bool pressed) {
  const char* label; const char* sub; uint16_t col;
  leftMenuKeyInfo(i, label, sub, col);
  const int yy = LEFT_MENU_Y0 + i * (LEFT_MENU_H + LEFT_MENU_SP);
  UI_DrawKey(LEFT_MENU_X, yy, LEFT_MENU_W, LEFT_MENU_H, label, col, pressed, sub);
}

void drawLeftMenu_A2() {
  for (int i = 0; i < 7; i++) drawLeftMenuKey(i, false);
}



// ======================================================
// STATUSBAR POD TOPBAREM — kolorowe liczniki bajtów
// ======================================================
// "chip" w pasku statusu: zaokrąglona ramka z tekstem, zwraca x za chipem
static int statusChip(int x, const char* txt, uint16_t col, bool filled) {
  // mały chip: czcionka 1 (8 px), wysokość 13, wyśrodkowany w pasku 0..21
  const int h = 13, y = (UI_STATUS_H - h) / 2;
  tft.setTextFont(1);
  int w = tft.textWidth(txt) + 8;
  if (filled) tft.fillRoundRect(x, y, w, h, 3, col);
  else {
    tft.fillRoundRect(x, y, w, h, 3, INS_STATUS_BG);
    tft.drawRoundRect(x, y, w, h, 3, col);
  }
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(filled ? TFT_BLACK : col, filled ? col : INS_STATUS_BG);
  tft.drawString(txt, x + w / 2, y + h / 2 + 1, 1);
  return x + w + 4;
}

static int recChipX = 0;   // pozycja chipa REC (migająca kropka)

void drawStatusBar_A2() {
  UI_DrawStatusFrame();

  char buf[40];
  int x = 2;

  // BAUD + format ramki
  snprintf(buf, sizeof(buf), "%d 8N1", currentBaud);
  x = statusChip(x, buf, INS_WARN, false);

  // Most sprzętowy A<->B
  x = statusChip(x, bridgeEnabled ? "MOST A<>B" : "MOST OFF",
                 bridgeEnabled ? INS_OK : INS_DIM, bridgeEnabled);

  // Nagrywanie
  if (isRecording) {
    uint32_t sec = reclog_session_ms() / 1000;
    uint32_t sz  = reclog_file_size(currentLogIndex);
    snprintf(buf, sizeof(buf), "  REC LOG%d %lu.%luk %02lu:%02lu", currentLogIndex + 1,
             (unsigned long)(sz / 1024), (unsigned long)((sz % 1024) * 10 / 1024),
             (unsigned long)(sec / 60 % 100), (unsigned long)(sec % 60));
  } else {
    snprintf(buf, sizeof(buf), "REC: LOG%d", currentLogIndex + 1);
  }
  recChipX = x;
  x = statusChip(x, buf, isRecording ? INS_ALARM : INS_DIM, isRecording);

  if (snifferFreeze) x = statusChip(x, "HOLD", INS_CH_B, true);

  // Liczniki bajtów – wyrównane do prawej
  tft.setTextFont(2);
  tft.setTextDatum(MR_DATUM);
  snprintf(buf, sizeof(buf), "B:%d", byteCountB);
  tft.setTextColor(INS_CH_B, KS.bg);
  tft.drawString(buf, SCREEN_W - 24, 12, 2);
  int wb = tft.textWidth(buf);
  snprintf(buf, sizeof(buf), "A:%d", byteCountA);
  tft.setTextColor(INS_CH_A, KS.bg);
  tft.drawString(buf, SCREEN_W - 24 - wb - 10, 12, 2);
}

// ===== GÓRNY STATUS BAR =====
void triggerStatusFlash() {
  drawStatusBar_A2();
}



// ======================================================
// PANEL A
// ======================================================
// Diody RX/TX w nagłówku panelu – rysowane tylko przy zmianie stanu
static int8_t ledState[2][2] = { { -1, -1 }, { -1, -1 } };

static void drawHeaderLed(int ch, int which, bool on, bool force) {
  if (!force && ledState[ch][which] == (int8_t)on) return;
  ledState[ch][which] = on;
  const int panelY = ch ? PANEL_B_Y : PANEL_A_Y;
  const int x = PANEL_X + PANEL_W - 60 + which * 30;   // RX, TX
  const int y = panelY + 1;
  const uint16_t onCol = which ? INS_ALARM : INS_OK;
  tft.fillRect(x, y, 28, PANEL_HDR_H - 3, KS.bg_panel_dark);
  tft.fillCircle(x + 5, y + 6, 4, on ? onCol : 0x18E3);
  tft.drawCircle(x + 5, y + 6, 4, on ? TFT_WHITE : INS_DIM);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(on ? onCol : INS_DIM, KS.bg_panel_dark);
  tft.drawString(which ? "TX" : "RX", x + 12, y + 7, 1);
}

static void drawPortPanel(int ch) {
  const int x = PANEL_X, y = ch ? PANEL_B_Y : PANEL_A_Y;
  const int w = PANEL_W, h = PANEL_H;
  const uint16_t cc = ch ? INS_CH_B : INS_CH_A;

  // ramka panelu
  tft.drawRect(x, y + PANEL_HDR_H, w, h - PANEL_HDR_H, INS_KEY_EDGE);

  // nagłówek
  tft.fillRect(x, y, w, PANEL_HDR_H, KS.bg_panel_dark);
  tft.fillRoundRect(x + 3, y + 2, 13, PANEL_HDR_H - 5, 2, cc);   // znaczek kanału
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_BLACK, cc);
  tft.drawString(ch ? "B" : "A", x + 10, y + 7, 1);

  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(cc, KS.bg_panel_dark);
  tft.drawString(ch ? "PORT B -> A" : "PORT A -> B", x + 22, y + 7, 1);

  DispMode m = ch ? displayModeB : displayModeA;
  const char* mt = (m == DISP_HEX) ? "HEX" : (m == DISP_MIXED) ? "MIX" : "ASCII";
  tft.setTextColor(INS_DIM, KS.bg_panel_dark);
  tft.drawString(mt, x + 100, y + 7, 1);

  // linia kanału pod całym nagłówkiem – rysowana PO tekście (tło tekstu jej nie przerywa)
  tft.fillRect(x, y + PANEL_HDR_H - 2, w, 2, cc);

  drawHeaderLed(ch, 0, false, true);
  drawHeaderLed(ch, 1, false, true);

  windowsDirty[ch] = true;
  redrawWindow(ch, y, 0);
}

void drawPortPanel_A() { drawPortPanel(0); }


// ======================================================
// PANEL B
// ======================================================
void drawPortPanel_B() { drawPortPanel(1); }



void drawDataGrid_A2(int x, int y, int w, int h) {
  const uint16_t gridColor = tft.color565(8, 36, 36);
  for (int i = 0; i <= w; i += 20) tft.drawFastVLine(x + i, y, h, gridColor);
  for (int j = 0; j <= h; j += SNIFFER_LINE_HEIGHT) tft.drawFastHLine(x, y + j, w, gridColor);
}



void drawWatermark(const char* text, int x, int y, int w, int h) {
  uint16_t wmColor = tft.color565(30, 30, 30);

  tft.setFreeFont(&FreeSansBold24pt7b);
  tft.setTextColor(wmColor, KS.bg);
  tft.setTextDatum(MC_DATUM);

  tft.drawString(text, x + w / 2, y + h / 2);

  tft.setTextFont(2);
}

void drawIndicatorsA() {
  unsigned long now = millis();
  if (rxA && now - lastRxA > 120) rxA = false;
  if (txA && now - lastTxA > 120) txA = false;
  drawHeaderLed(0, 0, rxA, false);
  drawHeaderLed(0, 1, txA, false);
}


void drawIndicatorsB() {
  unsigned long now = millis();
  if (rxB && now - lastRxB > 120) rxB = false;
  if (txB && now - lastTxB > 120) txB = false;
  drawHeaderLed(1, 0, rxB, false);
  drawHeaderLed(1, 1, txB, false);
}



//rysowanie diód
void drawIndicator(int x, int y, bool active, uint16_t color) {
  tft.fillCircle(x + 5, y + 5, 4, active ? color : 0x2104);
  tft.drawCircle(x + 5, y + 5, 4, INS_KEY_EDGE);
}


// Buforowanie danych z portów A/B
void addByteToBuffer(int port, uint8_t c) {
  if (port == 0) {
    if (portA_len < PORT_BUFFER_SIZE) portA_buffer[portA_len++] = c;
  } else {
    if (portB_len < PORT_BUFFER_SIZE) portB_buffer[portB_len++] = c;
  }
}


void sniffer_loop() {
  if (currentScreen != SCREEN_SNIFFER)
    return;


  // ------------------------------------------
  // RS232 AUTO DETECT ENGINE
  // ------------------------------------------
  if (rs232_auto_state() == AUTO_LISTENING) {
    rs232_auto_process();
  }


  static AutoDetectState lastAutoState = AUTO_IDLE;

  AutoDetectState st = rs232_auto_state();
  if (st != lastAutoState) {

    // tylko softkeys – overlay
    String refreshLabel = "MED";
    uint16_t refreshColor = TFT_YELLOW;

    switch (currentRefreshSpeed) {
      case REFRESH_FAST:
        refreshLabel = "FAST";
        refreshColor = TFT_GREEN;
        break;
      case REFRESH_MEDIUM:
        refreshLabel = "MED";
        refreshColor = TFT_YELLOW;
        break;
      case REFRESH_SLOW:
        refreshLabel = "SLOW";
        refreshColor = TFT_ORANGE;
        break;
    }

    drawSoftkeys_A2(refreshLabel.c_str(), "SAVE", refreshColor, TFT_DARKGREEN);

    lastAutoState = st;
  }


  // DEBUG: Sprawdzanie stanu portów
  // if (millis() - lastDebug > 5000) {
  //   Serial.printf("[DEBUG] snifferPortsActive=%d, currentScreen=%d\n",
  //                 snifferPortsActive, currentScreen);
  //   lastDebug = millis();
  // }

  // -----------------------------------------------------
  // 1. PORTY NIEAKTYWNE → NIE CZYTAMY UART,
  //    NIE RYSUJEMY DANYCH, ALE UI DZIAŁA NORMALNIE
  // -----------------------------------------------------
  if (!snifferPortsActive) {
    // REC-indicator i status mogą się odświeżać
    drawRecIndicator();

    unsigned long now = millis();
    if (now - lastStatusUpdate > 1000) {
      drawStatusBar_A2();
      lastStatusUpdate = now;
    }

    // DIODY RX/TX nie działają — bo porty wyłączone.
    return;
  }

  // ------------------------------------------
  // LONG PRESS → MARKER (FT6206)
  // ------------------------------------------
  if (ts.touched()) {

    if (touchHoldStart == 0) {
      touchHoldStart = millis();
      markerTriggered = false;
    }

    if (!markerTriggered && (millis() - touchHoldStart > MARKER_HOLD_MS)) {

      insertMarker();
      markerTriggered = true;
    }

  } else {
    touchHoldStart = 0;
    markerTriggered = false;
  }

  // -----------------------------------------------------
  // 2. PORTY AKTYWNE → DZIAŁA NORMALNY SNIFFER
  // -----------------------------------------------------

  // Odczyt UART
  sniffer_readPorts();

  // Rysowanie dancyh — jeśli nie FREEZE
  drawSnifferData();
  snifferLogService();

  // 3. Detekcja końca ramki (A4b)
  checkFrameGap();

  if (snifferFreeze)
    return;

  // Odrysuj panele tylko gdy są "brudne"
  redrawWindow(0, PANEL_A_Y, TFT_GREEN);
  redrawWindow(1, PANEL_B_Y, TFT_CYAN);

  // -----------------------------------------------------
  // REC-indicator
  // -----------------------------------------------------
  drawRecIndicator();

  // -----------------------------------------------------
  // STATUS BAR 1 Hz
  // -----------------------------------------------------
  unsigned long now = millis();
  if (now - lastStatusUpdate > 1000) {
    drawStatusBar_A2();
    lastStatusUpdate = now;
  }

  // -----------------------------------------------------
  // DIODY RX/TX
  // -----------------------------------------------------
  drawIndicatorsA();
  drawIndicatorsB();
}



void sniffer_handleTouch(int x, int y) {
  Serial.printf("[TOUCH] x=%d y=%d  screen=%d\n", x, y, currentScreen);

  // ============================================================
  // 1. TRYB READLOG → przechwytuje cały dotyk
  // ============================================================
  if (currentScreen == SCREEN_SNIFFER_READLOG) {
    readlog_handleTouch(x, y);
    return;
  }

  // ============================================================
  // 2. Jeśli to nie jest ekran sniffera – ignorujemy
  // ============================================================
  if (currentScreen != SCREEN_SNIFFER)
    return;

  // ============================================================
  // 3. AKTYWACJA PORTÓW — tylko kliknięcie w panelach danych
  // ============================================================
  if (!snifferPortsActive) {
    if (isInsideSnifferPanels(x, y)) {

      tft.fillRect(100, 110, 300, 32, KS.bg);
      tft.setTextDatum(MC_DATUM);
      tft.setTextFont(2);
      tft.setTextColor(TFT_GREEN, KS.bg);
      tft.drawString("ACTIVATING...", 240, 130);
      delay(300);
      tft.fillRect(180, 120, 120, 20, KS.bg);

      activateSnifferPorts();
      drawSnifferScreen_A2();
      return;
    }
  }

  // ============================================================
  // 4. SOFTKEYS
  // ============================================================
  const int skIdx = UI_SoftkeyIndexAt(x, y);   // wspólna geometria z rysowaniem
  if (skIdx >= 0) UI_FlashSoftkey(skIdx);       // wyraźne potwierdzenie dotyku

  auto hit = [&](int idx) {
    return skIdx == idx;
  };

  // ============================================================
  // SOFTKEY 0 : AUTO
  // ============================================================
  static uint32_t lastAutoTouch = 0;

  // if (hit(0)) {

  //   if (millis() - lastAutoTouch < 600) return;
  //   lastAutoTouch = millis();

  //   AutoDetectState st = rs232_auto_state();

  //   switch (st) {

  //     case AUTO_IDLE:
  //       baudManualLocked = true;
  //       rs232_auto_start();
  //       showAutoInfo("AUTO: listening...", TFT_ORANGE);
  //       break;

  //     case AUTO_LISTENING:
  //       rs232_auto_cancel();
  //       baudManualLocked = false;
  //       showAutoInfo("AUTO: cancelled", TFT_ORANGE);
  //       break;

  //     case AUTO_DETECTED: {
  //       RS232AutoResult r = rs232_auto_result();
  //       if (r.valid) {
  //         currentBaud = r.baud;
  //         SerialPortA.updateBaudRate(currentBaud);
  //         SerialPortB.updateBaudRate(currentBaud);
  //         showAutoInfo("AUTO: baud applied", TFT_GREEN);
  //       }
  //       rs232_auto_cancel();
  //       baudManualLocked = false;
  //       break;
  //     }

  //     case AUTO_TIMEOUT:
  //       showAutoInfo("AUTO: timeout", TFT_RED);
  //       rs232_auto_cancel();
  //       baudManualLocked = false;
  //       break;
  //   }

  //   // UI refresh (TYLKO to)
  //   drawLeftMenu_A2();
  //   drawSoftkeys_A2("MED", "SAVE", TFT_YELLOW, TFT_DARKGREEN);
  //   drawStatusBar_A2();
  //   return;
  // }
  if (hit(0)) {

    if (millis() - lastAutoTouch < 600) return;
    lastAutoTouch = millis();

    AutoDetectState st = rs232_auto_state();

    // ---------- START ----------
    if (st == AUTO_IDLE) {
      baudManualLocked = true;
      rs232_auto_start();

      drawAutoOverlay(
        "AUTO",
        "Detecting BAUD...",
        "",
        TFT_ORANGE);
      return;
    }

    // ---------- CANCEL ----------
    if (st == AUTO_LISTENING) {
      rs232_auto_cancel();
      baudManualLocked = false;
      drawSnifferScreen_A2();
      return;
    }
  }
  // ============================================================
  // SOFTKEY 1 : HOME
  // ============================================================
  if (hit(1)) {
    currentScreen = SCREEN_MAIN;
    drawMainMenu();
    return;
  }

  // ============================================================
  // SOFTKEY 2 : REFRESH SPEED
  // ============================================================
  if (hit(2)) {
    changeRefreshSpeed();
    drawSnifferScreen_A2();
    return;
  }

  // ============================================================
  // SOFTKEY 3 : REC / STOP
  // ============================================================
  if (hit(3)) {
    if (!isRecording) {
      if (!snifferPortsActive) activateSnifferPorts();
      // Krótkie naciśnięcie: zapis do bieżącego pliku (rotacja LOG1..5).
      // Przytrzymanie > 2 s: wybór pliku LOG1..LOG5.
      if (recKeyLongPress()) {
        int sel = recPickFile();
        if (sel < 0) { drawSnifferScreen_A2(); return; }   // ANULUJ
        reclog_select(sel);
      }
      reclog_start();
    } else {
      reclog_stop("STOP");
    }
    drawSnifferScreen_A2();
    {
      char m[40];
      if (isRecording) snprintf(m, sizeof(m), "REC -> LOG%d", currentLogIndex + 1);
      else             snprintf(m, sizeof(m), "ZAPISANO LOG%d (%lu kB)", currentLogIndex + 1,
                                (unsigned long)(reclog_file_size(currentLogIndex) / 1024));
      triggerStatusFlash(m, isRecording ? INS_ALARM : INS_OK, 500);
    }
    return;
  }

  // ============================================================
  // SOFTKEY 4 : READ LOG
  // ============================================================
  if (hit(4)) {
    logview_open(currentLogIndex);
    return;
  }

  // ============================================================
  // SOFTKEY 5 : FREEZE / RUN
  // ============================================================
  if (hit(5)) {

    snifferFreeze = !snifferFreeze;
    const char* rl = currentRefreshSpeed == REFRESH_FAST ? "FAST" :
                     currentRefreshSpeed == REFRESH_SLOW ? "SLOW" : "MED";
    uint16_t rc = currentRefreshSpeed == REFRESH_FAST ? INS_OK :
                  currentRefreshSpeed == REFRESH_SLOW ? TFT_ORANGE : INS_WARN;
    drawSoftkeys_A2(rl, "SAVE", rc, TFT_DARKGREEN);
    drawStatusBar_A2();
    if (!snifferFreeze) {               // po RUN odmaluj zaległe dane
      windowsDirty[0] = windowsDirty[1] = true;
    }
    return;
  }

  // ============================================================
  // 5. LEWY PANEL MENU
  // ============================================================
  {
    int i = LeftMenu_Hit(x, y);
    if (i >= 0) handleLeftMenuButton(i);
  }
}



int detectLogFileClick(int x, int y);
void drawLogFileSelectors();


// Pasek przewijania logu – tam trzymany palec działa ciągle (drag)






//--------------------------------------
// Efekt dotknięcia przycisku
//--------------------------------------
void flashLeftMenuButton(int idx, uint16_t flashColor = TFT_CYAN) {
  (void)flashColor;
  if (idx < 0 || idx > 6) return;
  drawLeftMenuKey(idx, true);
  delay(120);
  drawLeftMenuKey(idx, false);
}

void triggerStatusFlash(const String& msg, uint16_t color, uint16_t ms) {
  tft.fillRect(0, 0, SCREEN_W, UI_STATUS_H, color);
  tft.fillRect(0, UI_STATUS_H, SCREEN_W, 2, INS_STATUS_SEP);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_BLACK, color);
  tft.drawString(msg, SCREEN_W / 2, UI_STATUS_H / 2 + 1, 2);
  delay(ms);
  drawStatusBar_A2();  // przywraca normalny pasek
}


// ======================================================
// REC: przytrzymanie > 2 s = wybór pliku LOG1..LOG5
// ======================================================
static void snifferPumpBackground() {
  // podczas okien modalnych dane dalej płyną do buforów paneli
  if (!snifferPortsActive) return;
  bool fz = snifferFreeze;
  snifferFreeze = true;
  sniffer_readPorts();
  drawSnifferData();
  snifferFreeze = fz;
}

// Czeka, aż palec zostanie zdjęty z REC; true = trzymany ponad 2 s.
// Na klawiszu rośnie pasek postępu, po 2 s klawisz zmienia się na "WYBOR".
static bool recKeyLongPress() {
  int kx, ky, kw, kh;
  if (!UI_BezelKeyRect(3, kx, ky, kw, kh)) return false;
  const uint32_t t0 = millis();
  const uint32_t HOLD = 2000;
  int lastW = -1;
  uint32_t lastSeen = millis();
  while (true) {
    if (ts.touched()) lastSeen = millis();
    else if (millis() - lastSeen > 60) return false;      // puszczony – krótkie naciśnięcie
    uint32_t el = millis() - t0;
    int w = (int)((kw - 8) * (el > HOLD ? HOLD : el) / HOLD);
    if (w != lastW && el > 250) {                          // pasek dopiero po 0.25 s
      tft.fillRect(kx + 4, ky + kh - 6, w, 3, INS_ALARM);
      lastW = w;
    }
    if (el >= HOLD) break;
    snifferPumpBackground();
    delay(10);
  }
  UI_DrawKey(kx, ky, kw, kh, "WYBOR", INS_WARN, true, "PLIKU");
  // czekaj na zdjęcie palca (żeby dotyk nie trafił od razu w listę)
  uint32_t rel = millis();
  while (millis() - rel < 80) {
    if (ts.touched()) rel = millis();
    snifferPumpBackground();
    delay(10);
  }
  return true;
}

// Okno wyboru pliku. Zwraca 0..4 albo -1 (ANULUJ).
static int recPickFile() {
  const int x = PANEL_X, w = PANEL_W;
  const int y0 = PANEL_A_Y;
  const int rowH = 40, sp = 3;
  const int listY = y0 + 24;

  auto drawRow = [&](int i, bool pressed) {
    int y = listY + i * (rowH + sp);
    if (i == MAX_LOG_FILES) {
      UI_DrawKey(x + 4, y, w - 8, rowH - 8, "ANULUJ", KS.text_primary, pressed, nullptr);
      return;
    }
    char lab[12], sub[40];
    uint32_t sz = reclog_file_size(i);
    snprintf(lab, sizeof(lab), "LOG %d", i + 1);
    if (sz == 0) snprintf(sub, sizeof(sub), "pusty%s", i == currentLogIndex ? "  - biezacy" : "");
    else snprintf(sub, sizeof(sub), "%lu.%lu / %lu kB%s",
                  (unsigned long)(sz / 1024), (unsigned long)((sz % 1024) * 10 / 1024),
                  (unsigned long)(reclog_max_size() / 1024),
                  i == currentLogIndex ? "  - biezacy" : "");
    uint16_t acc = (i == currentLogIndex) ? INS_OK : INS_CH_A;
    const uint16_t bg = pressed ? acc : INS_KEY_BG;
    tft.fillRoundRect(x + 4, y, w - 8, rowH, 4, bg);
    tft.drawRoundRect(x + 4, y, w - 8, rowH, 4, pressed ? TFT_WHITE : INS_KEY_EDGE);
    if (!pressed) tft.fillRect(x + 6, y + 6, 3, rowH - 12, acc);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(pressed ? TFT_BLACK : acc, bg);
    tft.drawString(lab, x + 18, y + rowH / 2, 4);
    tft.setTextDatum(MR_DATUM);
    tft.setTextColor(pressed ? TFT_BLACK : KS.text_primary, bg);
    tft.drawString(sub, x + w - 14, y + rowH / 2 - 6, 2);
    // pasek zajętości pliku
    int bw = 120, bx = x + w - 14 - bw, by = y + rowH - 12;
    tft.drawRect(bx, by, bw, 5, pressed ? TFT_BLACK : INS_KEY_EDGE);
    int fw = (int)((uint64_t)(bw - 2) * (sz > reclog_max_size() ? reclog_max_size() : sz) / max<uint32_t>(1, reclog_max_size()));
    tft.fillRect(bx + 1, by + 1, fw, 3, pressed ? TFT_BLACK : INS_WARN);
  };

  // tło okna (na panelach A/B)
  tft.fillRect(x, y0, w, SCREEN_H - y0 - 2, KS.bg);
  tft.drawRect(x, y0, w, SCREEN_H - y0 - 2, INS_WARN);
  tft.fillRect(x, y0, w, 20, INS_WARN);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_BLACK, INS_WARN);
  tft.drawString("REC  -  WYBIERZ PLIK DO ZAPISU", x + w / 2, y0 + 10, 2);
  for (int i = 0; i <= MAX_LOG_FILES; i++) drawRow(i, false);

  const uint32_t t0 = millis();
  bool wasTouched = false;
  while (millis() - t0 < 15000) {                 // 15 s bez wyboru = anuluj
    snifferPumpBackground();
    bool t = ts.touched();
    if (t && !wasTouched) {
      TS_Point p = ts.getPoint();
      int tx = p.y, ty = 320 - p.x;
      if (tx >= x && tx < x + w && ty >= listY - 2) {
        int i = (ty - listY + sp / 2) / (rowH + sp);
        if (i > MAX_LOG_FILES) i = MAX_LOG_FILES;
        drawRow(i, true);
        delay(120);
        while (ts.touched()) delay(10);           // czekaj na puszczenie
        return (i == MAX_LOG_FILES) ? -1 : i;
      }
      if (tx >= BEZEL_X - 3) {                    // dotyk bezela = anuluj
        while (ts.touched()) delay(10);
        return -1;
      }
    }
    wasTouched = t;
    delay(15);
  }
  return -1;
}

// ------------------------------------------------------
// OBSŁUGA LEWEGO PANELU PRZYCISKÓW
// ------------------------------------------------------
void handleLeftMenuButton(int idx) {
  bool refreshNeeded = false;

  switch (idx) {
    // --------------------------------------------------
    // 0: MODE  (ASCII → HEX → MIXED)
    // --------------------------------------------------
    case 0:
      flashLeftMenuButton(idx, TFT_ORANGE);

      if (displayModeA == DISP_ASCII) {
        displayModeA = DISP_HEX;
        displayModeB = DISP_HEX;
      } else if (displayModeA == DISP_HEX) {
        displayModeA = DISP_MIXED;
        displayModeB = DISP_MIXED;
      } else {
        displayModeA = DISP_ASCII;
        displayModeB = DISP_ASCII;
      }

      refreshNeeded = true;
      break;

      // --------------------------------------------------
      // 1: BAUD RATE CHANGE
      // --------------------------------------------------
      // --------------------------------------------------
    // 1: BAUD RATE CHANGE
    // --------------------------------------------------
    case 1:  // BAUD
      {
        if (isBaudLocked()) {
          //showInfoPopup("BAUD LOCKED (AUTO)", TFT_ORANGE);
          triggerStatusFlash();
          break;
        }

        flashLeftMenuButton(idx, TFT_CYAN);

        baudIndex = (baudIndex + 1) % BAUD_COUNT;


        currentBaud = baudRates[baudIndex];

        SerialPortA.updateBaudRate(currentBaud);
        SerialPortB.updateBaudRate(currentBaud);

        drawStatusBar_A2();
        drawLeftMenuKey(1, false);   // podpis klawisza = aktualny baud
        break;
      }

    // --------------------------------------------------
    // 2: TEST KABLA PRO+ (WEJŚCIE DO MODUŁU)
    // --------------------------------------------------
    case 2:
      {
        flashLeftMenuButton(idx, TFT_ORANGE);

        // Reset stanu testu (nowy pomiar)
        currentScreen = SCREEN_CABLE;
        cabletest_reset();          // rysuje ekran i startuje pomiar

        return;  // KONIEC – nie odświeżamy sniffera!
      }

    // --------------------------------------------------
    // 3: BRIDGE ON/OFF
    // --------------------------------------------------
    case 3:
      flashLeftMenuButton(idx, TFT_GREEN);

      bridgeEnabled = !bridgeEnabled;
      passthrough_set(bridgeEnabled);   // sprzętowy mostek A<->B

      triggerStatusFlash(
        bridgeEnabled ? "BRIDGE: ON" : "BRIDGE: OFF",
        bridgeEnabled ? TFT_GREEN : TFT_RED);
      refreshNeeded = true;
      break;

      // --------------------------------------------------
      // 4: (opcjonalny przycisk)
      // --------------------------------------------------
    case 4:  // OSC PRO
      flashLeftMenuButton(idx, TFT_BLUE);

      autoOverlayActive = false;  // <<< KRYTYCZNE
      baudManualLocked = false;   // opcjonalnie

      osc_pro_activate();
      currentScreen = SCREEN_OSC_PRO;
      drawOscProScreen();
      return;





    // --------------------------------------------------
    // 5: CLEAR WINDOW
    // --------------------------------------------------
    case 5:
      flashLeftMenuButton(idx, TFT_RED);
      clearWindow(0);
      clearWindow(1);
      refreshNeeded = true;
      break;

    // --------------------------------------------------
    // 6: FRAME
    // --------------------------------------------------
    case 6:
      flashLeftMenuButton(idx, TFT_YELLOW);
      frame_open(SCREEN_SNIFFER);
      break;

    default:
      break;
  }

  // --------------------------------------------------
  // Odświeżanie tylko wtedy, gdy jesteśmy w snifferze
  // --------------------------------------------------
  if (refreshNeeded && currentScreen == SCREEN_SNIFFER)
    drawSnifferScreen_A2();
}




// =============== FUNKCJE ===============

void initDisplayWindows() {
  SNIFFER_MAX_LINES = MAX_LINES;
  for (int i = 0; i < MAX_LINES; i++) {
    memset(linesA[i], 0, MAX_LINE_LEN + 1);
    memset(linesB[i], 0, MAX_LINE_LEN + 1);
  }
  currentLineA = currentLineB = 0;
  posInLineA = posInLineB = 0;
  windowsDirty[0] = windowsDirty[1] = true;
}

// static inline void displayHexByte(uint8_t window, uint8_t b) {
//     const char hex[] = "0123456789ABCDEF";
//     displayByteWithScroll(window, hex[(b >> 4) & 0x0F]);
//     displayByteWithScroll(window, hex[b & 0x0F]);
//     displayByteWithScroll(window, ' ');   // separator
// }



void displayByteWithScroll(uint8_t data, int window, DispMode mode) {

  if (calibrationMode || testTouchMode)
    return;

  uint32_t now = millis();

  if (window == 0) {
    lastByteTimeA = now;
  } else {
    lastByteTimeB = now;
  }


  // ------------------------------------------------------
  //  Wybór bufora linii
  // ------------------------------------------------------
  char(*lines)[MAX_LINE_LEN + 1] = (window == 0) ? linesA : linesB;
  int* currentLine = (window == 0) ? &currentLineA : &currentLineB;
  int* posInLine = (window == 0) ? &posInLineA : &posInLineB;

  // Oddzielne flagi "nowa linia" dla A i B
  static bool newLinePendingA = false;
  static bool newLinePendingB = false;
  bool& newLinePending = (window == 0) ? newLinePendingA : newLinePendingB;

  char toAdd[12] = { 0 };
  int addLen = 0;

  // ------------------------------------------------------
  //  FORMATOWANIE DANYCH (A4a)
  // ------------------------------------------------------
  switch (mode) {

    // ---------- ASCII ----------
    case DISP_ASCII:
      if (data == '\n' || data == '\r') {
        newLinePending = true;
        break;
      }

      if (data >= 32 && data <= 126) {
        toAdd[0] = (char)data;
        addLen = 1;
      } else {
        sprintf(toAdd, ".");
        addLen = 1;
      }
      break;

    // ---------- HEX ----------
    case DISP_HEX:
      sprintf(toAdd, "%02X ", data);
      addLen = 3;
      break;

    // ---------- MIXED ----------
    case DISP_MIXED:
      if (data >= 32 && data <= 126) {
        toAdd[0] = (char)data;
        addLen = 1;
      } else {
        sprintf(toAdd, "%02X ", data);
        addLen = 3;
      }
      break;
  }

  // ------------------------------------------------------
  //  Jeśli linia zakończona → scroll + nowa linia
  // ------------------------------------------------------
  if (newLinePending || (*posInLine + addLen >= MAX_LINE_LEN)) {

    // Do logu trafia linia właśnie ZAKOŃCZONA (a nie ta, która wypada z ekranu)
    logCompletedLine(window, lines[*currentLine]);

    scrollWindowUp(window);

    *currentLine = MAX_LINES - 1;
    *posInLine = 0;
    memset(lines[*currentLine], 0, MAX_LINE_LEN + 1);

    newLinePending = false;
  }

  // ------------------------------------------------------
  // Dopisz dane do linii
  // ------------------------------------------------------
  if (addLen > 0) {
    strncpy(&lines[*currentLine][*posInLine], toAdd,
            MAX_LINE_LEN - *posInLine);

    *posInLine += addLen;
    lines[*currentLine][*posInLine] = '\0';

    windowsDirty[window] = true;
  }
}





void scrollWindowUp(int window) {
  char(*lines)[MAX_LINE_LEN + 1] = (window == 0) ? linesA : linesB;

  // --------------------------------------------
  // PRZESUNIĘCIE WSZYSTKICH LINII W GÓRĘ
  // --------------------------------------------
  for (int i = 0; i < MAX_LINES - 1; i++) {
    strcpy(lines[i], lines[i + 1]);
  }

  // --------------------------------------------
  // WYCZYŚĆ OSTATNIĄ LINIĘ
  // --------------------------------------------
  memset(lines[MAX_LINES - 1], 0, MAX_LINE_LEN + 1);

  // --------------------------------------------
  // RESET WSKAŹNIKÓW
  // --------------------------------------------
  if (window == 0) {
    currentLineA = MAX_LINES - 1;
    posInLineA = 0;
  } else {
    currentLineB = MAX_LINES - 1;
    posInLineB = 0;
  }

  windowsDirty[window] = true;
}


// ======================================================
// CZYSZCZENIE OKNA DANYCH (z zachowaniem siatki i watermarka)
// ======================================================
void clearWindow(int window) {
  // Wskaźnik na bufor linii (A lub B)
  char(*lines)[MAX_LINE_LEN + 1] = (window == 0) ? linesA : linesB;

  // Wyzeruj zawartość bufora tekstowego
  for (int i = 0; i < MAX_LINES; i++) {
    memset(lines[i], 0, MAX_LINE_LEN + 1);
  }

  // Zresetuj pozycje wskaźników zapisu
  if (window == 0) {
    currentLineA = 0;
    posInLineA = 0;
  } else {
    currentLineB = 0;
    posInLineB = 0;
  }

  // Ustaw flagę „brudne” (do natychmiastowego odświeżenia)
  windowsDirty[window] = true;

  // Wyznacz współrzędne panelu A / B
  int panelY = (window == 0) ? PANEL_A_Y : PANEL_B_Y;

  // Wywołaj natychmiastowe odrysowanie (z kratką i watermarkiem)
  redrawWindow(window, panelY, (window == 0) ? TFT_GREEN : TFT_CYAN);
}
void redrawWindow(int window, int panelY, uint16_t color) {
  (void)color;   // kolor kanału jest stały: A = cyjan, B = bursztyn
  if (!windowsDirty[window]) return;

  char(*lines)[MAX_LINE_LEN + 1] = (window == 0) ? linesA : linesB;
  const uint16_t cc = window ? INS_CH_B : INS_CH_A;

  // obszar danych: pod nagłówkiem, wewnątrz ramki
  const int innerX = PANEL_X + 1;
  const int innerY = panelY + PANEL_HDR_H;
  const int innerW = PANEL_W - 2;
  const int innerH = PANEL_H - PANEL_HDR_H - 1;

  tft.fillRect(innerX, innerY, innerW, innerH, KS.bg);
  drawDataGrid_A2(innerX, innerY, innerW, innerH);

  tft.setTextFont(1);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(cc, KS.bg);

  bool hasData = false;
  for (int i = 0; i < MAX_LINES; i++) {
    const char* text = lines[i];
    if (text[0] == 0) continue;
    hasData = true;
    tft.setCursor(innerX + 4, innerY + 2 + i * SNIFFER_LINE_HEIGHT);
    tft.print(text);
  }

  if (!hasData) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(tft.color565(40, 40, 40), KS.bg);
    tft.drawString(window ? "PORT B" : "PORT A",
                   innerX + innerW / 2, innerY + innerH / 2, 4);
  }

  windowsDirty[window] = false;
}


void drawSnifferInfoScreen() {
  tft.fillScreen(KS.bg);
  tft.setTextFont(2);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(KS.text_primary);

  int y = 40;

  tft.drawString("SNIFFER CONFIGURATION", 20, y);
  y += 30;

  tft.drawLine(20, y, 460, y, KS.btn_border);
  y += 20;

  // ---- Refresh speed ----
  String speedLabel;
  switch (currentRefreshSpeed) {
    case REFRESH_FAST: speedLabel = "FAST (0 ms)"; break;
    case REFRESH_MEDIUM: speedLabel = "MEDIUM (33 ms)"; break;
    case REFRESH_SLOW: speedLabel = "SLOW (100 ms)"; break;
  }

  tft.drawString("Refresh mode: " + speedLabel, 20, y);
  y += 25;

  // ---- Raw interval ----
  tft.drawString("Refresh interval: " + String(refreshInterval) + " ms", 20, y);
  y += 25;

  // ---- Settings changed ----
  tft.drawString("Pending changes: " + String(settingsModified ? "YES" : "NO"), 20, y);
  y += 30;

  // ---- If you store settings in SPIFFS ----
  if (SPIFFS.exists("/sniffer.cfg")) {
    tft.drawString("Config file: /sniffer.cfg", 20, y);
    y += 25;
  }

  // ---- Softkeys: BACK ONLY ----
  drawSoftkeys_A2("BACK", "", KS.text_primary, KS.text_primary);
}



void drawSnifferSavedScreen() {
  tft.fillScreen(KS.bg);
  tft.setTextFont(2);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(KS.text_primary);

  int y = 40;

  tft.drawString("SETTINGS SAVED", 20, y);
  y += 30;

  tft.drawLine(20, y, 460, y, KS.btn_border);
  y += 20;

  // pokaz prędkość odświeżania
  String speedLabel;
  switch (currentRefreshSpeed) {
    case REFRESH_FAST: speedLabel = "FAST (0 ms)"; break;
    case REFRESH_MEDIUM: speedLabel = "MED (33 ms)"; break;
    case REFRESH_SLOW: speedLabel = "SLOW (100 ms)"; break;
  }

  tft.drawString("Refresh speed: " + speedLabel, 20, y);
  y += 25;

  // interwał
  tft.drawString("Refresh interval: " + String(refreshInterval) + " ms", 20, y);
  y += 25;

  // czy zmodyfikowano
  tft.drawString("Settings stored: YES", 20, y);
  y += 25;

  if (SPIFFS.exists("/sniffer.cfg")) {
    tft.drawString("File: /sniffer.cfg OK", 20, y);
    y += 25;
  }

  // softkey → tylko BACK
  drawSoftkeys_A2("BACK", "", KS.text_primary, KS.text_primary);
}


void drawSnifferReadScreen() {
  tft.fillScreen(KS.bg);
  tft.setTextFont(2);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(KS.text_primary);

  int y = 40;

  tft.drawString("RECORDED LOG", 20, y);
  y += 30;
  tft.drawLine(20, y, 460, y, KS.btn_border);
  y += 20;

  File f = SPIFFS.open("/sniffer_record.log", FILE_READ);

  if (!f) {
    tft.drawString("Cannot open /sniffer_record.log", 20, y);
    drawSoftkeys_A2("BACK", "", KS.text_primary, KS.text_primary);
    return;
  }

  tft.setTextFont(1);
  tft.setTextColor(TFT_WHITE);

  char line[64];
  while (f.available() && y < 280) {
    int len = f.readBytesUntil('\n', line, sizeof(line) - 1);
    line[len] = 0;
    tft.drawString(line, 20, y);
    y += 14;
  }

  f.close();

  drawSoftkeys_A2("BACK", "", KS.text_primary, KS.text_primary);
}















// Przejście do następnego pliku (najstarszego) – jest czyszczony










// ============================================
// ROTACJA PLIKÓW (5 plików, limit 50kB)
// ============================================


// Zapis jednej ZAKOŃCZONEJ linii panelu A/B
void logCompletedLine(int window, const char* text) {
  // Nagrywanie działa teraz na surowych bajtach (rec_log.cpp) – nic do zrobienia.
  (void)window; (void)text;
}

// Wywoływane z sniffer_loop(): zapis na flash co 1 s zamiast po każdej linii
void snifferLogService() {
  reclog_service();
}

// STOP: dopisz niedokończone linie z ekranu i zamknij plik
void snifferStopRecording() {
  reclog_stop("STOP");
}
// ------------------------------
// DETECT LAST LOG FILE
// ------------------------------

// ------------------------------
// APPEND SESSION HEADER ON BOOT
// ------------------------------





















void drawRecIndicator() {
  // Stan nagrywania pokazuje chip "REC n/5" w pasku statusu.
  // Tu tylko miga kropka w chipie (1 Hz), żeby było widać, że zapis trwa.
  if (currentScreen != SCREEN_SNIFFER || !isRecording) return;
  static bool on = false;
  static uint32_t t = 0;
  if (millis() - t < 500) return;
  t = millis();
  on = !on;
  tft.fillCircle(recChipX + 6, 11, 2, on ? TFT_WHITE : INS_ALARM);  // w chipie REC
}

bool isInsideSnifferPanels(int x, int y) {
  // Panel A
  bool inPanelA = (x >= PANEL_X && x <= PANEL_X + PANEL_W && y >= PANEL_A_Y && y <= PANEL_A_Y + PANEL_H);

  // Panel B
  bool inPanelB = (x >= PANEL_X && x <= PANEL_X + PANEL_W && y >= PANEL_B_Y && y <= PANEL_B_Y + PANEL_H);

  Serial.printf("[PANEL_CHECK] x=%d y=%d, PANEL_A_Y=%d, PANEL_H=%d, inPanelA=%d, inPanelB=%d\n",
                x, y, PANEL_A_Y, PANEL_H, inPanelA, inPanelB);

  return inPanelA || inPanelB;
}

void checkFrameGap() {

  uint32_t now = millis();

  // -------- PORT A --------
  if (lastByteTimeA > 0 && (now - lastByteTimeA) > FRAME_GAP_MS && posInLineA > 0) {

    // wymuś nową linię
    displayByteWithScroll('\n', 0, displayModeA);
    lastByteTimeA = 0;
  }

  // -------- PORT B --------
  if (lastByteTimeB > 0 && (now - lastByteTimeB) > FRAME_GAP_MS && posInLineB > 0) {

    displayByteWithScroll('\n', 1, displayModeB);
    lastByteTimeB = 0;
  }
}

void insertMarker() {

  const char* marker = "=== MARKER ===";
  reclog_marker();

  // Wymuś nową linię w obu panelach
  displayByteWithScroll('\n', 0, displayModeA);
  displayByteWithScroll('\n', 1, displayModeB);

  // Wstaw tekst markera
  for (const char* p = marker; *p; p++) {
    displayByteWithScroll(*p, 0, displayModeA);
    displayByteWithScroll(*p, 1, displayModeB);
  }

  // Zakończ marker nową linią
  displayByteWithScroll('\n', 0, displayModeA);
  displayByteWithScroll('\n', 1, displayModeB);
}

void showInfoPopup(const char* msg, uint16_t color, uint16_t durationMs = 1000) {
  const int W = 260;
  const int H = 60;

  const int x = (SCREEN_W - W) / 2;
  const int y = (SCREEN_H - H) / 2;

  // tło okna
  tft.fillRoundRect(x, y, W, H, 8, KS.bg_panel_dark);

  // ramka
  tft.drawRoundRect(x, y, W, H, 8, color);

  // tekst
  tft.setTextDatum(MC_DATUM);
  tft.setTextFont(2);
  tft.setTextColor(color, KS.bg_panel_dark);
  tft.drawString(msg, SCREEN_W / 2, y + H / 2);

  // prosty timeout (blokujący – OK do komunikatów)
  delay(durationMs);

  // wyczyść okno (przywracamy tło)
  tft.fillRect(x, y, W, H, KS.bg);
}


// ===== AUTO INFO – ŚRODEK TFT =====
void showAutoInfo(const char* msg, uint16_t color, uint16_t ms) {
  const int w = 280;
  const int h = 60;
  const int x = (SCREEN_W - w) / 2;
  const int y = (SCREEN_H - h) / 2;

  tft.fillRoundRect(x, y, w, h, 8, KS.bg_panel_dark);
  tft.drawRoundRect(x, y, w, h, 8, color);

  tft.setTextDatum(MC_DATUM);
  tft.setTextFont(2);
  tft.setTextColor(color, KS.bg_panel_dark);
  tft.drawString(msg, x + w / 2, y + h / 2);

  delay(ms);

  tft.fillRoundRect(x, y, w, h, 8, KS.bg);
}

void drawAutoOverlay(const char* l1,
                     const char* l2,
                     const char* l3,
                     uint16_t color) {
  const int w = 280;
  const int h = 86;
  const int x = PANEL_X + (PANEL_W - w) / 2;  // okno AUTO nad panelami, nie zasłania bezela
  const int y = (SCREEN_H - h) / 2;

  tft.fillRoundRect(x, y, w, h, 8, KS.bg_panel_dark);
  tft.drawRoundRect(x, y, w, h, 8, color);

  tft.setTextDatum(MC_DATUM);
  tft.setTextFont(2);

  tft.setTextColor(color, KS.bg_panel_dark);
  tft.drawString(l1, x + w / 2, y + 18);

  tft.setTextColor(KS.text_primary, KS.bg_panel_dark);
  tft.drawString(l2, x + w / 2, y + 42);

  if (l3 && *l3) {
    tft.setTextColor(TFT_GREEN, KS.bg_panel_dark);
    tft.drawString(l3, x + w / 2, y + 64);
  }
}




void handleAutoDetectProcess() {
  static bool applied = false;
  static uint32_t autoDoneTime = 0;

  AutoDetectState st = rs232_auto_state();

  // =========================
  // WYKRYTO (A/B)
  // =========================
  if (st == AUTO_DETECTED && !applied) {

    AutoDetectDualResult dr = rs232_auto_dual_result();

    // ---------- OK: A == B ----------
    if (dr.ok) {

      currentBaud = dr.baudA;  // A == B
      uartSetBaudBoth(currentBaud);

      char l2[32], l3[32];
      snprintf(l2, sizeof(l2), "A: %lu  B: %lu", (unsigned long)dr.baudA, (unsigned long)dr.baudB);
      snprintf(l3, sizeof(l3), "SET: %d", currentBaud);

      drawAutoOverlay(
        "AUTO",
        l2,
        l3,
        TFT_GREEN);

      baudManualLocked = false;
      applied = true;
      autoOverlayActive = true;
      autoDoneTime = millis();
      return;
    }

    // ---------- MISMATCH ----------
    if (dr.mismatch) {

      char l2[32];
      snprintf(l2, sizeof(l2), "A:%lu  B:%lu", (unsigned long)dr.baudA, (unsigned long)dr.baudB);

      drawAutoOverlay(
        "AUTO",
        l2,
        "MISMATCH",
        TFT_RED);

      baudManualLocked = false;
      applied = true;
      autoOverlayActive = true;
      autoDoneTime = millis();
      return;
    }

    // ---------- PARTIAL ----------
    if (dr.partial) {
      // Nadaje tylko jedna strona – jej prędkość obowiązuje dla obu portów
      currentBaud = dr.baudA ? dr.baudA : dr.baudB;
      uartSetBaudBoth(currentBaud);

      char l2[32], l3[32];
      snprintf(l2, sizeof(l2), "A:%lu  B:%lu", (unsigned long)dr.baudA, (unsigned long)dr.baudB);
      snprintf(l3, sizeof(l3), "SET: %d (1 port)", currentBaud);

      drawAutoOverlay(
        "AUTO",
        l2,
        l3,
        TFT_ORANGE);

      baudManualLocked = false;
      applied = true;
      autoOverlayActive = true;
      autoDoneTime = millis();
      return;
    }
  }

  // =========================
  // TIMEOUT
  // =========================
  if (st == AUTO_TIMEOUT && !applied) {

    drawAutoOverlay(
      "AUTO",
      "Detect timeout",
      "",
      TFT_RED);

    baudManualLocked = false;
    applied = true;
    autoOverlayActive = true;
    autoDoneTime = millis();
    return;
  }

  // =========================
  // ZAMKNIĘCIE OVERLAY
  // =========================
  if (applied && millis() - autoDoneTime > AUTO_SHOW_RESULT_MS) {

    rs232_auto_cancel();

    applied = false;
    autoOverlayActive = false;

    drawSnifferScreen_A2();  // pełny redraw po AUTO
  }
}
