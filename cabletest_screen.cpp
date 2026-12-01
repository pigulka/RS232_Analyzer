// =====================================================================
//  TEST KABLA – styl "A" (przyrząd), z animacją przepływu danych
// ---------------------------------------------------------------------
//   [status: TEST KABLA | baud | krok | CIAGLY]
//   PORT A  ==== TX -> RX ====>  PORT B        | TEST
//           <=== RX <- TX =====                | CIAGLY
//   (pętle A/B – wtyk loopback)                | BACK
//   prędkości: 9600 ... 230400 (A>B / B>A)     | HOME
//   werdykt + jakość + maks. prędkość
//
//  Kroki: A->B, B->A, pętla A, pętla B (32 bajty wzorca, liczone trafienia),
//  potem próba prędkości 9600..230400 w obu kierunkach.
//  Na czas testu mostek sprzętowy jest odłączony (test sam nadaje).
// =====================================================================
#include "cabletest_screen.h"
#include "app_screens.h"
#include "UI_ProTheme.h"
#include "UI_ProDraw.h"
#include "layout_const.h"
#include "sniffer_screen.h"
#include "passthrough.h"
#include "capture.h"

extern int snifferSoftkeyOffsetX;
extern int currentBaud;
extern HardwareSerial SerialPortA;
extern HardwareSerial SerialPortB;
extern bool snifferPortsActive;
extern void activateSnifferPorts();

CableTestResult CT;
uint8_t  scan_progress = 0;
uint32_t scan_lastUpdate = 0;
bool     cabletest_done = false;

// ---------------- parametry testu ----------------
static const int PAT_N = 32;
static uint8_t   pat[PAT_N];
static const long SWEEP[] = { 9600, 19200, 38400, 57600, 115200, 230400 };
static const int  SWEEP_N = 6;

enum Path { P_AB = 0, P_BA, P_LA, P_LB, P_N };
enum Step { S_IDLE = 0, S_PATH, S_SWEEP, S_DONE };

static Step     step = S_IDLE;
static int      curPath = 0;          // aktualnie testowana ścieżka
static int      curSweep = 0;         // indeks prędkości
static uint32_t stepT0 = 0;
static int      pathOk[P_N];          // trafione bajty (−1 = nie testowano)
static int8_t   sweepRes[2][SWEEP_N]; // −1 nie testowano, 0 błąd, 1 OK
static bool     continuous = false;
static uint32_t runs = 0, runsBad = 0;
static uint32_t doneAt = 0;
static bool     paused = false;       // mostek odłączony przez test

// ---------------- geometria ----------------
static const int W = BEZEL_X - 4;     // 400
static const int CA_X = 8,   CA_W = 74;      // złącze A
static const int CB_X = W - 8 - 74, CB_W = 74;
static const int C_Y = 34,   C_H = 112;
static const int Y_AB = 62;           // przewód A.TX -> B.RX
static const int Y_BA = 118;          // przewód B.TX -> A.RX
static const int PIN_AX = CA_X + CA_W;       // prawa krawędź złącza A
static const int PIN_BX = CB_X;              // lewa krawędź złącza B
static const int SW_Y = 156;          // tabela prędkości
static const int RES_Y = 222;         // werdykt

// ---------------- pomocnicze ----------------
static void buildPattern() {
  static const uint8_t head[] = { 0x55, 0xAA, 0x00, 0xFF, 0x0F, 0xF0, 0x01, 0x80 };
  for (int i = 0; i < PAT_N; i++) pat[i] = i < 8 ? head[i] : (uint8_t)(i * 37 + 11);
}

static void drainBoth() {
  while (SerialPortA.available()) SerialPortA.read();
  while (SerialPortB.available()) SerialPortB.read();
}

// wysyła wzorzec z tx, zwraca liczbę poprawnie odebranych bajtów na rx
static int runPath(HardwareSerial& tx, HardwareSerial& rx, long baud) {
  drainBoth();
  tx.write(pat, PAT_N);
  const uint32_t tmo = (uint32_t)((PAT_N * 10ULL * 1000000ULL) / baud) + 25000;
  const uint32_t t0 = micros();
  int got = 0, ok = 0;
  while (micros() - t0 < tmo && got < PAT_N) {
    if (rx.available()) {
      uint8_t b = rx.read();
      if (b == pat[got]) ok++;
      got++;
    }
  }
  tx.flush();
  return ok;
}

static void setBaudBoth(long b) {
  SerialPortA.updateBaudRate(b);
  SerialPortB.updateBaudRate(b);
  delay(2);
}

static void testBegin() {
  if (!snifferPortsActive) activateSnifferPorts();
  passthrough_pause();
  capture_detach();
  paused = true;
}

static void testEnd() {
  if (!paused) return;
  setBaudBoth(currentBaud);
  drainBoth();
  capture_attach_A();
  capture_attach_B();
  capture_flush();
  passthrough_resume();
  paused = false;
}

static uint16_t pathColor(int p) {
  if (pathOk[p] < 0) return INS_KEY_EDGE;
  if (pathOk[p] == PAT_N) return INS_OK;
  return pathOk[p] > 0 ? INS_WARN : INS_ALARM;
}

// ---------------- rysowanie ----------------
static int chip(int x, const char* txt, uint16_t col, bool filled) {
  const int h = 13, y = (UI_STATUS_H - h) / 2;
  tft.setTextFont(1);
  int w = tft.textWidth(txt) + 8;
  if (filled) tft.fillRoundRect(x, y, w, h, 3, col);
  else { tft.fillRoundRect(x, y, w, h, 3, INS_STATUS_BG); tft.drawRoundRect(x, y, w, h, 3, col); }
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(filled ? TFT_BLACK : col, filled ? col : INS_STATUS_BG);
  tft.drawString(txt, x + w / 2, y + h / 2 + 1, 1);
  return x + w + 4;
}

static void drawStatus() {
  UI_DrawStatusFrame();
  char b[32];
  int x = 2;
  x = chip(x, "TEST KABLA", KS.text_primary, true);
  snprintf(b, sizeof(b), "%d 8N1", currentBaud);
  x = chip(x, b, INS_WARN, false);
  const char* st = step == S_PATH ? "TEST..." : step == S_SWEEP ? "PREDKOSC..." : step == S_DONE ? "GOTOWE" : "GOTOWY";
  x = chip(x, st, step == S_DONE ? INS_OK : INS_CH_A, step == S_PATH || step == S_SWEEP);
  if (continuous) {
    snprintf(b, sizeof(b), "CIAGLY %lu/%lu bl", (unsigned long)runs, (unsigned long)runsBad);
    x = chip(x, b, runsBad ? INS_ALARM : INS_OK, false);
  }
}

static void drawConnector(int x, const char* name, uint16_t cc, bool left) {
  tft.fillRoundRect(x, C_Y, CA_W, C_H, 8, INS_KEY_BG);
  tft.drawRoundRect(x, C_Y, CA_W, C_H, 8, cc);
  tft.drawRoundRect(x + 1, C_Y + 1, CA_W - 2, C_H - 2, 7, INS_KEY_EDGE);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(cc, INS_KEY_BG);
  tft.drawString(name, x + CA_W / 2, C_Y + C_H / 2, 2);
  tft.setTextColor(INS_DIM, INS_KEY_BG);
  tft.drawString("DB9", x + CA_W / 2, C_Y + C_H / 2 + 14, 1);
  // piny
  const int px = left ? x + CA_W : x;
  const int tx_y = left ? Y_AB : Y_BA;
  const int rx_y = left ? Y_BA : Y_AB;
  tft.fillCircle(px, tx_y, 5, cc);
  tft.fillCircle(px, rx_y, 5, INS_DIM);
  tft.setTextColor(KS.text_primary, INS_KEY_BG);
  tft.setTextDatum(left ? MR_DATUM : ML_DATUM);
  tft.drawString("TX", left ? px - 9 : px + 9, tx_y, 1);
  tft.drawString("RX", left ? px - 9 : px + 9, rx_y, 1);
}

// przewód między złączami, z etykietą wyniku
static void drawWire(int p) {
  const int y = (p == P_AB) ? Y_AB : Y_BA;
  const int x0 = PIN_AX + 7, x1 = PIN_BX - 7;
  tft.fillRect(x0, y - 12, x1 - x0, 24, KS.bg);
  const uint16_t c = pathColor(p);
  tft.fillRect(x0, y - 1, x1 - x0, 3, c);
  // strzałka kierunku
  if (p == P_AB) tft.fillTriangle(x1 - 8, y - 6, x1 - 8, y + 6, x1, y, c);
  else           tft.fillTriangle(x0 + 8, y - 6, x0 + 8, y + 6, x0, y, c);
  char b[24];
  if (pathOk[p] < 0) snprintf(b, sizeof(b), p == P_AB ? "A -> B" : "B -> A");
  else snprintf(b, sizeof(b), "%s  %d/%d", p == P_AB ? "A -> B" : "B -> A", pathOk[p], PAT_N);
  tft.setTextDatum(BC_DATUM);
  tft.setTextColor(pathOk[p] < 0 ? INS_DIM : c, KS.bg);
  tft.drawString(b, (x0 + x1) / 2, y - 4, 1);
}

// pętla (loopback) przy złączu – łuk między TX i RX
static void drawLoop(int p) {
  const bool a = (p == P_LA);
  const int xb = a ? PIN_AX + 14 : PIN_BX - 14;
  const int dir = a ? 1 : -1;
  const int ya = Y_AB + 10, yb = Y_BA - 10;
  tft.fillRect(a ? xb - 2 : xb - 24, ya - 2, 27, yb - ya + 4, KS.bg);
  if (pathOk[p] < 0 && step != S_PATH) return;     // nietestowana – nie rysuj
  const uint16_t c = pathOk[p] < 0 ? INS_KEY_EDGE : (pathOk[p] == PAT_N ? INS_OK : INS_ALARM);
  tft.drawFastVLine(xb + dir * 14, ya + 6, yb - ya - 12, c);
  tft.drawFastHLine(a ? xb : xb - 14, ya + 6, 14, c);
  tft.drawFastHLine(a ? xb : xb - 14, yb - 6, 14, c);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(c, KS.bg);
  tft.drawString(pathOk[p] == PAT_N ? "OK" : (pathOk[p] < 0 ? "?" : "--"), xb + dir * 6, (ya + yb) / 2, 1);
}

// animacja: "pakiety" płynące po przewodzie
static void animPath(int p, float t) {
  if (p == P_AB || p == P_BA) {
    const int y = (p == P_AB) ? Y_AB : Y_BA;
    const int x0 = PIN_AX + 7, x1 = PIN_BX - 7;
    const uint16_t cc = (p == P_AB) ? INS_CH_A : INS_CH_B;
    tft.fillRect(x0, y - 4, x1 - x0, 9, KS.bg);
    tft.drawFastHLine(x0, y, x1 - x0, INS_KEY_EDGE);
    for (int k = 0; k < 4; k++) {
      float f = t * 1.6f - k * 0.18f;
      if (f < 0 || f > 1) continue;
      int x = (p == P_AB) ? x0 + (int)(f * (x1 - x0)) : x1 - (int)(f * (x1 - x0));
      tft.fillCircle(x, y, 4 - k / 2, k == 0 ? TFT_WHITE : cc);
    }
  } else {
    // pętla – pulsujący łuk
    const bool a = (p == P_LA);
    const int xb = a ? PIN_AX + 14 : PIN_BX - 14;
    const int dir = a ? 1 : -1;
    const uint16_t cc = ((int)(t * 8) & 1) ? (a ? INS_CH_A : INS_CH_B) : INS_KEY_EDGE;
    tft.drawFastVLine(xb + dir * 14, Y_AB + 16, Y_BA - Y_AB - 32, cc);
    tft.drawFastHLine(a ? xb : xb - 14, Y_AB + 16, 14, cc);
    tft.drawFastHLine(a ? xb : xb - 14, Y_BA - 16, 14, cc);
  }
}

static void drawSweep() {
  const int x0 = 74, cw = (W - 6 - x0) / SWEEP_N, ch = 18;
  tft.fillRect(0, SW_Y - 2, W, 2 * ch + 22, KS.bg);
  tft.setTextFont(1);
  tft.setTextDatum(MC_DATUM);
  for (int i = 0; i < SWEEP_N; i++) {
    char b[10];
    if (SWEEP[i] >= 1000) snprintf(b, sizeof(b), "%ldk", SWEEP[i] / 1000); else snprintf(b, sizeof(b), "%ld", SWEEP[i]);
    tft.setTextColor(INS_DIM, KS.bg);
    tft.drawString(b, x0 + i * cw + cw / 2, SW_Y + 4, 1);
  }
  for (int r = 0; r < 2; r++) {
    const int y = SW_Y + 12 + r * (ch + 3);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(r ? INS_CH_B : INS_CH_A, KS.bg);
    tft.drawString(r ? "B > A" : "A > B", 6, y + ch / 2, 2);
    for (int i = 0; i < SWEEP_N; i++) {
      const int8_t v = sweepRes[r][i];
      const bool now = (step == S_SWEEP && i == curSweep);
      uint16_t c = v < 0 ? (now ? INS_WARN : INS_KEY_BG) : (v ? INS_OK : INS_ALARM);
      tft.fillRoundRect(x0 + i * cw + 1, y, cw - 3, ch, 3, c);
      if (v >= 0) {
        tft.setTextDatum(MC_DATUM);
        tft.setTextColor(TFT_BLACK, c);
        tft.drawString(v ? "OK" : "BLAD", x0 + i * cw + cw / 2, y + ch / 2 + 1, 1);
      }
    }
  }
}

static void verdict(char* v, size_t vn, char* d, size_t dn, uint16_t& col, int& quality, long& maxBaud) {
  const bool ab = pathOk[P_AB] == PAT_N, ba = pathOk[P_BA] == PAT_N;
  const bool la = pathOk[P_LA] == PAT_N, lb = pathOk[P_LB] == PAT_N;
  int sum = 0;
  for (int p = 0; p < P_N; p++) sum += max(0, pathOk[p]);
  maxBaud = 0;
  for (int i = 0; i < SWEEP_N; i++)
    if (sweepRes[0][i] == 1 && sweepRes[1][i] == 1) maxBaud = SWEEP[i];

  if (ab && ba) {
    snprintf(v, vn, "KROSOWY  OK");
    snprintf(d, dn, "null-modem 2-3 / 3-2, dane przechodza w obie strony");
    col = INS_OK;
    quality = (pathOk[P_AB] + pathOk[P_BA]) * 100 / (2 * PAT_N);
  } else if (ab || ba) {
    snprintf(v, vn, "USZKODZONY");
    snprintf(d, dn, "dziala tylko %s - sprawdz zyle %s", ab ? "A->B" : "B->A",
             ab ? "pin 3 B -> pin 2 A" : "pin 3 A -> pin 2 B");
    col = INS_ALARM;
    quality = 50;
  } else if (la || lb) {
    snprintf(v, vn, "LOOPBACK");
    snprintf(d, dn, "wtyk petli na porcie %s%s%s", la ? "A" : "", la && lb ? " i " : "", lb ? "B" : "");
    col = INS_CH_A;
    quality = (max(0, pathOk[P_LA]) + max(0, pathOk[P_LB])) * 100 / (2 * PAT_N);
  } else if (sum > 0) {
    snprintf(v, vn, "ZAKLOCENIA");
    snprintf(d, dn, "dane przechodza z bledami - kabel/masa/predkosc");
    col = INS_WARN;
    quality = sum * 100 / (4 * PAT_N);
  } else {
    snprintf(v, vn, "BRAK DANYCH");
    snprintf(d, dn, "kabel prosty 1:1 (2-2, 3-3) albo brak kabla");
    col = INS_ALARM;
    quality = 0;
  }
}

static void drawResult() {
  tft.fillRect(0, RES_Y, W, SCREEN_H - RES_Y, KS.bg);
  tft.drawFastHLine(4, RES_Y, W - 8, INS_KEY_EDGE);
  if (step != S_DONE) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(INS_DIM, KS.bg);
    tft.drawString(step == S_IDLE ? "Podlacz kabel A <-> B i nacisnij TEST" : "trwa pomiar...",
                   W / 2, RES_Y + 40, 2);
    return;
  }
  char v[24], d[64];
  uint16_t col; int q; long mb;
  verdict(v, sizeof(v), d, sizeof(d), col, q, mb);
  CT.quality = q;
  CT.cableType = v;
  CT.fault = d;

  tft.fillRoundRect(6, RES_Y + 6, W - 12, 34, 5, col);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_BLACK, col);
  tft.drawString(v, W / 2, RES_Y + 24, 4);
  tft.setTextColor(KS.text_primary, KS.bg);
  tft.drawString(d, W / 2, RES_Y + 52, 1);

  // pasek jakości
  char b[40];
  tft.setTextDatum(ML_DATUM);
  tft.drawString("JAKOSC", 8, RES_Y + 72, 1);
  tft.drawRect(52, RES_Y + 66, 150, 12, INS_KEY_EDGE);
  tft.fillRect(54, RES_Y + 68, 146 * q / 100, 8, q >= 100 ? INS_OK : q >= 50 ? INS_WARN : INS_ALARM);
  snprintf(b, sizeof(b), "%d%%", q);
  tft.drawString(b, 208, RES_Y + 72, 1);
  if (mb) snprintf(b, sizeof(b), "MAX %ld Bd", mb);
  else    snprintf(b, sizeof(b), "MAX: -");
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(mb ? INS_OK : INS_DIM, KS.bg);
  tft.drawString(b, W - 8, RES_Y + 72, 2);
  if (continuous) {
    snprintf(b, sizeof(b), "pomiar ciagly: %lu przebiegow, %lu z bledem", (unsigned long)runs, (unsigned long)runsBad);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(runsBad ? INS_ALARM : INS_DIM, KS.bg);
    tft.drawString(b, W / 2, RES_Y + 88, 1);
  }
}

static void drawDiagram() {
  tft.fillRect(0, UI_STATUS_H + 4, W, SW_Y - UI_STATUS_H - 6, KS.bg);
  drawConnector(CA_X, "PORT A", INS_CH_A, true);
  drawConnector(CB_X, "PORT B", INS_CH_B, false);
  drawWire(P_AB);
  drawWire(P_BA);
  drawLoop(P_LA);
  drawLoop(P_LB);
}

void drawCabletestScreen_PROPLUS() {
  UI_LeftMenuEnabled = false;
  UI_TopBarEnabled   = false;
  UI_LayoutSoftkeys(480);
  tft.fillScreen(KS.bg);
  drawStatus();
  drawDiagram();
  drawSweep();
  drawResult();
  snifferSoftkeyOffsetX = BEZEL_X;
  drawSoftkeys_A2(step == S_PATH || step == S_SWEEP ? "STOP" : "TEST",
                  continuous ? "CIAGLY" : "1 RAZ",
                  step == S_PATH || step == S_SWEEP ? INS_ALARM : INS_OK,
                  continuous ? INS_WARN : INS_DIM);
}

// ---------------- sterowanie ----------------
static void startRun(bool full) {
  buildPattern();
  for (int p = 0; p < P_N; p++) pathOk[p] = -1;
  if (full) for (int r = 0; r < 2; r++) for (int i = 0; i < SWEEP_N; i++) sweepRes[r][i] = -1;
  curPath = 0;
  curSweep = 0;
  step = S_PATH;
  stepT0 = millis();
  testBegin();
  drawCabletestScreen_PROPLUS();
}

void cabletest_reset() {
  testEnd();
  step = S_IDLE;
  for (int p = 0; p < P_N; p++) pathOk[p] = -1;
  for (int r = 0; r < 2; r++) for (int i = 0; i < SWEEP_N; i++) sweepRes[r][i] = -1;
  runs = runsBad = 0;
  scan_progress = 0;
  cabletest_done = false;
  CT = CableTestResult();
  // test startuje sam po wejściu
  startRun(true);
}

void cabletest_loop() {
  const uint32_t now = millis();

  if (step == S_PATH) {
    const uint32_t ANIM = continuous ? 220 : 520;
    float t = (now - stepT0) / (float)ANIM;
    if (t < 1.0f) { animPath(curPath, t); return; }
    // właściwy pomiar
    switch (curPath) {
      case P_AB: pathOk[P_AB] = runPath(SerialPortA, SerialPortB, currentBaud); break;
      case P_BA: pathOk[P_BA] = runPath(SerialPortB, SerialPortA, currentBaud); break;
      case P_LA: pathOk[P_LA] = runPath(SerialPortA, SerialPortA, currentBaud); break;
      case P_LB: pathOk[P_LB] = runPath(SerialPortB, SerialPortB, currentBaud); break;
    }
    if (curPath <= P_BA) drawWire(curPath); else drawLoop(curPath);
    scan_progress = (curPath + 1) * 15;
    curPath++;
    stepT0 = now;
    if (curPath >= P_N) {
      // próba prędkości tylko w trybie jednorazowym i gdy coś przechodzi A<->B
      if (!continuous && (pathOk[P_AB] > 0 || pathOk[P_BA] > 0)) {
        step = S_SWEEP;
        curSweep = 0;
      } else {
        step = S_DONE;
      }
      drawStatus();
      drawSweep();
    }
    return;
  }

  if (step == S_SWEEP) {
    if (now - stepT0 < 120) return;          // krótka pauza = widoczna animacja
    stepT0 = now;
    setBaudBoth(SWEEP[curSweep]);
    sweepRes[0][curSweep] = runPath(SerialPortA, SerialPortB, SWEEP[curSweep]) == PAT_N;
    sweepRes[1][curSweep] = runPath(SerialPortB, SerialPortA, SWEEP[curSweep]) == PAT_N;
    curSweep++;
    scan_progress = 60 + curSweep * 40 / SWEEP_N;
    if (curSweep >= SWEEP_N) step = S_DONE;
    drawSweep();
    if (step == S_DONE) drawStatus();
    return;
  }

  if (step == S_DONE && !cabletest_done) {
    cabletest_done = true;
    scan_progress = 100;
    testEnd();
    runs++;
    if (!(pathOk[P_AB] == PAT_N && pathOk[P_BA] == PAT_N) &&
        !(pathOk[P_LA] == PAT_N || pathOk[P_LB] == PAT_N)) runsBad++;
    CT.ab_ok = pathOk[P_AB] == PAT_N;
    CT.ba_ok = pathOk[P_BA] == PAT_N;
    CT.loopA_ok = pathOk[P_LA] == PAT_N;
    CT.loopB_ok = pathOk[P_LB] == PAT_N;
    doneAt = now;
    drawCabletestScreen_PROPLUS();
    Serial.printf("[CABLE] A>B %d/%d  B>A %d/%d  LA %d  LB %d  -> %s\n",
                  pathOk[P_AB], PAT_N, pathOk[P_BA], PAT_N, pathOk[P_LA], pathOk[P_LB], CT.cableType.c_str());
    return;
  }

  // tryb ciągły: kolejny przebieg co 1.5 s (szukanie przerw przy poruszaniu kablem)
  if (step == S_DONE && continuous && now - doneAt > 1500) {
    cabletest_done = false;
    startRun(false);
  }
}

static void leave() {
  testEnd();
  step = S_IDLE;
  continuous = false;
}

void cabletest_handleTouch(int x, int y) {
  int soft = UI_CheckSoftkeys(x, y);
  if (soft > 0) UI_FlashSoftkey(soft - 1);

  if (soft == 1) {                 // BACK
    leave();
    currentScreen = SCREEN_SNIFFER;
    drawSnifferScreen_A2();
    return;
  }
  if (soft == 2) {                 // HOME
    leave();
    currentScreen = SCREEN_MAIN;
    drawMainMenu();
    return;
  }
  if (soft == 3) {                 // TEST / STOP
    if (step == S_PATH || step == S_SWEEP) {
      testEnd();
      step = S_DONE;
      cabletest_done = true;
      continuous = false;
      drawCabletestScreen_PROPLUS();
    } else {
      cabletest_done = false;
      runs = runsBad = 0;
      startRun(true);
    }
    return;
  }
  if (soft == 4) {                 // CIAGLY / 1 RAZ
    continuous = !continuous;
    runs = runsBad = 0;
    if (continuous && step != S_PATH && step != S_SWEEP) { cabletest_done = false; startRun(false); }
    else drawCabletestScreen_PROPLUS();
    return;
  }
}
