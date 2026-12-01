// =====================================================================
//  FRAME ANALYZER – styl "A" (przyrząd)
// ---------------------------------------------------------------------
//  [status: FRAME | baud | RUN/STOP | LIVE | GAP | FILTR | licznik]
//  lista ramek (#, kier., dł., przerwa, typ) | szczegóły ramki:      | RUN/STOP
//  przeciąganie = przewijanie,               |  czas, trwanie, przerwa| LIVE
//  dotknięcie = wybór (tryb ręczny),         |  typ + dekoder Modbus  | DIFF
//  nagłówek listy = filtr ALL/A/B            |  zrzut HEX + ASCII     | GAP
//                                            |  (różnice = żółte)     | CLEAR
//                                                                     | BACK
//  Ramka = bajty jednego kierunku bez przerwy dłuższej niż GAP.
//  Czasy liczone z czasów odbioru bajtów (capture.cpp), nie z pętli UI.
// =====================================================================
#include "frame_screen.h"
#include "capture.h"
#include "UI_ProDraw.h"
#include "UI_ProTheme.h"
#include "layout_const.h"
#include "app_screens.h"
#include <TFT_eSPI.h>
#include <HardwareSerial.h>
#include <string.h>
#include "proto_decode.h"

extern TFT_eSPI tft;
extern AppScreen currentScreen;
extern int currentBaud;
extern bool snifferPortsActive;
extern void activateSnifferPorts();
extern void drawMainMenu();
extern void drawSnifferScreen_A2();

// ---------------- zmienne zgodne ze starym API ----------------
FrameData frameBuffer[MAX_FRAMES];
int  frameCount = 0;
int  selectedFrame = -1;
int  frameScrollOffset = 0;
bool frameHexView = true;
int  dataScrollOffset = 0;
bool autoScrollEnabled = true;
bool autoFrameSelect = true;
bool frameDetailsDirty = true;
bool frameDiffEnabled = true;
bool newFrameAvailable = false;
unsigned long lastFrameEndTime = 0;
FrameSettings frameSettings = { .autoCapture = true, .timeoutMs = 50, .maxLength = FRAME_MAX_LEN };
CaptureState captureState = {};

// ---------------- stan ----------------
static int           fHead = 0;            // następne miejsce zapisu w pierścieniu
static unsigned long totalFrames = 0;
static unsigned long selNum = 0;           // numer wybranej ramki (0 = brak)
static bool          liveMode = true;      // zawsze pokazuj najnowszą
static int           filterDir = -1;       // -1 = wszystkie, 0 = A, 1 = B
static int           listTop = 0;          // przewinięcie listy (w wierszach widoku)
static AppScreen     returnTo = SCREEN_MAIN;
static uint32_t      t0Ms = 0;
static bool          listDirty = true, detailsDirty = true, statusDirty = true;

// ---------------- geometria ----------------
static const int LST_X = 2, LST_W = 168;
static const int DET_X = 174, DET_W = BEZEL_X - 4 - DET_X;    // 226
static const int TOP_Y = BEZEL_Y0;                           // 26
static const int HDR_H = 14;
static const int ROW_H = 12;
static const int LST_ROWS = (SCREEN_H - 2 - TOP_Y - HDR_H - 2) / ROW_H;   // 23
static const int BZ_H = 46, BZ_SP = 3;

// ---------------- pierścień ----------------
static FrameData* frameAt(int i) {            // 0 = najnowsza
  if (i < 0 || i >= frameCount) return nullptr;
  return &frameBuffer[(fHead - 1 - i + MAX_FRAMES * 2) % MAX_FRAMES];
}

static bool passFilter(const FrameData* f) {
  return filterDir < 0 || f->direction == filterDir;
}

static int viewCount() {
  if (filterDir < 0) return frameCount;
  int n = 0;
  for (int i = 0; i < frameCount; i++) if (passFilter(frameAt(i))) n++;
  return n;
}

static FrameData* viewAt(int k) {             // k-ta ramka widoku (0 = najnowsza)
  if (filterDir < 0) return frameAt(k);
  for (int i = 0; i < frameCount; i++) {
    FrameData* f = frameAt(i);
    if (passFilter(f) && k-- == 0) return f;
  }
  return nullptr;
}

static FrameData* findByNum(unsigned long num) {
  for (int i = 0; i < frameCount; i++) if (frameAt(i)->frameNumber == num) return frameAt(i);
  return nullptr;
}

// poprzednia ramka TEGO SAMEGO kierunku (do DIFF / DUP)
static FrameData* prevSameDir(const FrameData* f) {
  bool found = false;
  for (int i = 0; i < frameCount; i++) {
    FrameData* g = frameAt(i);
    if (found && g->direction == f->direction) return g;
    if (g == f) found = true;
  }
  return nullptr;
}

// ---------------- analiza treści ----------------
static uint16_t crc16(const uint8_t* d, int n) {
  uint16_t crc = 0xFFFF;
  for (int i = 0; i < n; i++) {
    crc ^= d[i];
    for (int k = 0; k < 8; k++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
  }
  return crc;
}

static bool modbusCrcOk(const uint8_t* d, int n) {
  if (n < 4) return false;
  uint16_t c = crc16(d, n - 2);
  return d[n - 2] == (c & 0xFF) && d[n - 1] == (c >> 8);
}

static uint8_t classify(const uint8_t* d, int n, uint8_t& asciiPct) {
  int pr = 0;
  for (int i = 0; i < n; i++)
    if ((d[i] >= 32 && d[i] <= 126) || d[i] == '\r' || d[i] == '\n' || d[i] == '\t') pr++;
  asciiPct = n ? pr * 100 / n : 0;
  if (n >= 4 && d[0] == 0xF9 && (d[1] & 1)) return FK_CMUX;
  if (n >= 4 && d[0] == 0x7E) return FK_PPP;
  if (n >= 4 && d[0] <= 247 && modbusCrcOk(d, n)) return FK_MODBUS;
  if (n >= 2 && d[0] == 0x02 && d[n - 1] == 0x03) return FK_STXETX;
  if (asciiPct == 100 && (d[n - 1] == '\n' || d[n - 1] == '\r')) return FK_TEXT;
  if (asciiPct >= 80) return FK_ASCII;
  return FK_BINARY;
}

static const char* kindName(uint8_t k) {
  switch (k) {
    case FK_CMUX:   return "CMUX 07.10";
    case FK_PPP:    return "PPP/HDLC";
    case FK_MODBUS: return "MODBUS RTU";
    case FK_STXETX: return "STX..ETX";
    case FK_TEXT:   return "TEKST";
    case FK_ASCII:  return "ASCII";
    default:        return "BINARNA";
  }
}
static const char* kindShort(uint8_t k) {
  switch (k) {
    case FK_CMUX:   return "MX";
    case FK_PPP:    return "PP";
    case FK_MODBUS: return "MB";
    case FK_STXETX: return "SX";
    case FK_TEXT:   return "TX";
    case FK_ASCII:  return "AS";
    default:        return "BN";
  }
}
static uint16_t kindColor(uint8_t k) {
  switch (k) {
    case FK_CMUX:   return INS_CH_A;
    case FK_PPP:    return INS_WARN;
    case FK_MODBUS: return INS_OK;
    case FK_STXETX: return 0xF81F;
    case FK_TEXT:
    case FK_ASCII:  return KS.text_primary;
    default:        return INS_DIM;
  }
}

// Opis ramki Modbus RTU (żądanie albo odpowiedź – rozpoznawane po długości)
static void modbusDescribe(const FrameData* f, char* out, size_t n) {
  const uint8_t* d = f->data;
  const int len = f->length;
  const uint8_t fn = d[1];
  auto u16 = [&](int i) { return (unsigned)(d[i] << 8 | d[i + 1]); };
  if (fn & 0x80) { snprintf(out, n, "Slave %u  WYJATEK F%02u kod %u", d[0], fn & 0x7F, len > 2 ? d[2] : 0); return; }
  static const char* nm[] = { "?", "Odczyt cewek", "Odczyt wejsc", "Odczyt rejestr.", "Odczyt wej.analog",
                              "Zapis cewki", "Zapis rejestru" };
  const char* name = (fn >= 1 && fn <= 6) ? nm[fn] : (fn == 15 ? "Zapis cewek" : fn == 16 ? "Zapis rejestrow" : "Funkcja");
  if (fn >= 1 && fn <= 4) {
    if (len == 8) snprintf(out, n, "S%u F%02u %s  adr %u  ilosc %u", d[0], fn, name, u16(2), u16(4));
    else          snprintf(out, n, "S%u F%02u Odpowiedz  %u B danych", d[0], fn, len > 2 ? d[2] : 0);
  } else if (fn == 5 || fn == 6) {
    snprintf(out, n, "S%u F%02u %s  adr %u = %u", d[0], fn, name, u16(2), u16(4));
  } else if (fn == 15 || fn == 16) {
    if (len == 8) snprintf(out, n, "S%u F%02u Potwierdz.  adr %u  ilosc %u", d[0], fn, u16(2), u16(4));
    else          snprintf(out, n, "S%u F%02u %s  adr %u  ilosc %u", d[0], fn, name, u16(2), u16(4));
  } else {
    snprintf(out, n, "Slave %u  F%02u (%u B)", d[0], fn, len);
  }
}

// ---------------- dodawanie ramek ----------------
static uint8_t  nextDir = 0;
static uint32_t nextIdleUs = 0, nextDurUs = 0, nextFirstUs = 0;
static bool     nextTrunc = false;

void addFrameToBuffer(const uint8_t* data, uint8_t len, const char* proto,
                      const uint8_t* src, const uint8_t* dst) {
  (void)proto; (void)src; (void)dst;
  if (len > FRAME_MAX_LEN) len = FRAME_MAX_LEN;
  FrameData* f = &frameBuffer[fHead];
  memset(f, 0, sizeof(FrameData));
  memcpy(f->data, data, len);
  f->length     = len;
  f->direction  = nextDir;
  f->idleBefore = nextIdleUs;
  f->durUs      = nextDurUs;
  f->truncated  = nextTrunc;
  uint32_t ageMs = (uint32_t)(micros() - nextFirstUs) / 1000;
  f->timestamp  = millis() - ageMs - t0Ms;
  f->kind       = classify(f->data, len, f->asciiPercent);
  strncpy(f->protocol, kindName(f->kind), 15);
  f->frameNumber = ++totalFrames;

  fHead = (fHead + 1) % MAX_FRAMES;
  if (frameCount < MAX_FRAMES) frameCount++;

  // powtórzenie poprzedniej ramki tego samego kierunku
  FrameData* p = prevSameDir(f);
  if (p && p->length == f->length && !memcmp(p->data, f->data, f->length))
    f->repeatCount = p->repeatCount < 254 ? p->repeatCount + 1 : 254;

  // wybrana ramka wypadła z pierścienia
  if (selNum && !findByNum(selNum)) selNum = 0;
  if (liveMode && passFilter(f)) { selNum = f->frameNumber; listTop = 0; detailsDirty = true; }
  else if (listTop > 0 && passFilter(f)) listTop++;      // przewinięta lista stoi w miejscu

  newFrameAvailable = true;
  listDirty = statusDirty = true;
}

void clearFrameBuffer() {
  frameCount = 0;
  fHead = 0;
  totalFrames = 0;
  selNum = 0;
  selectedFrame = -1;
  listTop = 0;
  t0Ms = millis();
  listDirty = detailsDirty = statusDirty = true;
}

void resetDataScroll() { dataScrollOffset = 0; detailsDirty = true; }

void loadExampleFrames() {
  static const uint8_t f1[] = { 0x01, 0x03, 0x00, 0x00, 0x00, 0x0A, 0xC5, 0xCD };
  static const uint8_t f2[] = "AT+CSQ\r\n";
  nextDir = 0; addFrameToBuffer(f1, sizeof(f1), "", nullptr, nullptr);
  nextDir = 1; addFrameToBuffer(f2, sizeof(f2) - 1, "", nullptr, nullptr);
}

// ---------------- składanie ramek z capture ----------------
struct PortFrameState {
  uint8_t  buf[FRAME_MAX_LEN];
  uint16_t len;
  uint32_t firstUs, lastUs, lastEndUs;
  bool     haveLastEnd;
};
static PortFrameState pfs[2];

static void closeFrame(int port, bool truncated) {
  PortFrameState& st = pfs[port];
  if (st.len == 0) return;
  nextDir     = port ? DIR_B_TO_A : DIR_A_TO_B;
  nextIdleUs  = st.haveLastEnd ? (st.firstUs - st.lastEndUs) : 0;
  nextDurUs   = st.lastUs - st.firstUs;
  nextFirstUs = st.firstUs;
  nextTrunc   = truncated;
  addFrameToBuffer(st.buf, (uint8_t)st.len, "", nullptr, nullptr);
  lastFrameEndTime = millis();
  st.lastEndUs = st.lastUs;
  st.haveLastEnd = true;
  st.len = 0;
}

void captureRS232Frames() {
  if (!frameSettings.autoCapture) {
    capture_flush();
    return;
  }
  const uint32_t gapUs = (uint32_t)frameSettings.timeoutMs * 1000UL;
  CapByte c;
  int budget = 4096;
  while (budget-- > 0 && capture_pop(c)) {
    PortFrameState& st = pfs[c.port & 1];
    if (st.len > 0 && (uint32_t)(c.t_us - st.lastUs) > gapUs) closeFrame(c.port & 1, false);
    if (st.len == 0) st.firstUs = c.t_us;
    st.buf[st.len++] = c.b;
    st.lastUs = c.t_us;
    if (st.len >= FRAME_MAX_LEN) closeFrame(c.port & 1, true);
  }
  uint32_t nowUs = micros();
  for (int p = 0; p < 2; p++)
    if (pfs[p].len > 0 && (uint32_t)(nowUs - pfs[p].lastUs) > gapUs) closeFrame(p, false);
  captureState.capturing = (pfs[0].len > 0 || pfs[1].len > 0);
}

// ---------------- formatowanie ----------------
static void fmtUs(char* out, size_t n, uint32_t us) {
  if (us < 10000)          snprintf(out, n, "%lu.%lums", (unsigned long)(us / 1000), (unsigned long)(us % 1000 / 100));
  else if (us < 1000000)   snprintf(out, n, "%lums", (unsigned long)(us / 1000));
  else if (us < 100000000) snprintf(out, n, "%lu.%lus", (unsigned long)(us / 1000000), (unsigned long)(us % 1000000 / 100000));
  else                     snprintf(out, n, "%lus", (unsigned long)(us / 1000000));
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
  statusDirty = false;
  UI_DrawStatusFrame();
  char b[32];
  int x = 2;
  x = chip(x, "FRAME", KS.text_primary, true);
  snprintf(b, sizeof(b), "%d 8N1", currentBaud);
  x = chip(x, b, INS_WARN, false);
  x = chip(x, frameSettings.autoCapture ? "CAPTURE" : "STOP", frameSettings.autoCapture ? INS_OK : INS_ALARM, true);
  x = chip(x, liveMode ? "LIVE" : "RECZNIE", liveMode ? INS_OK : INS_WARN, false);
  snprintf(b, sizeof(b), "GAP %lums", (unsigned long)frameSettings.timeoutMs);
  x = chip(x, b, INS_DIM, false);
  if (filterDir >= 0) x = chip(x, filterDir ? "TYLKO B" : "TYLKO A", filterDir ? INS_CH_B : INS_CH_A, true);

  snprintf(b, sizeof(b), "#%lu  %d/%d", totalFrames, frameCount, MAX_FRAMES);
  tft.setTextFont(1);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(KS.text_primary, INS_STATUS_BG);
  tft.drawString(b, SCREEN_W - 24, 11, 1);
}

static void drawList() {
  listDirty = false;
  const int y0 = TOP_Y;
  // nagłówek (dotknięcie = filtr)
  tft.fillRect(LST_X, y0, LST_W, HDR_H, KS.bg_panel_dark);
  tft.setTextFont(1);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(INS_DIM, KS.bg_panel_dark);
  tft.drawString("  #   KIER  DL  PRZERWA", LST_X + 2, y0 + 7);
  uint16_t fc = filterDir < 0 ? KS.text_primary : (filterDir ? INS_CH_B : INS_CH_A);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(fc, KS.bg_panel_dark);
  tft.drawString(filterDir < 0 ? "ALL" : filterDir ? "B" : "A", LST_X + LST_W - 3, y0 + 7);
  tft.fillRect(LST_X, y0 + HDR_H - 1, LST_W, 1, KS.text_primary);

  const int ry0 = y0 + HDR_H + 1;
  const int areaH = LST_ROWS * ROW_H;
  tft.fillRect(LST_X, ry0, LST_W, areaH, KS.bg);
  tft.drawRect(LST_X, y0 + HDR_H, LST_W, SCREEN_H - 2 - y0 - HDR_H, INS_KEY_EDGE);

  const int n = viewCount();
  if (listTop > max(0, n - LST_ROWS)) listTop = max(0, n - LST_ROWS);
  if (n == 0) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(INS_DIM, KS.bg);
    tft.drawString(frameSettings.autoCapture ? "czekam na dane..." : "STOP", LST_X + LST_W / 2, ry0 + 60, 2);
    return;
  }
  char b[16];
  for (int r = 0; r < LST_ROWS; r++) {
    FrameData* f = viewAt(listTop + r);
    if (!f) break;
    const int y = ry0 + r * ROW_H;
    const bool sel = (f->frameNumber == selNum);
    const uint16_t bg = sel ? 0x2945 : KS.bg;
    if (sel) {
      tft.fillRect(LST_X + 1, y, LST_W - 2, ROW_H, bg);
      tft.fillRect(LST_X + 1, y, 2, ROW_H, INS_WARN);
    }
    tft.setTextDatum(TL_DATUM);
    snprintf(b, sizeof(b), "%lu", f->frameNumber % 100000);
    tft.setTextColor(sel ? INS_WARN : INS_DIM, bg);
    tft.setTextDatum(TR_DATUM);
    tft.drawString(b, LST_X + 34, y + 2, 1);
    const uint16_t cc = f->direction ? INS_CH_B : INS_CH_A;
    tft.fillRoundRect(LST_X + 38, y + 1, 15, 10, 2, cc);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(TFT_BLACK, cc);
    tft.drawString(f->direction ? "B>" : "A>", LST_X + 40, y + 2, 1);
    snprintf(b, sizeof(b), "%u%s", f->length, f->truncated ? "+" : "");
    tft.setTextDatum(TR_DATUM);
    tft.setTextColor(KS.text_primary, bg);
    tft.drawString(b, LST_X + 80, y + 2, 1);
    fmtUs(b, sizeof(b), f->idleBefore);
    tft.setTextColor(INS_DIM, bg);
    tft.drawString(f->idleBefore ? b : "-", LST_X + 126, y + 2, 1);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(kindColor(f->kind), bg);
    tft.drawString(kindShort(f->kind), LST_X + 132, y + 2, 1);
    if (f->repeatCount) {
      tft.setTextColor(f->repeatCount >= 3 ? INS_ALARM : INS_WARN, bg);
      tft.drawString("=", LST_X + 148, y + 2, 1);
    }
  }
  // pasek przewijania
  if (n > LST_ROWS) {
    int th = max(10, areaH * LST_ROWS / n);
    int ty = ry0 + (areaH - th) * listTop / max(1, n - LST_ROWS);
    tft.fillRect(LST_X + LST_W - 4, ry0, 3, areaH, KS.bg_panel_dark);
    tft.fillRect(LST_X + LST_W - 4, ty, 3, th, listTop ? KS.text_primary : INS_OK);
  }
}

static void drawDetails() {
  detailsDirty = false;
  const int x = DET_X, y0 = TOP_Y, w = DET_W, h = SCREEN_H - 2 - TOP_Y;
  tft.fillRect(x, y0, w, h, KS.bg);
  FrameData* f = selNum ? findByNum(selNum) : nullptr;
  if (!f) {
    tft.drawRect(x, y0, w, h, INS_KEY_EDGE);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(INS_DIM, KS.bg);
    tft.drawString("brak wybranej ramki", x + w / 2, y0 + h / 2 - 8, 2);
    tft.drawString("ramka = bajty bez przerwy > GAP", x + w / 2, y0 + h / 2 + 12, 1);
    return;
  }
  const uint16_t cc = f->direction ? INS_CH_B : INS_CH_A;
  char b[64], t[16], t2[16];

  // nagłówek
  tft.fillRect(x, y0, w, 16, KS.bg_panel_dark);
  tft.fillRect(x, y0 + 14, w, 2, cc);
  tft.setTextDatum(ML_DATUM);
  snprintf(b, sizeof(b), "#%lu  %s  %u B%s", f->frameNumber,
           f->direction ? "B -> A" : "A -> B", f->length, f->truncated ? " (obcieta)" : "");
  tft.setTextColor(cc, KS.bg_panel_dark);
  tft.drawString(b, x + 4, y0 + 7, 2);
  tft.drawRect(x, y0 + 16, w, h - 16, INS_KEY_EDGE);

  int ly = y0 + 20;
  tft.setTextDatum(TL_DATUM);
  // czasy
  unsigned long ts = f->timestamp;
  fmtUs(t, sizeof(t), f->durUs);
  snprintf(b, sizeof(b), "t=%lu.%03lus   trwanie %s", ts / 1000, ts % 1000, t);
  tft.setTextColor(KS.text_primary, KS.bg);
  tft.drawString(b, x + 4, ly, 1); ly += 11;
  fmtUs(t2, sizeof(t2), f->idleBefore);
  snprintf(b, sizeof(b), "przerwa przed: %s", f->idleBefore ? t2 : "-");
  tft.drawString(b, x + 4, ly, 1); ly += 11;

  // typ + dekoder
  tft.setTextColor(kindColor(f->kind), KS.bg);
  if (f->kind == FK_MODBUS) {
    tft.drawString("MODBUS RTU   CRC16 OK", x + 4, ly, 1); ly += 11;
    modbusDescribe(f, b, sizeof(b));
    tft.setTextColor(INS_OK, KS.bg);
    tft.drawString(b, x + 4, ly, 1); ly += 11;
  } else if (f->kind == FK_CMUX || f->kind == FK_PPP) {
    tft.drawString(kindName(f->kind), x + 4, ly, 1); ly += 11;
    char pd[80];
    proto_describe(f->data, f->length, pd, sizeof(pd));
    int nf = 0;                                   // sklejone ramki
    for (int i = 1; i < f->length; i++)
      if (f->data[i] == f->data[0] && i + 1 < f->length && f->data[i + 1] != f->data[0]) nf++;
    tft.setTextColor(INS_OK, KS.bg);
    int cpl = (w - 8) / 6;
    String s(pd);
    if ((int)s.length() > cpl) { tft.drawString(s.substring(0, cpl), x + 4, ly, 1); ly += 11; s = s.substring(cpl); }
    tft.drawString(s, x + 4, ly, 1); ly += 11;
    if (nf) { snprintf(b, sizeof(b), "+%d kolejnych ramek w paczce", nf); tft.setTextColor(INS_DIM, KS.bg); tft.drawString(b, x + 4, ly, 1); ly += 11; }
  } else {
    snprintf(b, sizeof(b), "%s   ASCII %u%%", kindName(f->kind), f->asciiPercent);
    tft.drawString(b, x + 4, ly, 1); ly += 11;
  }

  // powtórzenia / różnice względem poprzedniej ramki tego kierunku
  FrameData* p = prevSameDir(f);
  int diff = 0;
  if (p) {
    int m = max(f->length, p->length);
    for (int i = 0; i < m; i++)
      if (i >= f->length || i >= p->length || f->data[i] != p->data[i]) diff++;
  }
  if (f->repeatCount) {
    snprintf(b, sizeof(b), "POWTORZENIE x%u (identyczna)", f->repeatCount + 1);
    tft.setTextColor(f->repeatCount >= 3 ? INS_ALARM : INS_WARN, KS.bg);
  } else if (p) {
    snprintf(b, sizeof(b), "rozni sie od #%lu: %d B%s", p->frameNumber, diff, frameDiffEnabled ? " (zolte)" : "");
    tft.setTextColor(diff ? INS_WARN : INS_DIM, KS.bg);
  } else {
    snprintf(b, sizeof(b), "pierwsza ramka w tym kierunku");
    tft.setTextColor(INS_DIM, KS.bg);
  }
  tft.drawString(b, x + 4, ly, 1); ly += 13;
  tft.drawFastHLine(x + 2, ly - 2, w - 4, INS_KEY_EDGE);

  // zrzut: "00: 01 03 00 00 00 0A C5 CD  ........"
  const int rows = (y0 + h - 2 - ly) / 11;
  const int need = (f->length + 7) / 8;
  const bool mbCrc = (f->kind == FK_MODBUS);
  for (int r = 0; r < rows && r < need; r++) {
    const int yy = ly + r * 11;
    snprintf(b, sizeof(b), "%02X:", r * 8);
    tft.setTextColor(INS_DIM, KS.bg);
    tft.drawString(b, x + 4, yy, 1);
    for (int c = 0; c < 8; c++) {
      int i = r * 8 + c;
      if (i >= f->length) break;
      uint16_t col = cc;
      if (mbCrc && i >= f->length - 2) col = INS_OK;                 // CRC
      if (frameDiffEnabled && p && (i >= p->length || p->data[i] != f->data[i])) col = INS_WARN;
      snprintf(b, sizeof(b), "%02X", f->data[i]);
      tft.setTextColor(col, KS.bg);
      tft.drawString(b, x + 26 + c * 18, yy, 1);
      char a[2] = { (f->data[i] >= 32 && f->data[i] <= 126) ? (char)f->data[i] : '.', 0 };
      tft.setTextColor(col == cc ? INS_DIM : col, KS.bg);
      tft.drawString(a, x + 172 + c * 6, yy, 1);
    }
  }
  if (need > rows) {
    tft.setTextColor(INS_DIM, KS.bg);
    tft.drawString("...", x + 4, ly + rows * 11 - 2, 1);
  }
}

static void bezelInfo(int i, const char*& lab, const char*& sub, uint16_t& col) {
  static char gap[12];
  switch (i) {
    case 0: lab = frameSettings.autoCapture ? "STOP" : "RUN";
            sub = frameSettings.autoCapture ? "CAPTURE" : "WZNOW";
            col = frameSettings.autoCapture ? INS_ALARM : INS_OK; break;
    case 1: lab = "LIVE"; sub = liveMode ? "ON" : "OFF"; col = liveMode ? INS_OK : INS_DIM; break;
    case 2: lab = "DIFF"; sub = frameDiffEnabled ? "ON" : "OFF"; col = frameDiffEnabled ? INS_WARN : INS_DIM; break;
    case 3: snprintf(gap, sizeof(gap), "%lu ms", (unsigned long)frameSettings.timeoutMs);
            lab = "GAP"; sub = gap; col = INS_CH_A; break;
    case 4: lab = "CLEAR"; sub = "LISTA"; col = INS_CH_B; break;
    default: lab = "BACK"; sub = returnTo == SCREEN_SNIFFER ? "SNIFFER" : "MENU"; col = KS.text_primary; break;
  }
}

static void drawBezelKey(int i, bool pressed) {
  const char* lab; const char* sub; uint16_t col;
  bezelInfo(i, lab, sub, col);
  UI_DrawKey(BEZEL_X, TOP_Y + i * (BZ_H + BZ_SP), BEZEL_W, BZ_H, lab, col, pressed, sub);
}

void drawFrameScreen() {
  UI_LeftMenuEnabled = false;
  UI_TopBarEnabled = false;
  tft.fillScreen(KS.bg);
  drawStatus();
  drawList();
  drawDetails();
  for (int i = 0; i < 6; i++) drawBezelKey(i, false);
}

// ---------------- API ----------------
void frame_open(int ret) {
  returnTo = (AppScreen)ret;
  currentScreen = SCREEN_FRAME;
  if (!snifferPortsActive) activateSnifferPorts();
  capture_flush();
  pfs[0].len = pfs[1].len = 0;
  pfs[0].haveLastEnd = pfs[1].haveLastEnd = false;
  clearFrameBuffer();
  liveMode = true;
  drawFrameScreen();
}

bool frame_isDragArea(int x, int y) {
  return x >= LST_X && x < LST_X + LST_W && y >= TOP_Y + HDR_H;
}

void frame_handleTouch(int x, int y) {
  static uint32_t lastCall = 0;
  static int startY = 0, startTop = 0;
  static bool moved = false;
  const uint32_t now = millis();
  const bool newTouch = now - lastCall > 150;
  lastCall = now;

  // ---- lista: przeciąganie = przewijanie, krótki dotyk = wybór ----
  if (frame_isDragArea(x, y)) {
    if (newTouch) {
      startY = y; startTop = listTop; moved = false;
      int r = (y - (TOP_Y + HDR_H + 1)) / ROW_H;
      FrameData* f = viewAt(listTop + r);
      if (f) {
        selNum = f->frameNumber;
        liveMode = false;
        drawList(); drawDetails(); drawStatus(); drawBezelKey(1, false);
      }
      return;
    }
    int t = startTop - (y - startY) / ROW_H;
    t = max(0, min(max(0, viewCount() - LST_ROWS), t));
    if (t != listTop) { listTop = t; moved = true; drawList(); }
    return;
  }
  if (!newTouch) return;

  // ---- nagłówek listy: filtr ALL / A / B ----
  if (x >= LST_X && x < LST_X + LST_W && y >= TOP_Y && y < TOP_Y + HDR_H) {
    filterDir = (filterDir == -1) ? 0 : (filterDir == 0 ? 1 : -1);
    listTop = 0;
    if (liveMode) { FrameData* f = viewAt(0); selNum = f ? f->frameNumber : 0; }
    drawList(); drawDetails(); drawStatus();
    return;
  }

  // ---- prawy bezel ----
  if (x >= BEZEL_X - 3 && y >= TOP_Y - 4) {
    int i = (y - TOP_Y + BZ_SP / 2) / (BZ_H + BZ_SP);
    if (i > 5) i = 5;
    drawBezelKey(i, true);
    delay(100);
    switch (i) {
      case 0:
        frameSettings.autoCapture = !frameSettings.autoCapture;
        if (frameSettings.autoCapture) { capture_flush(); pfs[0].len = pfs[1].len = 0; }
        break;
      case 1:
        liveMode = !liveMode;
        if (liveMode) { FrameData* f = viewAt(0); selNum = f ? f->frameNumber : 0; listTop = 0; }
        drawList(); drawDetails();
        break;
      case 2:
        frameDiffEnabled = !frameDiffEnabled;
        drawDetails();
        break;
      case 3: {
        static const unsigned long G[] = { 2, 5, 10, 20, 50, 100, 200, 500 };
        int k = 0;
        while (k < 8 && G[k] != frameSettings.timeoutMs) k++;
        frameSettings.timeoutMs = G[(k + 1) % 8];
        break;
      }
      case 4:
        clearFrameBuffer();
        drawList(); drawDetails();
        break;
      default:
        if (returnTo == SCREEN_SNIFFER) { currentScreen = SCREEN_SNIFFER; drawSnifferScreen_A2(); }
        else { currentScreen = SCREEN_MAIN; drawMainMenu(); }
        return;
    }
    drawBezelKey(i, false);
    drawStatus();
    return;
  }
}

void frame_loop() {
  static uint32_t lastDraw = 0, lastStatus = 0;
  captureRS232Frames();
  if (currentScreen != SCREEN_FRAME) return;
  const uint32_t now = millis();
  if (now - lastDraw >= 150) {             // ok. 6 odświeżeń/s
    lastDraw = now;
    if (listDirty)    drawList();
    if (detailsDirty) drawDetails();
  }
  if (statusDirty && now - lastStatus >= 500) { lastStatus = now; drawStatus(); }
}
