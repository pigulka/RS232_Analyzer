// =====================================================================
//  LOG VIEWER (READ) – przeglądarka plików nagrań, styl "A"
// ---------------------------------------------------------------------
//   [pasek statusu: LOG n/5, rozmiar, linie, REC, pozycja]
//   lewa kolumna: LOG1..LOG5 + DEL     | prawy bezel:
//   środek: tabela CZAS | KIER | DANE   |  PG UP, PG DN, END/LIVE,
//           + pasek przewijania         |  FILTER, DEKOD, BACK
//
//  Plik nie jest ładowany do RAM – trzymany jest tylko indeks początków
//  linii (4 B/linia), wiersze czytane są z pliku przy rysowaniu.
//  Gdy oglądany plik jest właśnie nagrywany, widok sam się dopisuje (LIVE).
// =====================================================================
#include <Arduino.h>
#include <TFT_eSPI.h>
#include <vector>
#include "rec_log.h"
#include "proto_decode.h"
#include "UI_ProDraw.h"
#include "UI_ProTheme.h"
#include "layout_const.h"
#include "app_screens.h"

extern TFT_eSPI tft;
extern AppScreen currentScreen;
extern bool snifferPortsActive;
extern bool snifferFreeze;
void drawSnifferScreen_A2();
void drawSnifferData();
void sniffer_readPorts();

// ---------------- geometria ----------------
static const int LV_KEY_H   = 46;                 // jak bezel Sniffera
static const int LV_KEY_SP  = 3;
static const int LV_X       = PANEL_X;            // 88
static const int LV_W       = BEZEL_X - 4 - PANEL_X;   // 312
static const int LV_HDR_Y   = BEZEL_Y0;           // 26
static const int LV_ROWS_Y  = LV_HDR_Y + PANEL_HDR_H + 1;
static const int LV_ROW_H   = 11;
static const int LV_ROWS    = (SCREEN_H - 2 - LV_ROWS_Y) / LV_ROW_H;   // 25
static const int LV_SB_W    = 6;
static const int LV_SB_X    = LV_X + LV_W - LV_SB_W - 1;
static const int LV_COL_T   = LV_X + 4;           // czas (do prawej: +54)
static const int LV_COL_D   = LV_X + 62;          // znaczek kierunku
static const int LV_COL_TXT = LV_X + 74;          // dane

// ---------------- stan ----------------
enum LvFilter { LV_ALL = 0, LV_A = 1, LV_B = 2 };
static int       lvFile    = 0;
static LvFilter  lvFilter  = LV_ALL;
static std::vector<uint32_t> lvIdx;     // offsety linii (po filtrze)
static uint32_t  lvIndexedTo = 0;       // do którego bajtu pliku zbudowano indeks
static uint32_t  lvTotalLines = 0;      // wszystkie niepuste linie (bez filtra)
static int       lvTop     = 0;         // pierwsza widoczna linia
static bool      lvFollow  = true;      // przyklejony do końca (LIVE)
static uint32_t  lvDelArmed = 0;
static uint32_t  lvLastLive = 0;
static bool      lvIndexFull = false;   // brak RAM na indeks

// ---------------- pomocnicze ----------------
static bool lvIsLive() { return isRecording && lvFile == currentLogIndex; }

static int lvMaxTop() {
  int m = (int)lvIdx.size() - LV_ROWS;
  return m > 0 ? m : 0;
}

static void lvFmtSize(char* out, size_t n, uint32_t b) {
  if (b == 0)            snprintf(out, n, "pusty");
  else if (b < 1024)     snprintf(out, n, "%lu B", (unsigned long)b);
  else                   snprintf(out, n, "%lu.%lu kB", (unsigned long)(b / 1024),
                                  (unsigned long)((b % 1024) * 10 / 1024));
}

// Indeks: dopisuje linie od lvIndexedTo do ostatniego pełnego '\n'
static void lvIndexMore() {
  fs::File f = SPIFFS.open(logFiles[lvFile], FILE_READ);
  if (!f) return;
  uint32_t size = f.size();
  if (lvIndexedTo >= size) { f.close(); return; }
  f.seek(lvIndexedTo);

  static uint8_t buf[512];
  uint32_t pos = lvIndexedTo;
  uint32_t lineStart = pos;
  int      col = 0;
  char     c0 = 0, c13 = 0;

  while (pos < size) {
    int n = f.read(buf, sizeof(buf));
    if (n <= 0) break;
    for (int i = 0; i < n; i++, pos++) {
      char c = (char)buf[i];
      if (c == '\n') {
        if (col > 0) {
          lvTotalLines++;
          bool keep = true;
          if (c0 == 'T' && lvFilter != LV_ALL)
            keep = (c13 == (lvFilter == LV_A ? 'A' : 'B'));
          if (keep && !lvIndexFull) {
            if (lvIdx.size() == lvIdx.capacity() && ESP.getMaxAllocHeap() < (lvIdx.capacity() + 1024) * 4 + 16384)
              lvIndexFull = true;          // nie ryzykuj braku pamięci
            else
              lvIdx.push_back(lineStart);
          }
        }
        lvIndexedTo = pos + 1;
        lineStart = pos + 1;
        col = 0; c0 = c13 = 0;
      } else if (c != '\r') {
        if (col == 0)  c0 = c;
        if (col == 13) c13 = c;
        col++;
      }
    }
  }
  f.close();
}

static void lvRebuild() {
  lvIdx.clear();
  lvIdx.shrink_to_fit();
  lvIdx.reserve(256);
  lvIndexedTo = 0;
  lvTotalLines = 0;
  lvIndexFull = false;
  if (lvIsLive()) reclog_flush();
  lvIndexMore();
  lvTop = lvMaxTop();          // start: najnowsze dane
  lvFollow = true;
}

// ---------------- rysowanie ----------------
static int lvChip(int x, const char* txt, uint16_t col, bool filled) {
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

static void lvDrawStatus() {
  UI_DrawStatusFrame();
  char b[40], s[20];
  int x = 2;
  x = lvChip(x, "LOG VIEW", KS.text_primary, true);
  snprintf(b, sizeof(b), "LOG %d/%d", lvFile + 1, MAX_LOG_FILES);
  x = lvChip(x, b, INS_CH_A, false);
  lvFmtSize(s, sizeof(s), reclog_file_size(lvFile));
  snprintf(b, sizeof(b), "%s / %lu kB", s, (unsigned long)(reclog_max_size() / 1024));
  x = lvChip(x, b, INS_WARN, false);
  if (lvIsLive()) x = lvChip(x, "REC LIVE", INS_ALARM, true);
  if (lvIndexFull) x = lvChip(x, "RAM!", INS_ALARM, false);

  // pozycja – do prawej
  if (lvIdx.empty()) snprintf(b, sizeof(b), "0 linii");
  else {
    int last = lvTop + LV_ROWS;
    if (last > (int)lvIdx.size()) last = lvIdx.size();
    snprintf(b, sizeof(b), "%d-%d / %u", lvTop + 1, last, (unsigned)lvIdx.size());
  }
  tft.setTextFont(1);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(KS.text_primary, INS_STATUS_BG);
  tft.drawString(b, SCREEN_W - 24, 11, 1);
}

static void lvDrawFileKey(int i, bool pressed) {
  char sub[16];
  lvFmtSize(sub, sizeof(sub), reclog_file_size(i));
  char lab[8];
  snprintf(lab, sizeof(lab), "LOG %d", i + 1);
  uint16_t acc = (isRecording && i == currentLogIndex) ? INS_ALARM : INS_CH_A;
  int y = BEZEL_Y0 + i * (LV_KEY_H + LV_KEY_SP);
  // oglądany plik = klawisz "wciśnięty" (podświetlony)
  UI_DrawKey(LEFT_MENU_X, y, LEFT_MENU_W, LV_KEY_H, lab, acc, pressed || i == lvFile, sub);
}

static void lvDrawDelKey() {
  int y = BEZEL_Y0 + 5 * (LV_KEY_H + LV_KEY_SP);
  if (lvDelArmed) UI_DrawKey(LEFT_MENU_X, y, LEFT_MENU_W, LV_KEY_H, "SURE?", INS_ALARM, true, "DOTKNIJ");
  else            UI_DrawKey(LEFT_MENU_X, y, LEFT_MENU_W, LV_KEY_H, "DEL", INS_ALARM, false, "KASUJ LOG");
}

static bool lvDecode = false;

static void lvBezelInfo(int i, const char*& lab, const char*& sub, uint16_t& col) {
  static const char* fl[] = { "ALL", "A>", "B>" };
  sub = nullptr; col = KS.text_primary;
  switch (i) {
    case 0: lab = "PG UP"; sub = "STRONA";  col = INS_CH_A; break;
    case 1: lab = "PG DN"; sub = "STRONA";  col = INS_CH_A; break;
    case 2: lab = "END";   sub = lvIsLive() ? "LIVE" : "KONIEC"; col = lvFollow ? INS_OK : INS_DIM; break;
    case 3: lab = "FILTER"; sub = fl[lvFilter]; col = lvFilter == LV_ALL ? KS.text_primary : (lvFilter == LV_A ? INS_CH_A : INS_CH_B); break;
    case 4: lab = "DEKOD"; sub = lvDecode ? "CMUX/PPP" : "SUROWE"; col = lvDecode ? INS_OK : INS_DIM; break;
    default: lab = "BACK"; sub = "SNIFFER"; break;
  }
}

static void lvDrawBezelKey(int i, bool pressed) {
  const char* lab; const char* sub; uint16_t col;
  lvBezelInfo(i, lab, sub, col);
  UI_DrawKey(BEZEL_X, BEZEL_Y0 + i * (LV_KEY_H + LV_KEY_SP), BEZEL_W, LV_KEY_H, lab, col, pressed, sub);
}

static void lvDrawHeader() {
  const int y = LV_HDR_Y;
  tft.fillRect(LV_X, y, LV_W, PANEL_HDR_H, KS.bg_panel_dark);
  tft.setTextFont(1);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(INS_DIM, KS.bg_panel_dark);
  tft.drawString("CZAS [s]", LV_COL_T, y + 7);
  tft.drawString("KIER", LV_COL_D - 4, y + 7);
  tft.drawString("DANE", LV_COL_TXT + 4, y + 7);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(KS.text_primary, KS.bg_panel_dark);
  tft.drawString("TOP ^", LV_X + LV_W - 4, y + 7);
  tft.fillRect(LV_X, y + PANEL_HDR_H - 2, LV_W, 2, KS.text_primary);
  tft.drawRect(LV_X, y + PANEL_HDR_H, LV_W, SCREEN_H - 2 - y - PANEL_HDR_H, INS_KEY_EDGE);
}

// rysuje tekst danych: escape'y <..> przygaszone
static void lvPrintData(const char* s, uint16_t col, uint16_t dim, int y) {
  tft.setTextFont(1);
  tft.setCursor(LV_COL_TXT, y);
  int x = LV_COL_TXT;
  const int xmax = LV_SB_X - 6;
  while (*s && x <= xmax) {
    if (*s == '<') {
      const char* e = strchr(s, '>');
      if (e && e - s <= 5) {
        tft.setTextColor(dim, KS.bg);
        while (s <= e && x <= xmax) { tft.print(*s++); x += 6; }
        continue;
      }
    }
    tft.setTextColor(col, KS.bg);
    tft.print(*s++);
    x += 6;
  }
}

static void lvDrawScrollbar() {
  const int y0 = LV_ROWS_Y, h = LV_ROWS * LV_ROW_H;
  tft.fillRect(LV_SB_X, y0, LV_SB_W, h, KS.bg_panel_dark);
  int n = lvIdx.size();
  if (n <= LV_ROWS) {
    if (n) tft.fillRect(LV_SB_X + 1, y0, LV_SB_W - 2, h, INS_KEY_EDGE);
    return;
  }
  int th = max(14, h * LV_ROWS / n);
  int ty = y0 + (int)((long)(h - th) * lvTop / lvMaxTop());
  tft.fillRoundRect(LV_SB_X, ty, LV_SB_W, th, 2, lvFollow ? INS_OK : KS.text_primary);
}

static void lvDrawRows() {
  const int x0 = LV_X + 1, w = LV_W - 2;
  tft.fillRect(x0, LV_ROWS_Y, w - LV_SB_W - 1, LV_ROWS * LV_ROW_H, KS.bg);
  // delikatne linie co 5 wierszy (czytelność tabeli)
  for (int r = 5; r < LV_ROWS; r += 5)
    tft.drawFastHLine(x0, LV_ROWS_Y + r * LV_ROW_H - 1, w - LV_SB_W - 1, 0x0841);

  if (lvIdx.empty()) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(INS_DIM, KS.bg);
    tft.drawString(reclog_file_size(lvFile) ? "brak linii dla filtra" : "PLIK PUSTY",
                   LV_X + LV_W / 2, LV_ROWS_Y + 60, 2);
    tft.drawString("REC na ekranie Sniffera zapisuje ruch A<>B",
                   LV_X + LV_W / 2, LV_ROWS_Y + 90, 1);
    lvDrawScrollbar();
    return;
  }

  fs::File f = SPIFFS.open(logFiles[lvFile], FILE_READ);
  if (!f) return;
  char line[RECLOG_PREFIX_LEN + RECLOG_LINE_CHARS + 48];

  for (int r = 0; r < LV_ROWS; r++) {
    int li = lvTop + r;
    if (li >= (int)lvIdx.size()) break;
    f.seek(lvIdx[li]);
    int n = f.readBytesUntil('\n', line, sizeof(line) - 1);
    line[n > 0 ? n : 0] = 0;
    if (n > 0 && line[n - 1] == '\r') line[n - 1] = 0;
    const int y = LV_ROWS_Y + r * LV_ROW_H + 1;

    if (line[0] == 'T' && line[1] == '+' && n >= RECLOG_PREFIX_LEN - 1) {
      // czas: "T+000012.345" -> "12.345"
      char t[12];
      memcpy(t, line + 2, 10); t[10] = 0;
      const char* tp = t;
      while (*tp == '0' && tp[1] != '.') tp++;
      tft.setTextDatum(TR_DATUM);
      tft.setTextColor(INS_DIM, KS.bg);
      tft.drawString(tp, LV_COL_D - 8, y, 1);

      const bool isB = (line[13] == 'B');
      const uint16_t cc = isB ? INS_CH_B : INS_CH_A;
      tft.fillRoundRect(LV_COL_D, y - 1, 9, 9, 2, cc);
      tft.setTextDatum(TL_DATUM);
      tft.setTextColor(TFT_BLACK, cc);
      tft.drawString(isB ? "B" : "A", LV_COL_D + 2, y, 1);

      const char* dt = line + RECLOG_PREFIX_LEN;
      char pd[64];
      if (lvDecode && (!strncmp(dt, "<F9>", 4) || !strncmp(dt, "<7E>", 4))) {
        uint8_t raw[64];
        int rn = proto_unescape(dt, raw, sizeof(raw));
        if (proto_describe(raw, rn, pd, sizeof(pd))) {
          pd[(LV_SB_X - 6 - LV_COL_TXT) / 6] = 0;
          tft.setTextColor(INS_OK, KS.bg);
          tft.drawString(pd, LV_COL_TXT, y, 1);
          dt = nullptr;
        }
      }
      if (dt) lvPrintData(dt, cc, isB ? 0x7A00 : 0x0410, y);
    } else if (line[0] == '#' || line[0] == '!') {
      // nagłówek sesji / znacznik – pasek przez całą szerokość
      const bool mk = (line[0] == '!');
      const uint16_t bc = mk ? 0x780F : 0x3180;
      tft.fillRect(x0, y - 1, w - LV_SB_W - 1, LV_ROW_H - 1, bc);
      tft.setTextDatum(TL_DATUM);
      tft.setTextColor(mk ? TFT_WHITE : INS_WARN, bc);
      tft.drawString(line + 2, LV_COL_T, y, 1);
    } else {
      // stary format ([A] 000123: tekst)
      uint16_t c = KS.text_primary;
      if (line[0] == '[' && line[1] == 'A') c = INS_CH_A;
      if (line[0] == '[' && line[1] == 'B') c = INS_CH_B;
      if (line[0] == '=') c = INS_WARN;
      line[50] = 0;
      tft.setTextDatum(TL_DATUM);
      tft.setTextColor(c, KS.bg);
      tft.drawString(line, LV_COL_T, y, 1);
    }
  }
  f.close();
  lvDrawScrollbar();
}

static void lvRedrawContent() {
  lvDrawRows();
  lvDrawStatus();
  lvDrawBezelKey(2, false);
}

static void lvDrawAll() {
  tft.fillScreen(KS.bg);
  lvDrawStatus();
  for (int i = 0; i < MAX_LOG_FILES; i++) lvDrawFileKey(i, false);
  lvDrawDelKey();
  for (int i = 0; i < 6; i++) lvDrawBezelKey(i, false);
  lvDrawHeader();
  lvDrawRows();
}

// ---------------- API ----------------
void drawSnifferReadLogScreen() {
  lvDrawAll();
}

void logview_open(int fileIdx) {
  if (fileIdx < 0 || fileIdx >= MAX_LOG_FILES) fileIdx = 0;
  lvFile = fileIdx;
  lvDelArmed = 0;
  currentScreen = SCREEN_SNIFFER_READLOG;
  lvRebuild();
  lvDrawAll();
}

static void lvSetTop(int t) {
  int m = lvMaxTop();
  if (t < 0) t = 0;
  if (t > m) t = m;
  bool f = (t >= m);
  if (t == lvTop && f == lvFollow) return;
  lvTop = t;
  lvFollow = f;
  lvRedrawContent();
}

bool readlog_isDragArea(int x, int y) {
  return x >= LV_X && x < BEZEL_X - 3 && y >= LV_ROWS_Y;
}

void readlog_handleTouch(int x, int y) {
  static uint32_t lastCall = 0;
  static int  startY = 0, startTop = 0;
  static bool sbMode = false, dragArea = false;
  const uint32_t now = millis();
  const bool newTouch = (now - lastCall) > 150;
  lastCall = now;

  // ---- przewijanie (palec trzymany na tabeli / pasku) ----
  if (readlog_isDragArea(x, y)) {
    if (newTouch) {
      startY = y; startTop = lvTop; dragArea = true;
      sbMode = (x >= LV_SB_X - 18);            // prawe 24 px = pasek przewijania
    }
    if (!dragArea) return;
    if (sbMode) {
      int h = LV_ROWS * LV_ROW_H;
      lvSetTop((int)((long)(y - LV_ROWS_Y) * lvMaxTop() / max(1, h)));
    } else {
      lvSetTop(startTop - (y - startY) / LV_ROW_H);  // przeciągnięcie jak w telefonie
    }
    return;
  }
  dragArea = false;
  if (!newTouch) return;

  // ---- nagłówek tabeli = TOP ----
  if (x >= LV_X && x < BEZEL_X - 3 && y >= LV_HDR_Y && y < LV_ROWS_Y) {
    lvSetTop(0);
    return;
  }

  // ---- lewa kolumna: LOG1..5, DEL ----
  if (x < PANEL_X - 2 && y >= BEZEL_Y0 - 4) {
    int i = (y - BEZEL_Y0 + LV_KEY_SP / 2) / (LV_KEY_H + LV_KEY_SP);
    if (i > 5) i = 5;
    if (i < 5) {
      lvDelArmed = 0;
      lvDrawFileKey(i, true);
      delay(100);
      lvFile = i;
      lvRebuild();
      lvDrawAll();
      return;
    }
    // DEL – dwa dotknięcia w ciągu 3 s
    if (!lvDelArmed) {
      lvDelArmed = now ? now : 1;
      lvDrawDelKey();
      return;
    }
    lvDelArmed = 0;
    reclog_delete(lvFile);
    lvRebuild();
    lvDrawAll();
    return;
  }

  // ---- prawy bezel ----
  if (x >= BEZEL_X - 3 && y >= BEZEL_Y0 - 4) {
    int i = (y - BEZEL_Y0 + LV_KEY_SP / 2) / (LV_KEY_H + LV_KEY_SP);
    if (i > 5) i = 5;
    lvDrawBezelKey(i, true);
    delay(100);
    lvDrawBezelKey(i, false);
    switch (i) {
      case 0: lvSetTop(lvTop - (LV_ROWS - 1)); break;
      case 1: lvSetTop(lvTop + (LV_ROWS - 1)); break;
      case 2:
        if (lvIsLive()) { reclog_flush(); lvIndexMore(); }
        lvTop = -1;                       // wymuś odrysowanie
        lvSetTop(lvMaxTop());
        break;
      case 3:
        lvFilter = (LvFilter)((lvFilter + 1) % 3);
        lvRebuild();
        lvDrawBezelKey(3, false);
        lvRedrawContent();
        break;
      case 4:
        lvDecode = !lvDecode;             // wysyłka USB: komenda LOGDUMP n
        lvDrawBezelKey(4, false);
        lvRedrawContent();
        break;
      default:
        lvIdx.clear();
        lvIdx.shrink_to_fit();            // zwolnij RAM
        currentScreen = SCREEN_SNIFFER;
        drawSnifferScreen_A2();
        break;
    }
  }
}

// Pętla ekranu podglądu: nagrywanie działa dalej w tle, widok LIVE
void logview_loop() {
  // dane z portów dalej trafiają do nagrania i do buforów paneli
  if (snifferPortsActive) {
    bool fz = snifferFreeze;
    snifferFreeze = true;          // bez rysowania paneli Sniffera
    sniffer_readPorts();
    drawSnifferData();
    snifferFreeze = fz;
  }
  reclog_service();

  const uint32_t now = millis();
  if (lvDelArmed && now - lvDelArmed > 3000) {
    lvDelArmed = 0;
    lvDrawDelKey();
  }

  if (lvIsLive() && now - lvLastLive > 1000) {
    lvLastLive = now;
    reclog_flush();
    size_t before = lvIdx.size();
    lvIndexMore();
    if (lvIdx.size() != before) {
      if (lvFollow) lvTop = lvMaxTop();
      lvRedrawContent();
    } else {
      lvDrawStatus();
    }
    lvDrawFileKey(lvFile, false);
  }
}
