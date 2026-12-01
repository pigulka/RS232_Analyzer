// =====================================================================
//  TERMINAL RS232 – styl "A" (przyrząd)
// ---------------------------------------------------------------------
//  [status: TERMINAL | baud | TX->A | EOL | tryb | liczniki]
//  okno odbioru (A< / B< / >A / >B, przewijane palcem)   | TX A/B
//                                                        | EOL
//                                                        | KLAW / KOMENDY / UKRYTE
//                                                        | CLR RX
//  > linia wpisywania                                    | EXIT
//  klawiatura 5 x 10 (abc / ABC / 123 / HEX / AT)
//
//  Nadawanie: na czas wysyłki pin TX wybranego portu przechodzi z mostka
//  do UART (passthrough_tx_take), potem wraca do mostka.
// =====================================================================
#include "terminal_screen.h"
#include "keyboard_screen.h"
#include "UI_ProDraw.h"
#include "UI_ProTheme.h"
#include "layout_const.h"
#include "app_screens.h"
#include <TFT_eSPI.h>
#include <string.h>
#include "capture.h"
#include "passthrough.h"
#include <HardwareSerial.h>

extern HardwareSerial SerialPortA;
extern HardwareSerial SerialPortB;
extern TFT_eSPI tft;
extern AppScreen currentScreen;
extern void drawMainMenu();
extern bool snifferPortsActive;
extern void activateSnifferPorts();
extern int currentBaud;

// --- zgodność ze starym API ---
char terminal_input_buffer[128] = { 0 };
int  terminal_cursor_pos = 0;
bool terminal_cursor_visible = true;
bool terminal_active = false;

// ---------------- geometria ----------------
static const int T_X      = 2;
static const int T_W      = BEZEL_X - 3 - T_X;   // 399
static const int T_Y      = BEZEL_Y0;            // 26
static const int T_ROW_H  = 11;
static const int T_IN_H   = 24;
static const int T_BZ_H0  = 27;
static const int T_BZ_SP0 = 4;
// z klawiaturą okno RX jest niższe -> przyciski bezela węższe (4 + EXIT mieszczą się nad klawiaturą)
static bool kbOn();
static int  bzH()  { return kbOn() ? 22 : T_BZ_H0; }
static int  bzSp() { return kbOn() ? 4  : T_BZ_SP0; }

// dolny panel: klawiatura albo gotowe komendy (makra)
static bool macroVisible = false;
static bool kbOn() { return keyboard_is_visible(); }
static bool bottomPanel() { return keyboard_is_visible() || macroVisible; }
// z klawiaturą: okno RX kończy się nad linią wpisywania (która leży tuż nad klawiaturą)
static int  rxBottom()  { return keyboard_is_visible() ? (320 - KEYBOARD_TOTAL_H - 4 - T_IN_H - 4)
                                                        : (macroVisible ? 146 : 288); }
static int  inputY()    { return rxBottom() + 4; }
static int  rxRows()    { return (rxBottom() - T_Y - 4) / T_ROW_H; }

// ---------------- stan ----------------
enum { L_RXA = 0, L_RXB, L_TXA, L_TXB, L_INFO };
static const int TL_LEN   = 64;
static const int TL_COUNT = 48;
struct TLine { uint8_t type; char txt[TL_LEN + 1]; };
static TLine    tl[TL_COUNT];
static int      tlHead = 0;          // następny wolny
static int      tlCount = 0;
static int      tlScroll = 0;        // 0 = przyklejony do dołu
static bool     rxDirty = true;

static char     pend[2][TL_LEN + 1];
static int      pendLen[2] = { 0, 0 };
static uint32_t pendWall[2] = { 0, 0 };

static int      txPort = 0;          // 0 = A, 1 = B
enum { EOL_CRLF = 0, EOL_CR, EOL_LF, EOL_NONE };
static int      eolMode = EOL_CRLF;
static uint8_t  inBuf[128];
static int      inLen = 0;
static uint32_t txCount = 0, rxCount = 0;

static const int HIST_N = 8;
static uint8_t  hist[HIST_N][128];
static uint8_t  histLen[HIST_N];
static int      histCount = 0, histPos = -1;

static uint32_t lastBlink = 0;
static uint32_t lastStatus = 0;

// ---------------- pomocnicze ----------------
static int escPut(char* d, uint8_t b) {
  if (b >= 32 && b <= 126 && b != '<') { d[0] = (char)b; return 1; }
  if (b == '\r') { memcpy(d, "<CR>", 4); return 4; }
  if (b == '\n') { memcpy(d, "<LF>", 4); return 4; }
  if (b == '\t') { memcpy(d, "<TAB>", 5); return 5; }
  if (b == 0x1B) { memcpy(d, "<ESC>", 5); return 5; }
  static const char hx[] = "0123456789ABCDEF";
  d[0] = '<'; d[1] = hx[b >> 4]; d[2] = hx[b & 15]; d[3] = '>';
  return 4;
}

static void pushLine(uint8_t type, const char* txt) {
  TLine& L = tl[tlHead];
  L.type = type;
  strncpy(L.txt, txt, TL_LEN);
  L.txt[TL_LEN] = 0;
  tlHead = (tlHead + 1) % TL_COUNT;
  if (tlCount < TL_COUNT) tlCount++;
  if (tlScroll > 0 && tlScroll < tlCount - 1) tlScroll++;   // przewinięty: zostań na miejscu
  rxDirty = true;
}

static void flushPend(int p) {
  if (!pendLen[p]) return;
  pend[p][pendLen[p]] = 0;
  pushLine(p ? L_RXB : L_RXA, pend[p]);
  pendLen[p] = 0;
}

static uint32_t pendLastUs[2] = { 0, 0 };

static void rxByte(int p, uint8_t b, uint32_t tUs) {
  // zmiana kierunku: zamknij linię drugiego portu tylko, gdy ten przestał nadawać
  // (cisza >= 2 znaki) – przy pełnym dupleksie linie nie rozpadają się na bajty
  const uint32_t charUs = 10000000UL / (uint32_t)max(currentBaud, 300);
  if (pendLen[p ^ 1] && (int32_t)(tUs - pendLastUs[p ^ 1]) >= (int32_t)(2 * charUs)) flushPend(p ^ 1);
  pendLastUs[p] = tUs;
  char e[6];
  int n = escPut(e, b);
  if (pendLen[p] + n > TL_LEN) flushPend(p);
  memcpy(&pend[p][pendLen[p]], e, n);
  pendLen[p] += n;
  pendWall[p] = millis();
  rxCount++;
  if (b == '\n') flushPend(p);
}

static const char* eolName() {
  static const char* n[] = { "CR LF", "CR", "LF", "BRAK" };
  return n[eolMode];
}

static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// tekst HEX z linii wpisywania -> bajty; zwraca liczbę bajtów lub -1 (błąd)
static int parseHex(const uint8_t* s, int n, uint8_t* out, int maxOut) {
  int cnt = 0, hi = -1;
  for (int i = 0; i < n; i++) {
    char c = (char)s[i];
    if (c == ' ' || c == ',' ) { if (hi >= 0) return -1; continue; }
    int v = hexVal(c);
    if (v < 0) return -1;
    if (hi < 0) hi = v;
    else { if (cnt >= maxOut) return -1; out[cnt++] = (uint8_t)(hi << 4 | v); hi = -1; }
  }
  return (hi >= 0) ? -1 : cnt;
}

static uint16_t crc16modbus(const uint8_t* d, int n) {
  uint16_t crc = 0xFFFF;
  for (int i = 0; i < n; i++) {
    crc ^= d[i];
    for (int k = 0; k < 8; k++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
  }
  return crc;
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
  x = chip(x, "TERMINAL", KS.text_primary, true);
  snprintf(b, sizeof(b), "%d 8N1", currentBaud);
  x = chip(x, b, INS_WARN, false);
  x = chip(x, txPort ? "TX -> B" : "TX -> A", txPort ? INS_CH_B : INS_CH_A, true);
  snprintf(b, sizeof(b), "EOL %s", eolName());
  x = chip(x, keyboard_get_mode() == KB_HEX ? "EOL --" : b, INS_DIM, false);
  snprintf(b, sizeof(b), "KLAW %s", keyboard_mode_name());
  x = chip(x, b, keyboard_get_mode() == KB_HEX ? INS_CH_A : INS_DIM, keyboard_get_mode() == KB_HEX);

  snprintf(b, sizeof(b), "TX:%lu RX:%lu", (unsigned long)txCount, (unsigned long)rxCount);
  tft.setTextFont(1);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(KS.text_primary, INS_STATUS_BG);
  tft.drawString(b, SCREEN_W - 24, 11, 1);
}

static void bezelInfo(int i, const char*& lab, uint16_t& col) {
  static char eol[12];
  switch (i) {
    case 0: lab = txPort ? "TX: B" : "TX: A"; col = txPort ? INS_CH_B : INS_CH_A; break;
    case 1: snprintf(eol, sizeof(eol), "%s", eolName()); lab = eol; col = INS_WARN; break;
    case 2: lab = keyboard_is_visible() ? "KLAW" : macroVisible ? "KOMENDY" : "UKRYTE"; col = macroVisible ? INS_OK : KS.text_primary; break;
    default: lab = "CLR RX"; col = INS_ALARM; break;
  }
}

static void drawBezelKey(int i, bool pressed) {
  const char* lab; uint16_t col;
  bezelInfo(i, lab, col);
  UI_DrawKey(BEZEL_X, T_Y + i * (bzH() + bzSp()), BEZEL_W - 2, bzH(), lab, col, pressed, nullptr);
}

static void drawExitKey(bool pressed) {
  UI_DrawKey(BEZEL_X, inputY(), BEZEL_W - 2, T_IN_H, "EXIT", INS_ALARM, pressed, nullptr);
}

static void printEsc(const char* s, int x, int y, int xmax, uint16_t col, uint16_t dim) {
  tft.setTextFont(1);
  tft.setCursor(x, y);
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

static void drawRx() {
  rxDirty = false;
  const int y0 = T_Y, h = rxBottom() - T_Y;
  tft.fillRect(T_X + 1, y0 + 1, T_W - 2, h - 2, KS.bg);
  tft.drawRect(T_X, y0, T_W, h, INS_KEY_EDGE);

  const int rows = rxRows();
  const int sbx = T_X + T_W - 6;
  // linie: najnowsza na dole, tlScroll = ile linii w górę
  int shown = min(rows, tlCount);
  for (int r = 0; r < shown; r++) {
    int idxFromEnd = tlScroll + (shown - 1 - r);
    if (idxFromEnd >= tlCount) continue;
    int i = (tlHead - 1 - idxFromEnd + TL_COUNT * 2) % TL_COUNT;
    const TLine& L = tl[i];
    const int y = y0 + 3 + r * T_ROW_H;
    uint16_t cc, dim; const char* bd;
    switch (L.type) {
      case L_RXA: cc = INS_CH_A; dim = 0x0410; bd = "A<"; break;
      case L_RXB: cc = INS_CH_B; dim = 0x7A00; bd = "B<"; break;
      case L_TXA: cc = INS_WARN; dim = 0x7BE0; bd = ">A"; break;
      case L_TXB: cc = INS_WARN; dim = 0x7BE0; bd = ">B"; break;
      default:    cc = INS_DIM;  dim = INS_DIM; bd = "--"; break;
    }
    tft.fillRoundRect(T_X + 3, y - 1, 15, 9, 2, cc);
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(TFT_BLACK, cc);
    tft.drawString(bd, T_X + 5, y, 1);
    printEsc(L.txt, T_X + 22, y, sbx - 8, L.type >= L_TXA && L.type <= L_TXB ? TFT_WHITE : cc, dim);
  }
  if (tlCount == 0) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(INS_DIM, KS.bg);
    tft.drawString("brak danych - wpisz komende i ENTER", T_X + T_W / 2, y0 + h / 2, 2);
  }
  // pasek przewijania
  tft.fillRect(sbx, y0 + 2, 4, h - 4, KS.bg_panel_dark);
  if (tlCount > rows) {
    int th = max(10, (h - 4) * rows / tlCount);
    int maxS = tlCount - rows;
    int ty = y0 + 2 + (h - 4 - th) * (maxS - tlScroll) / max(1, maxS);
    tft.fillRect(sbx, ty, 4, th, tlScroll ? KS.text_primary : INS_OK);
  }
  if (tlScroll > 0) {          // informacja, że widok nie jest na końcu
    tft.fillRoundRect(T_X + T_W - 70, y0 + h - 14, 60, 11, 3, INS_WARN);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_BLACK, INS_WARN);
    tft.drawString("HISTORIA", T_X + T_W - 40, y0 + h - 8, 1);
  }
}

static void drawInput() {
  const int y = inputY();
  const bool hex = keyboard_get_mode() == KB_HEX;
  tft.fillRoundRect(T_X, y, T_W, T_IN_H, 3, INS_KEY_BG);
  tft.drawRoundRect(T_X, y, T_W, T_IN_H, 3, hex ? INS_CH_A : INS_KEY_EDGE);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(hex ? INS_CH_A : INS_WARN, INS_KEY_BG);
  tft.drawString(hex ? "HEX>" : ">", T_X + 5, y + T_IN_H / 2, 2);
  const int x0 = T_X + (hex ? 40 : 18);
  const int xmax = T_X + T_W - 10;

  // od którego bajtu rysować, żeby koniec (kursor) był widoczny
  int start = 0, wsum = 0;
  for (int i = inLen - 1; i >= 0; i--) {
    uint8_t b = inBuf[i];
    int w = (b >= 32 && b <= 126) ? tft.textWidth(String((char)b), 2) : 14;
    if (wsum + w > xmax - x0 - 6) { start = i + 1; break; }
    wsum += w;
  }
  int x = x0;
  for (int i = start; i < inLen; i++) {
    uint8_t b = inBuf[i];
    if (b >= 32 && b <= 126) {
      char s[2] = { (char)b, 0 };
      tft.setTextColor(TFT_WHITE, INS_KEY_BG);
      tft.drawString(s, x, y + T_IN_H / 2, 2);
      x += tft.textWidth(s, 2);
    } else {             // znak sterujący: ^X w ramce
      char s[4];
      if (b < 32) snprintf(s, sizeof(s), "^%c", b + 64); else snprintf(s, sizeof(s), "%02X", b);
      tft.fillRoundRect(x, y + 6, 13, 12, 2, INS_CH_B);
      tft.setTextColor(TFT_BLACK, INS_CH_B);
      tft.drawString(s, x + 1, y + T_IN_H / 2, 1);
      x += 14;
    }
  }
  if (terminal_cursor_visible) tft.fillRect(x + 1, y + 5, 2, T_IN_H - 10, INS_WARN);
}


// ---------------- gotowe komendy (makra) ----------------
//  dotknij = wyślij (z EOL),  przytrzymaj > 0,7 s = wstaw do linii do edycji
static const char* const MACROS[2][11] = {
  { "AT", "ATI", "AT+CREG?", "AT+CSQ?", "AT+CNUMF?", "AT+GCLI?",
    "AT+CTSP?", "AT+CTOM?", "AT+CMEE=2", "ATE0", "ATE1" },
  { "AT+CMUX?", "AT+CTBCT?", "AT+CTSDS?", "AT+CMGS?", "AT+CTDGR?", "AT+CTICN?",
    "AT+CSPTSG?", "AT+GMR", "AT+GMM", "AT&V", "+++" },
};
static int macroPage = 0;
static int macroDown = -1;          // wciśnięty klawisz
static uint32_t macroDownMs = 0;
static bool macroLong = false;
static uint32_t touchLastMs = 0;

static const int MC_Y = 178, MC_COLS = 4, MC_ROWS = 3, MC_H = 44, MC_SP = 3;
static const int MC_W = (SCREEN_W - 4 - (MC_COLS - 1) * MC_SP) / MC_COLS;

static void macroRect(int i, int& x, int& y) {
  x = 2 + (i % MC_COLS) * (MC_W + MC_SP);
  y = MC_Y + 2 + (i / MC_COLS) * (MC_H + MC_SP);
}
static void drawMacroKey(int i, bool pressed) {
  int x, y; macroRect(i, x, y);
  if (i == 11) {
    char sub[8]; snprintf(sub, sizeof(sub), "%d / 2", macroPage + 1);
    UI_DrawKey(x, y, MC_W, MC_H, "STRONA", INS_WARN, pressed, sub);
    return;
  }
  const char* m = MACROS[macroPage][i];
  UI_DrawKey(x, y, MC_W, MC_H, m, txPort ? INS_CH_B : INS_CH_A, pressed,
             strcmp(m, "+++") ? nullptr : "bez EOL");
}
static void drawMacros() {
  tft.fillRect(0, MC_Y, SCREEN_W, SCREEN_H - MC_Y, KS.bg);
  for (int i = 0; i < 12; i++) drawMacroKey(i, false);
}

static void sendMacro(const char* m);

void drawTerminalScreen() {
  tft.fillScreen(KS.bg);
  KEYBOARD_Y = 320 - KEYBOARD_TOTAL_H;
  drawStatus();
  for (int i = 0; i < 4; i++) drawBezelKey(i, false);
  drawRx();
  drawInput();
  drawExitKey(false);
  if (keyboard_is_visible()) keyboard_draw();
  else if (macroVisible) drawMacros();
}

// ---------------- nadawanie ----------------
static void sendBytes(const uint8_t* d, int n) {
  HardwareSerial& port = txPort ? SerialPortB : SerialPortA;
  passthrough_tx_take(txPort);
  if (n) port.write(d, n);
  port.flush();                      // czekaj aż ostatni bit wyjdzie
  passthrough_tx_release(txPort);
  txCount += n;
}

static void echoTx(const uint8_t* d, int n) {
  char line[TL_LEN + 1];
  int len = 0;
  for (int i = 0; i < n; i++) {
    char e[6];
    int k = escPut(e, d[i]);
    if (len + k > TL_LEN) { line[len] = 0; pushLine(txPort ? L_TXB : L_TXA, line); len = 0; }
    memcpy(&line[len], e, k);
    len += k;
  }
  line[len] = 0;
  if (len || n == 0) pushLine(txPort ? L_TXB : L_TXA, line);
}

static void terminalSend() {
  uint8_t out[140];
  int n = 0;
  if (keyboard_get_mode() == KB_HEX) {
    n = parseHex(inBuf, inLen, out, sizeof(out));
    if (n <= 0) {
      pushLine(L_INFO, n < 0 ? "BLAD HEX: wpisz pary cyfr, np. 01 03 00 00 00 0A" : "pusto - nic nie wyslano");
      drawRx();
      return;
    }
  } else {
    memcpy(out, inBuf, inLen);
    n = inLen;
    if (eolMode == EOL_CRLF || eolMode == EOL_CR) out[n++] = '\r';
    if (eolMode == EOL_CRLF || eolMode == EOL_LF) out[n++] = '\n';
  }
  flushPend(0); flushPend(1);
  sendBytes(out, n);
  echoTx(out, n);
  Serial.printf("[TERM] TX -> %c: %d B\n", txPort ? 'B' : 'A', n);

  // historia (bez duplikatu ostatniej pozycji)
  if (inLen && !(histCount && histLen[0] == inLen && !memcmp(hist[0], inBuf, inLen))) {
    for (int i = HIST_N - 1; i > 0; i--) { memcpy(hist[i], hist[i - 1], 128); histLen[i] = histLen[i - 1]; }
    memcpy(hist[0], inBuf, inLen); histLen[0] = inLen;
    if (histCount < HIST_N) histCount++;
  }
  histPos = -1;
  inLen = 0;
  tlScroll = 0;
}

static void sendMacro(const char* m) {
  uint8_t out[64];
  int n = strlen(m);
  memcpy(out, m, n);
  if (strcmp(m, "+++")) {
    if (eolMode == EOL_CRLF || eolMode == EOL_CR) out[n++] = '\r';
    if (eolMode == EOL_CRLF || eolMode == EOL_LF) out[n++] = '\n';
  }
  flushPend(0); flushPend(1);
  sendBytes(out, n);
  echoTx(out, n);
  // do historii (strzałka w górę na klawiaturze przywoła)
  const int ml = strlen(m);
  if (!(histCount && histLen[0] == ml && !memcmp(hist[0], m, ml))) {
    for (int i = HIST_N - 1; i > 0; i--) { memcpy(hist[i], hist[i - 1], 128); histLen[i] = histLen[i - 1]; }
    memcpy(hist[0], m, ml); histLen[0] = ml;
    if (histCount < HIST_N) histCount++;
  }
  tlScroll = 0;
  drawRx();
  drawStatus();
}

// ---------------- klawiatura ----------------
static void onKey(int key) {
  if (key < 0x100) {
    if (inLen < (int)sizeof(inBuf) - 3) inBuf[inLen++] = (uint8_t)key;
  } else switch (key) {
    case KV_BS:   if (inLen) inLen--; break;
    case KV_CLR:  inLen = 0; histPos = -1; break;
    case KV_ENTER:
      terminalSend();
      drawRx();
      drawStatus();
      break;
    case KV_HIST:
      if (histCount) {
        histPos = (histPos + 1) % histCount;
        memcpy(inBuf, hist[histPos], histLen[histPos]);
        inLen = histLen[histPos];
      }
      break;
    case KV_CRC16: {
      uint8_t tmp[140];
      int n = parseHex(inBuf, inLen, tmp, sizeof(tmp));
      if (n > 0) {
        uint16_t crc = crc16modbus(tmp, n);
        char s[8];
        snprintf(s, sizeof(s), "%s%02X %02X ", (inLen && inBuf[inLen - 1] != ' ') ? " " : "", crc & 0xFF, crc >> 8);
        for (char* p = s; *p && inLen < (int)sizeof(inBuf) - 1; p++) inBuf[inLen++] = (uint8_t)*p;
      }
      break;
    }
    case KV_MODE:
      drawStatus();
      break;
  }
  terminal_cursor_visible = true;
  lastBlink = millis();
  drawInput();
}

// ---------------- API ----------------
void terminal_init() {
  terminal_active = true;
  if (!snifferPortsActive) activateSnifferPorts();   // UART musi działać do nadawania
  keyboard_init();
  keyboard_set_callback(onKey);
  if (!macroVisible) keyboard_show();
  capture_flush();
  pendLen[0] = pendLen[1] = 0;
  tlScroll = 0;
  rxDirty = true;
  drawTerminalScreen();
}

static bool rxArea(int x, int y) {
  return x >= T_X && x < T_X + T_W && y >= T_Y && y < rxBottom();
}
// przytrzymanie palca obsługujemy w oknie RX (przewijanie) i na komendach (długie naciśnięcie)
bool terminal_isDragArea(int x, int y) {
  return rxArea(x, y) || (macroVisible && y >= MC_Y);
}

void terminal_handleTouch(int x, int y) {
  static uint32_t lastCall = 0;
  static int startY = 0, startScroll = 0;
  const uint32_t now = millis();
  const bool newTouch = now - lastCall > 150;
  lastCall = now;
  touchLastMs = now;

  // gotowe komendy: krótko = wyślij (przy puszczeniu), długo = do edycji
  if (macroVisible && y >= MC_Y) {
    if (newTouch) {
      int c = (x - 2) / (MC_W + MC_SP), r = (y - MC_Y - 2) / (MC_H + MC_SP);
      c = constrain(c, 0, MC_COLS - 1); r = constrain(r, 0, MC_ROWS - 1);
      macroDown = r * MC_COLS + c; macroDownMs = now; macroLong = false;
      drawMacroKey(macroDown, true);
    } else if (macroDown >= 0 && macroDown < 11 && !macroLong && now - macroDownMs > 700) {
      macroLong = true;                              // przytrzymanie: wstaw do linii
      const char* m = MACROS[macroPage][macroDown];
      inLen = strlen(m); memcpy(inBuf, m, inLen);
      drawMacroKey(macroDown, false);
      macroDown = -1;
      macroVisible = false;
      keyboard_show();
      drawTerminalScreen();
    }
    return;
  }

  // przewijanie okna odbioru palcem
  if (rxArea(x, y)) {
    if (newTouch) { startY = y; startScroll = tlScroll; return; }
    int maxS = max(0, tlCount - rxRows());
    int s = startScroll + (y - startY) / T_ROW_H;
    s = max(0, min(maxS, s));
    if (s != tlScroll) { tlScroll = s; drawRx(); }
    return;
  }
  if (!newTouch) return;

  // prawy bezel
  if (x >= BEZEL_X - 3) {
    if (y >= inputY() - 4 && y < inputY() + T_IN_H + 4) {
      drawExitKey(true);
      delay(100);
      keyboard_hide();
      terminal_active = false;
      currentScreen = SCREEN_MAIN;
      drawMainMenu();
      return;
    }
    if (y < T_Y - 4) return;
    int i = (y - T_Y + bzSp() / 2) / (bzH() + bzSp());
    if (i > 3) return;
    drawBezelKey(i, true);
    delay(100);
    switch (i) {
      case 0: txPort ^= 1; break;
      case 1: eolMode = (eolMode + 1) % 4; break;
      case 2:
        if (keyboard_is_visible()) { keyboard_hide(); macroVisible = true; }
        else if (macroVisible) macroVisible = false;
        else keyboard_show();
        drawTerminalScreen();
        return;
      default:
        tlCount = 0; tlHead = 0; tlScroll = 0;
        pendLen[0] = pendLen[1] = 0;
        rxCount = txCount = 0;
        drawRx();
        break;
    }
    drawBezelKey(i, false);
    drawStatus();
    return;
  }

  // linia wpisywania – pokaż klawiaturę
  if (y >= inputY() && y < inputY() + T_IN_H && !keyboard_is_visible()) {
    macroVisible = false;
    keyboard_show();
    drawTerminalScreen();
    return;
  }

  if (keyboard_is_visible() && y >= KEYBOARD_Y) keyboard_handle_touch(x, y);
}

void terminal_loop() {
  // puszczenie klawisza komendy
  if (macroDown >= 0 && millis() - touchLastMs > 120) {
    int k = macroDown; macroDown = -1;
    drawMacroKey(k, false);
    if (k == 11) { macroPage ^= 1; drawMacros(); }
    else sendMacro(MACROS[macroPage][k]);
  }
  CapByte c;
  int budget = 1024;
  while (budget-- > 0 && capture_pop(c)) rxByte(c.port & 1, c.b, c.t_us);
  const uint32_t now = millis();
  for (int p = 0; p < 2; p++)
    if (pendLen[p] && now - pendWall[p] > 60) flushPend(p);   // przerwa = koniec linii

  if (rxDirty) drawRx();

  if (now - lastBlink > 500) {
    lastBlink = now;
    terminal_cursor_visible = !terminal_cursor_visible;
    drawInput();
  }
  if (now - lastStatus > 1000) {
    lastStatus = now;
    drawStatus();
  }
}
