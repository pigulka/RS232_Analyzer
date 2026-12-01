#include "keyboard_screen.h"
#include <TFT_eSPI.h>
#include <string.h>
#include "UI_ProDraw.h"
#include "UI_ProTheme.h"

extern TFT_eSPI tft;

bool keyboard_visible = false;
int  KEYBOARD_Y = 320 - KEYBOARD_TOTAL_H;
KeyboardMode kb_mode = KB_LOWER;
KeyboardCallback kb_callback = nullptr;

// ---------------------------------------------------------------------
// Definicja klawisza: etykieta, tekst do wstawienia (albo nullptr),
// wartość (bajt lub KV_*), szerokość w kolumnach, kolor akcentu (0 = domyślny)
// ---------------------------------------------------------------------
struct KDef {
  const char* label;
  const char* text;
  int         value;
  uint8_t     span;
  uint16_t    accent;
};

#define K(c)        { c, nullptr, (c)[0], 1, 0 }
#define KV(l, v)    { l, nullptr, v, 1, 0 }
#define KC(l, v, a) { l, nullptr, v, 1, a }
#define KT(l, t)    { l, t, 0, 1, 0 }
#define KTA(l, t, a){ l, t, 0, 1, a }
#define KEND        { nullptr, nullptr, KV_NONE, 0, 0 }

static const uint16_t AC_CTRL = 0xFD20;   // bursztyn – znaki sterujące
static const uint16_t AC_HEX  = 0x07FF;   // cyjan
static const uint16_t AC_AT   = 0xFFE0;   // żółty
static const uint16_t AC_ENT  = 0x07E0;   // zielony
static const uint16_t AC_DEL  = 0xF800;   // czerwony

static const KDef rowsLower[4][11] = {
  { K("1"), K("2"), K("3"), K("4"), K("5"), K("6"), K("7"), K("8"), K("9"), K("0"), KEND },
  { K("q"), K("w"), K("e"), K("r"), K("t"), K("y"), K("u"), K("i"), K("o"), K("p"), KEND },
  { K("a"), K("s"), K("d"), K("f"), K("g"), K("h"), K("j"), K("k"), K("l"), K("?"), KEND },
  { K("z"), K("x"), K("c"), K("v"), K("b"), K("n"), K("m"), K("+"), K("="), K("/"), KEND },
};
static const KDef rowsUpper[4][11] = {
  { K("1"), K("2"), K("3"), K("4"), K("5"), K("6"), K("7"), K("8"), K("9"), K("0"), KEND },
  { K("Q"), K("W"), K("E"), K("R"), K("T"), K("Y"), K("U"), K("I"), K("O"), K("P"), KEND },
  { K("A"), K("S"), K("D"), K("F"), K("G"), K("H"), K("J"), K("K"), K("L"), K("?"), KEND },
  { K("Z"), K("X"), K("C"), K("V"), K("B"), K("N"), K("M"), K("+"), K("="), K("/"), KEND },
};
static const KDef rowsNum[4][11] = {
  { K("!"), K("@"), K("#"), K("$"), K("%"), K("^"), K("&"), K("*"), K("("), K(")"), KEND },
  { K("\""), K("'"), K(":"), K(";"), K("_"), K("-"), K("<"), K(">"), K("["), K("]"), KEND },
  { K("{"), K("}"), K("|"), K("\\"), K("~"), K("`"), K("+"), K("="), K("?"), K("/"), KEND },
  { KC("^Z", 0x1A, AC_CTRL), KC("ESC", 0x1B, AC_CTRL), KC("TAB", 0x09, AC_CTRL),
    KC("^C", 0x03, AC_CTRL), KC("CR", 0x0D, AC_CTRL), KC("LF", 0x0A, AC_CTRL),
    KC("XON", 0x11, AC_CTRL), KC("XOFF", 0x13, AC_CTRL), KC("STX", 0x02, AC_CTRL),
    KC("ACK", 0x06, AC_CTRL), KEND },
};
static const KDef rowsHex[4][11] = {
  { KTA("0","0",AC_HEX), KTA("1","1",AC_HEX), KTA("2","2",AC_HEX), KTA("3","3",AC_HEX), KTA("4","4",AC_HEX),
    KTA("5","5",AC_HEX), KTA("6","6",AC_HEX), KTA("7","7",AC_HEX), KTA("8","8",AC_HEX), KTA("9","9",AC_HEX), KEND },
  { KTA("A","A",AC_HEX), KTA("B","B",AC_HEX), KTA("C","C",AC_HEX), KTA("D","D",AC_HEX), KTA("E","E",AC_HEX),
    KTA("F","F",AC_HEX), { "CRC16", nullptr, KV_CRC16, 2, AC_ENT }, KTA("0D","0D ",AC_CTRL), KTA("0A","0A ",AC_CTRL), KEND },
  { KT("00","00 "), KT("FF","FF "), KTA("STX","02 ",AC_CTRL), KTA("ETX","03 ",AC_CTRL), KTA("EOT","04 ",AC_CTRL),
    KTA("ENQ","05 ",AC_CTRL), KTA("ACK","06 ",AC_CTRL), KTA("NAK","15 ",AC_CTRL), KTA("DLE","10 ",AC_CTRL), KTA("ESC","1B ",AC_CTRL), KEND },
  { KT("01 03","01 03 "), KT("01 06","01 06 "), KT("01 10","01 10 "), KT("00 00","00 00 "), KT("00 01","00 01 "),
    KT("00 0A","00 0A "), KT("AA","AA "), KT("55","55 "), KT("7E","7E "), KT("80","80 "), KEND },
};
static const KDef rowsAt[4][11] = {
  { KTA("AT","AT",AC_AT), KTA("ATI","ATI",AC_AT), KTA("ATZ","ATZ",AC_AT), KTA("ATE0","ATE0",AC_AT), KTA("ATE1","ATE1",AC_AT),
    KTA("AT&F","AT&F",AC_AT), KTA("AT&W","AT&W",AC_AT), KTA("GMR","AT+GMR",AC_AT), KTA("CGMI","AT+CGMI",AC_AT), KTA("CGMM","AT+CGMM",AC_AT), KEND },
  { KTA("CSQ","AT+CSQ",AC_AT), KTA("CREG?","AT+CREG?",AC_AT), KTA("COPS?","AT+COPS?",AC_AT), KTA("CPIN?","AT+CPIN?",AC_AT), KTA("CGSN","AT+CGSN",AC_AT), KTA("CFUN?","AT+CFUN?",AC_AT), KTA("CMGF=1","AT+CMGF=1",AC_AT), KTA("CMGS=","AT+CMGS=\"",AC_AT), KEND },
  { KT("AT+","AT+"), K("?"), K("="), K(","), K("\""), K(";"), K(":"), K("+"), KC("^Z", 0x1A, AC_CTRL), KC("ESC", 0x1B, AC_CTRL), KEND },
  { K("1"), K("2"), K("3"), K("4"), K("5"), K("6"), K("7"), K("8"), K("9"), K("0"), KEND },
};
static const KDef rowCommon[11] = {
  { "MODE", nullptr, KV_MODE, 1, 0xFFFF }, { "SPACJA", nullptr, ' ', 2, 0 }, { "HIST", nullptr, KV_HIST, 1, AC_HEX },
  K("."), { "<--", nullptr, KV_BS, 1, AC_DEL }, { "CLR", nullptr, KV_CLR, 1, AC_DEL },
  { "ENTER", nullptr, KV_ENTER, 3, AC_ENT }, KEND
};

static const KDef* rowDef(int r) {
  if (r == 4) return rowCommon;
  switch (kb_mode) {
    case KB_UPPER:   return rowsUpper[r];
    case KB_NUMBERS: return rowsNum[r];
    case KB_HEX:     return rowsHex[r];
    case KB_AT:      return rowsAt[r];
    default:         return rowsLower[r];
  }
}

// ---------------------------------------------------------------------
void keyboard_init()                      { }
void keyboard_show()                      { keyboard_visible = true; }
void keyboard_hide()                      { keyboard_visible = false; }
bool keyboard_is_visible()                { return keyboard_visible; }
void keyboard_set_callback(KeyboardCallback cb) { kb_callback = cb; }
KeyboardMode keyboard_get_mode()          { return kb_mode; }
void keyboard_set_mode(KeyboardMode m)    { if (m >= 0 && m < KB_MODE_COUNT) kb_mode = m; }
void keyboard_next_mode()                 { kb_mode = (KeyboardMode)((kb_mode + 1) % KB_MODE_COUNT); }

const char* keyboard_mode_name() {
  static const char* n[] = { "abc", "ABC", "123", "HEX", "AT" };
  return n[kb_mode];
}

static int rowTop(int row) { return KEYBOARD_Y + (row < 4 ? row * KEY_HEIGHT : 4 * KEY_HEIGHT); }
static int rowH(int row)   { return row < 4 ? KEY_HEIGHT : KEY_HEIGHT_BOT; }

static void drawKey(const KDef& k, int col, int row, bool pressed) {
  const int x = KEYBOARD_X + col * KEY_WIDTH + 1;
  const int y = rowTop(row) + 1;
  const int w = k.span * KEY_WIDTH - 2;
  const int h = rowH(row) - 2;
  uint16_t acc = k.accent ? k.accent : KS.text_primary;
  if (k.value == KV_MODE) acc = INS_WARN;
  const uint16_t bg = pressed ? acc : INS_KEY_BG;
  tft.fillRoundRect(x, y, w, h, 3, bg);
  tft.drawRoundRect(x, y, w, h, 3, pressed ? TFT_WHITE : INS_KEY_EDGE);
  if (!pressed) tft.drawFastHLine(x + 3, y + 1, w - 6, INS_KEY_HI);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(pressed ? TFT_BLACK : acc, bg);
  const char* lab = (k.value == KV_MODE) ? keyboard_mode_name() : k.label;
  int font = (strlen(lab) <= 2 && k.span == 1) ? 2 : (strlen(lab) <= 4 ? 2 : 1);
  if (tft.textWidth(lab, font) > w - 4) font = 1;
  tft.drawString(lab, x + w / 2, y + h / 2 + 1, font);
  if (k.value == KV_MODE && !pressed) {        // mały podpis "MODE"
    tft.setTextColor(INS_DIM, bg);
    tft.drawString("MODE", x + w / 2, y + h - 5, 1);
  }
}

void keyboard_draw() {
  if (!keyboard_visible) return;
  tft.fillRect(0, KEYBOARD_Y, 480, KEYBOARD_TOTAL_H, KS.bg);
  for (int r = 0; r < KEYBOARD_ROWS; r++) {
    const KDef* row = rowDef(r);
    int col = 0;
    for (int i = 0; row[i].label && col < KEYBOARD_COLS; i++) {
      drawKey(row[i], col, r, false);
      col += row[i].span;
    }
  }
}

void keyboard_handle_touch(int x, int y) {
  if (!keyboard_visible || y < KEYBOARD_Y) return;
  int r = (y - KEYBOARD_Y) / KEY_HEIGHT;
  if (r >= KEYBOARD_ROWS) r = KEYBOARD_ROWS - 1;      // rząd 4 jest wyższy: y >= początek rzędu 4
  if (y >= KEYBOARD_Y + 4 * KEY_HEIGHT) r = 4;
  int c = (x - KEYBOARD_X) / KEY_WIDTH;
  if (c < 0) c = 0;
  if (c >= KEYBOARD_COLS) c = KEYBOARD_COLS - 1;

  const KDef* row = rowDef(r);
  int col = 0;
  for (int i = 0; row[i].label; i++) {
    if (c >= col && c < col + row[i].span) {
      const KDef& k = row[i];
      drawKey(k, col, r, true);
      delay(70);
      if (k.value == KV_MODE) {
        keyboard_next_mode();
        keyboard_draw();
        if (kb_callback) kb_callback(KV_MODE);   // terminal odświeża status
        return;
      }
      drawKey(k, col, r, false);
      if (!kb_callback) return;
      if (k.text) {
        for (const char* p = k.text; *p; p++) kb_callback((uint8_t)*p);
      } else {
        kb_callback(k.value);
      }
      return;
    }
    col += row[i].span;
  }
}
