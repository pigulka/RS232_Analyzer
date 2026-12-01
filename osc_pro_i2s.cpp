/*
===============================================================================
    OSC PRO DIGITAL – WERSJA Z KOMENTARZAMI
-------------------------------------------------------------------------------
    Ten plik implementuje:

    • inicjalizację I2S,
    • odczyt surowych danych z DMA,
    • konwersję próbek do formy binarnej 0/1,
    • triggerowanie przebiegu,
    • rysowanie waveformu,
    • obsługę scrollowania i softkeys.

    Jest to całkowicie zoptymalizowana wersja dla przebiegów DI/DO z MAX3232.
===============================================================================
*/

#include <Arduino.h>
#include <TFT_eSPI.h>
#include <driver/i2s.h>
#include "osc_pro_i2s.h"
#include "web_server.h"
#include "passthrough.h"
#include "app_screens.h"
#include "UI_ProDraw.h"
#include "UI_ProTheme.h"
#include "layout_const.h"

extern TFT_eSPI tft;

#define TFT_DARKRED 0x8000  // Ciemny czerwony (16-bit RGB565)





static TFT_eSprite oscWaveSprite(&tft);
static bool oscWaveSpriteReady = false;

static TFT_eSprite oscGridSprite(&tft);
static bool oscGridReady = false;
static inline void clear_marker_column(int x);
bool markers_visible = false;






// ============================================================================
//   DEFINICJE ZMIENNYCH GLOBALNYCH
// ============================================================================

extern bool osc_active;
extern bool osc_hold_active;
extern uint32_t osc_hold_until;
extern bool rs232_byte_valid;
extern uint8_t rs232_byte;
extern uint8_t last_rs232_byte;
extern bool last_byte_valid;
extern char last_ascii_char;
extern uint8_t last_bits[10];
extern bool osc_show_bit_grid;
extern bool osc_byte_view;
extern bool osc_stream_active;
extern int osc_stream_pos;
extern volatile int osc_stream_len;
extern volatile bool osc_frame_locked;
extern uint8_t osc_rawbuf[2048];
extern uint8_t osc_frame[1024];
extern uint8_t osc_stream_buf[1024];
static bool osc_trigger_enabled = true;
static bool osc_trigger_armed = true;
static int osc_trigger_pos = -1;
static bool osc_touch_active = false;
static bool osc_touch_long = false;
static uint32_t osc_touch_t0 = 0;
static int osc_active_marker = 0;
static int osc_markerA = -1;
static int osc_markerB = -1;
static bool osc_markerA_active = false;
static bool osc_markerB_active = false;
static int rs232_start_idx = -1;
static int rs232_stop_idx = -1;
static inline int  sample_to_x(int sample);
static bool osc_pro_get_delta_time(float& dt_us, float& bit_time_us);

static bool osc_status_force_redraw = true;

// Historia zdekodowanych bajtów (pasek u dołu ekranu)
static const int OSC_HIST_N = 11;
static uint8_t osc_hist[OSC_HIST_N];
static int     osc_hist_cnt = 0;
static bool    osc_hist_dirty = true;
static void osc_bezel_draw_all();
static void osc_hist_push(uint8_t b) {
  memmove(osc_hist + 1, osc_hist, OSC_HIST_N - 1);
  osc_hist[0] = b;
  if (osc_hist_cnt < OSC_HIST_N) osc_hist_cnt++;
  osc_hist_dirty = true;
}
static bool osc_time_force_redraw = true;    // ustaw na true w osc_pro_activate()



// ============================================================================
//   SIMPLE LAYOUT CONFIGURATION
// ============================================================================

// Najprostsza struktura - tylko pozycje
struct LayoutPositions {
  // Pozycje (możesz zmieniać te wartości)
  int hex_x = 10, hex_y = 250;      // HEX/DEC/ASCII
  int marker_x = 200, marker_y = 265; // Marker info
   int frame_label_x = 200;  // Pozycja X dla "Frame:"
  int frame_label_y = 0;    // Będzie ustawiana względem hex_y
};

static LayoutPositions layout;  // Jedna globalna zmienna



// Gettery dla zmiennych które potrzebujesz w .ino
bool osc_get_hold_active() {
  return osc_hold_active;
}
void osc_set_hold_active(bool value) {
  osc_hold_active = value;
}

bool osc_get_last_byte_valid() {
  return last_byte_valid;
}
void osc_set_last_byte_valid(bool value) {
  last_byte_valid = value;
}

bool osc_get_rs232_byte_valid() {
  return rs232_byte_valid;
}
void osc_set_rs232_byte_valid(bool value) {
  rs232_byte_valid = value;
}

extern int rs232_baud_test;

// --- forward declaration (lokalna pomocnicza)
static void osc_stream_push_bit(uint8_t bit);

void osc_trig_set_enabled(bool en) {
  osc_trigger_enabled = en;
}
bool osc_trig_is_enabled() {
  return osc_trigger_enabled;
}
void osc_trig_arm() {
  osc_trigger_armed = true;
}
int osc_samples_per_bit_local();
static bool osc_is_valid_start_edge(int pos);



// Publiczna wersja funkcji
int osc_get_samples_per_bit() {
  return osc_samples_per_bit_local();
}



// -------------------------------------------------------
// Walidacja START: przed zboczem musi być IDLE=1
// (ochrona przed szumem i fałszywymi zboczami)
// -------------------------------------------------------
int osc_samples_per_bit_local() {
  extern int rs232_baud_test;
  int baud = rs232_baud_test;

  if (baud <= 0) baud = 9600;  // Domyślny fallback

  // Upewnij się, że dzielenie jest poprawne
  int spb = OSC_I2S_SAMPLE_RATE / baud;

  // Minimalna wartość dla stabilności
  if (spb < 4) spb = 4;

  // Debug info
  static int last_spb = 0;
  if (spb != last_spb) {
    Serial.printf("[OSC] Baud=%d, SPB=%d (SampleRate=%d)\n",
                  baud, spb, OSC_I2S_SAMPLE_RATE);
    last_spb = spb;
  }

  return spb;
}
// -------------------------------------------------------
// Walidacja START bitu (ochrona przed szumem)
// przed zboczem musi być IDLE=1 przez min. 1/2 bitu
// -------------------------------------------------------
static bool osc_is_valid_start_edge(int pos) {

  int spb = osc_samples_per_bit_local();
  int idle = spb / 2;

  if (pos < idle)
    return false;

  // sprawdź czy przed zboczem był IDLE = 1
  for (int i = pos - idle; i < pos; i++) {
    if (osc_frame[i] == 0)
      return false;
  }

  return true;
}



// -------------------------------------------------------
// Szukanie zbocza START (1->0) w buforze osc_frame[]
// -------------------------------------------------------
static int osc_find_start_edge_stream_safe() {
  int prev = osc_frame[0];
  for (int i = 1; i < OSC_I2S_SAMPLES; i++) {
    int cur = osc_frame[i];
    if (prev == 1 && cur == 0) {
      if (osc_is_valid_start_edge(i)) return i;
    }
    prev = cur;
  }
  return -1;
}


volatile bool osc_frame_ready = false;
// Eksternalnie dostępne obiekty z głównego programu
extern TFT_eSPI tft;
extern AppScreen currentScreen;
extern void drawMainMenu();
extern HardwareSerial SerialPortA;

// Układ "A": przebieg x 0..399, prawy bezel x 404..479
static const int OSC_W = BEZEL_X - 4;   // 400
static const int WAVE_Y_TOP = 40;
static const int WAVE_Y_BOTTOM = 220;  // ← KONIEC OSCYLLOSKOPU
static const int DECODER_Y = WAVE_Y_BOTTOM + 4;
static const int DECODER_H = 20;

#define RS232_BAUD rs232_baud_test
#define RS232_BITS 8
#define RS232_STOP_BITS 1

static const int RS232_BAR_Y = WAVE_Y_BOTTOM + 1;
static const int RS232_BAR_H = 18;


// ================= RS232 BIT LAYOUT =================
static const int RS232_BITS_TOTAL = 10;  // S + 8 + P
static const int BIT_AREA_X = 0;
static const int BIT_AREA_W = OSC_W;
static const int BIT_W = BIT_AREA_W / RS232_BITS_TOTAL;

#define SK_H 45
#define SK_Y (320 - SK_H)
#define SK_W (OSC_W / 6)




// ============================================================================
//                         GLOBALNE BUFOR I USTAWIENIA
// ============================================================================



#define OSC_SAMPLE_RATE ((float)OSC_I2S_SAMPLE_RATE)

OscTriggerMode osc_trigger_mode = TRIG_ANY;
OscRunMode osc_run_mode = RUN_AUTO;
OscZoom osc_zoom = ZOOM_X1;
int osc_pretrigger = 50;  // procent
int osc_scroll_offset = 0;
static const int RS232_GAP = 8;
static const int CONTENT_BOTTOM = SK_Y - 6;  // bufor bezpieczeństwa
static const int RS232_BITS_H = 20;
static const int RS232_BITS_Y = CONTENT_BOTTOM - RS232_BITS_H;
static const int RS232_ASCII_H = 20;
static const int RS232_ASCII_Y = RS232_BITS_Y - RS232_GAP - RS232_ASCII_H;


// ================= RS232 INFO PANEL =================
static const int RS232_PANEL_H = 44;
static const int RS232_PANEL_Y = 320 - SK_H - RS232_PANEL_H - 2;

static const int RS232_LINE1_Y = RS232_PANEL_Y;
static const int RS232_LINE2_Y = RS232_PANEL_Y + 22;


// ============================================================================
//                   KONFIGURACJA I2S (80 kHz, RIGHT-ONLY, 16-bit)
// ============================================================================
static i2s_config_t i2s_config = {
  .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
  .sample_rate = OSC_I2S_SAMPLE_RATE,  // 80 kHz
  .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
  .channel_format = I2S_CHANNEL_FMT_ONLY_RIGHT,
  .communication_format = I2S_COMM_FORMAT_STAND_I2S,
  .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
  .dma_buf_count = 4,
  .dma_buf_len = OSC_I2S_SAMPLES,
  .use_apll = false,
  .tx_desc_auto_clear = false,
  .fixed_mclk = 0,
  .mclk_multiple = I2S_MCLK_MULTIPLE_256,
  .bits_per_chan = I2S_BITS_PER_CHAN_DEFAULT
};

// Konfiguracja pinów I2S — odbieramy tylko DATA
static i2s_pin_config_t i2s_pin_config = {
  .mck_io_num = I2S_PIN_NO_CHANGE,
  .bck_io_num = I2S_PIN_NO_CHANGE,
  .ws_io_num = I2S_PIN_NO_CHANGE,
  .data_out_num = I2S_PIN_NO_CHANGE,
  .data_in_num = OSC_I2S_DATA_PIN
};


#define MARKER_STEP_FINE 1            // 1 próbka = 25 us
#define MARKER_STEP_BIT BIT_W         // 1 bit
#define MARKER_STEP_PAGE (BIT_W * 5)  // kilka bitów

/*
===============================================================================
    Stałe rysowania
===============================================================================
*/


static const uint16_t COL_BG = 0x0008;
static const uint16_t COL_GRID = 0x4A69;   //0x3186;
static const uint16_t COL_GRID2 = 0x2945;  //0x528A;
static const uint16_t COL_WAVE = TFT_GREEN;
static const uint16_t COL_PRE = 0xFD20;   // bursztyn
static const uint16_t COL_TRIG = 0xF800;  // stonowana czerwień
static const uint16_t COL_MODE_AUTO = TFT_GREEN;
static const uint16_t COL_MODE_SINGLE = TFT_ORANGE;
static const uint16_t COL_MODE_BG = 0x2104;  // ciemne tło (grafit)
static const uint16_t COL_HOLD_BG = 0x7800;  // ciemny czerwony (RGB565)
static const uint16_t COL_HOLD_BR = TFT_RED;
static const uint16_t COL_GRID_MAIN = 0x39E7;  // jasnoszary (RGB565)
static const uint16_t COL_GRID_SUB = 0x2104;   // bardzo ciemny

static const int OSC_STATUS_Y = 0;
static const int OSC_STATUS_H = 40;  // czyli 40
static const int OSC_STATUS_PAD_X = 6;
static const int OSC_STATUS_PAD_Y = 6;
static const int BADGE_X = 5;
static const int BADGE_W = 80;

// wszystko po AUTO przesunięte w prawo
static const int TRIG_X = BADGE_X + BADGE_W + 40;  // = 125
static const int ZOOM_X = TRIG_X + 90;             // = 215
static const int PRE_X = ZOOM_X + 90;              // = 305
static const int HOLD_X = 380;
static const int HOLD_W = 90;

// Dodaj z innymi stałymi
static const int MARKER_GAP_HEIGHT = 40;  // Wysokość przerwy na środku linii
static const int CLOSE_DISTANCE = 20;     // Odległość w px uznawana za "bliską"
static const int NEAR_DISTANCE = 50;      // Odległość w px uznawana za "średnią"


// ============================================================================
//   BEZPIECZEŃSTWO SPRZĘTOWE - definicje extern
// ============================================================================

// Deklarujemy, że te zmienne są zdefiniowane w głównym pliku
extern SemaphoreHandle_t hardwareMutex;
extern volatile bool hardwareBusy;

// Deklarujemy funkcje bezpieczeństwa
extern bool safeHardwareSwitch(void (*func)(void), const char* operation);
extern void logHardwareState();


//-=-=-=-==-==-=-=-=-==-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=-=//



static void osc_pro_draw_time_scale() {

  const int TIME_SCALE_H = 14;
  const int TIME_SCALE_Y = WAVE_Y_TOP - TIME_SCALE_H;

  const int W = OSC_W;
  const int M = 18;
  const int X_LEFT  = M;
  const int X_RIGHT = W - M;
  const int X_MID   = W / 2;

  // === WYCZYŚĆ PAS (TYLKO TEN OBSZAR) ===
  tft.fillRect(0, TIME_SCALE_Y, W, TIME_SCALE_H, COL_BG);

  // === CZAS ===
  int visible_samples = OSC_W / (int)osc_zoom;
  float us_per_sample = 1e6f / OSC_I2S_SAMPLE_RATE;
  float total_us = visible_samples * us_per_sample;
  if (total_us < 1.0f) total_us = 1.0f;

  auto fmt = [](char* b, size_t n, float us) {
    if (us < 1000) snprintf(b, n, "%.0fus", us);
    else           snprintf(b, n, "%.1fms", us / 1000.0f);
  };

  char txtL[12], txtM[12], txtR[12];
  fmt(txtL, sizeof(txtL), 0);
  fmt(txtM, sizeof(txtM), total_us / 2);
  fmt(txtR, sizeof(txtR), total_us);

  // === TICKI ===
  int samples_major = visible_samples / 4;
  if (samples_major < 10) samples_major = 10;
  int samples_minor = samples_major / 5;

  int tickBaseY = TIME_SCALE_Y + TIME_SCALE_H - 2;

  for (int s = 0; s <= visible_samples; s += samples_minor) {
    int x = map(s, 0, visible_samples, X_LEFT, X_RIGHT);
    tft.drawFastVLine(x, tickBaseY - 2, 2, TFT_DARKGREY);
  }

  for (int s = 0; s <= visible_samples; s += samples_major) {
    int x = map(s, 0, visible_samples, X_LEFT, X_RIGHT);
    tft.drawFastVLine(x, tickBaseY - 6, 6, TFT_LIGHTGREY);
  }

  // === OPISY ===
  tft.setTextFont(1);
  tft.setTextColor(TFT_WHITE, COL_BG);
  tft.setTextDatum(BC_DATUM);

  tft.drawString(txtL, X_LEFT,  TIME_SCALE_Y + TIME_SCALE_H - 1);
  tft.drawString(txtM, X_MID,   TIME_SCALE_Y + TIME_SCALE_H - 1);
  tft.drawString(txtR, X_RIGHT, TIME_SCALE_Y + TIME_SCALE_H - 1);
}





static void osc_draw_all_info() {
  // Jeśli nie ma ani bajtu ani markerów - wyjdź
  if (!last_byte_valid && !(osc_markerA_active && osc_markerB_active)) 
    return;
  
  // wyczyść cały obszar opisu – bez resztek dłuższych napisów
  tft.fillRect(0, layout.hex_y - 18, OSC_W, 44, COL_BG);
  tft.setTextDatum(TL_DATUM);
  tft.setTextFont(1);
  
  // ============================================
  // 1. LAST BYTE INFO (HEX/DEC/ASCII + BINARY)
  // ============================================
  if (last_byte_valid) {
    // HEX/DEC/ASCII - jak wcześniej
    char line1[64];
    sprintf(line1, "HEX: %02X  DEC: %3d  ASCII: '%c'",
            last_rs232_byte, last_rs232_byte, last_ascii_char);
    
    tft.setTextColor(TFT_LIGHTGREY, COL_BG);
    tft.drawString(line1, layout.hex_x, layout.hex_y);
    
    // Binary bits (obok) - jak wcześniej
    tft.setTextColor(TFT_LIGHTGREY, COL_BG);
    tft.drawString("BIN:", layout.hex_x + 290, layout.hex_y);
    
    int binX = layout.hex_x + 315;
    for (int i = 7; i >= 0; i--) {  // MSB first
      bool bit_value = (last_rs232_byte >> i) & 1;
      tft.setTextColor(bit_value ? TFT_GREEN : TFT_RED, COL_BG);
      tft.drawChar(bit_value ? '1' : '0', binX, layout.hex_y);
      binX += 9;
      if (i == 4) binX += 5;  // Separator
    }
    
    // Parity info (poniżej) - jak wcześniej
    int parity = 0;
    for (int i = 0; i < 8; i++) {
      parity ^= ((last_rs232_byte >> i) & 1);
    }
    
    char line2[128];
    sprintf(line2, "Parity: %s  Bits: %d  Stop: %d  Baud: %d",
            parity ? "ODD" : "EVEN",
            RS232_BITS,
            RS232_STOP_BITS,
            rs232_baud_test);
    
    tft.setTextColor(TFT_LIGHTGREY, COL_BG);
    tft.drawString(line2, layout.hex_x, layout.hex_y + 15);
    
    // RS232 frame visualization - TERAZ PO PRAWEJ STRONIE, NA POZIOMIE PARITY
    // Ustaw Y na tym samym poziomie co Parity (layout.hex_y + 15)
    layout.frame_label_y = layout.hex_y - 15;  // Taki sam offset jak Parity
    
    tft.setTextColor(TFT_LIGHTGREY, COL_BG);
    tft.drawString("Frame:", layout.frame_label_x, layout.frame_label_y);
    
    // START bit - dalej po prawej od "Frame:"
    tft.setTextColor(TFT_YELLOW, COL_BG);
    tft.drawString("S", layout.frame_label_x + 50, layout.frame_label_y);
    
    // 8 DATA bits (LSB first) - kontynuacja po prawej
    int x = layout.frame_label_x + 62;
    for (int i = 0; i < 8; i++) {
      bool bit_value = (last_rs232_byte >> i) & 1;
      tft.setTextColor(bit_value ? TFT_GREEN : TFT_RED, COL_BG);
      tft.drawChar(bit_value ? '1' : '0', x, layout.frame_label_y);
      x += 12;
    }
    
    // STOP bit - na końcu
    tft.setTextColor(TFT_YELLOW, COL_BG);
    tft.drawString("P", x, layout.frame_label_y);
  }
  
  // ============================================
  // 2. MARKER INFO (A-B, Bit time) - jak wcześniej
  // ============================================
  if (osc_markerA_active && osc_markerB_active) {
    float dt_us, bit_us;
    if (osc_pro_get_delta_time(dt_us, bit_us)) {
      char marker_buf[64];
      if (bit_us > 0)
        snprintf(marker_buf, sizeof(marker_buf), "A-B: %.1fus  = %.0f Bd (1 bit)", dt_us, 1e6f / bit_us);
      else
        snprintf(marker_buf, sizeof(marker_buf), "A-B: %.1fus", dt_us);
      
      tft.setTextColor(TFT_YELLOW, COL_BG);
      tft.drawString(marker_buf, layout.marker_x - 190, layout.marker_y -28);
    }
  }
}


// Struktura pozycji dla każdego elementu
// Struktura dla pojedynczego elementu
struct InfoElement {
  int x;
  int y;
  bool enabled;
  uint16_t color;
  uint8_t font;
};

// Struktura dla tablicy bitów
struct BitArrayElement {
  InfoElement bits[8];
};






static void osc_pro_build_grid_sprite() {
  if (oscGridReady) return;
  
  int H = WAVE_Y_BOTTOM - WAVE_Y_TOP;
  oscGridSprite.setColorDepth(8);
  oscGridSprite.createSprite(OSC_W, H);
  if (!oscGridSprite.created()) {
    Serial.printf("[OSC] ERROR: grid sprite alloc failed (free %u, max block %u)\n",
                  (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
  }
  oscGridSprite.fillSprite(COL_BG);
  
  // SIATKA BEZ ETYKIET BITÓW
  for (int x = 0; x < OSC_W; x += 50) {
    uint16_t c = (x % 100 == 0) ? COL_GRID2 : COL_GRID;
    oscGridSprite.drawLine(x, 0, x, H, c);
  }
  for (int y = 0; y < H; y += 50) {
    uint16_t c = (y % 100 == 0) ? COL_GRID2 : COL_GRID;
    oscGridSprite.drawLine(0, y, OSC_W, y, c);
  }
  
  oscGridReady = true;
}









int pos = osc_find_start_edge_stream_safe();



static int osc_find_start_edge(int from, int to) {

  if (from < 1) from = 1;
  if (to >= OSC_I2S_SAMPLES) to = OSC_I2S_SAMPLES - 1;

  for (int i = from; i < to; i++) {
    if (osc_frame[i - 1] == 1 && osc_frame[i] == 0) {
      return i;  // START
    }
  }
  return -1;
}

static void osc_marker_setA(int sample) {
  osc_markerA = constrain(sample, 0, OSC_I2S_SAMPLES - 1);
  osc_markerA_active = true;
}

static void osc_marker_setB(int sample) {
  osc_markerB = constrain(sample, 0, OSC_I2S_SAMPLES - 1);
  osc_markerB_active = true;
}





static inline void osc_stream_push(uint8_t level) {
  if (osc_stream_pos < OSC_I2S_SAMPLES) {
    osc_stream_buf[osc_stream_pos++] = level ? 1 : 0;
  }
}





void osc_stream_push_byte(uint8_t b) {
  if (!osc_stream_active) return;
  
  // Sprawdź czy mamy miejsce w buforze
  int needed = osc_samples_per_bit_local() * 10;  // 10 bitów na bajt
  
  if (osc_stream_pos + needed > OSC_I2S_SAMPLES) {
    Serial.printf("[STREAM] Buffer full at pos %d (needed %d more)\n", 
                  osc_stream_pos, needed);
    return;
  }
  
  // START bit (0)
  osc_stream_push_bit(0);
  
  // DATA bits (LSB first)
  for (int i = 0; i < 8; i++) {
    osc_stream_push_bit((b >> i) & 1);
  }
  
  // STOP bit (1)
  osc_stream_push_bit(1);
  
  Serial.printf("[STREAM] Byte 0x%02X added, pos=%d\n", b, osc_stream_pos);
}


void osc_stream_idle_bits(int bits) {
  if (!osc_stream_active) return;
  
  int spb = osc_samples_per_bit_local();
  
  for (int i = 0; i < bits; i++) {
    // Sprawdź miejsce przed dodaniem każdego bitu
    if (osc_stream_pos + spb > OSC_I2S_SAMPLES) {
      // Jeśli brakuje miejsca, dodaj tylko tyle próbek ile się zmieści
      int remaining = OSC_I2S_SAMPLES - osc_stream_pos;
      if (remaining > 0) {
        for (int j = 0; j < remaining; j++) {
          osc_stream_buf[osc_stream_pos++] = 1;
        }
        Serial.printf("[IDLE] Partial: added %d samples (no space for full bit)\n", remaining);
      }
      return;
    }
    
    // Dodaj pełny bit IDLE
    for (int s = 0; s < spb; s++) {
      osc_stream_buf[osc_stream_pos++] = 1;
    }
  }
}


static void osc_stream_push_bit(uint8_t bit) {
  if (!osc_stream_active) return;
  
  int spb = osc_samples_per_bit_local();
  
  // Sprawdź czy mamy miejsce
  if (osc_stream_pos + spb > OSC_I2S_SAMPLES) {
    Serial.printf("[STREAM] Cannot add bit, buffer full at pos %d\n", osc_stream_pos);
    return;
  }
  
  for (int i = 0; i < spb; i++) {
    osc_stream_buf[osc_stream_pos++] = bit ? 1 : 0;
  }
}










static bool osc_pro_get_delta_time(
  float& dt_us,
  float& bit_time_us) {
  if (!osc_markerA_active || !osc_markerB_active) return false;

  int ds = abs(osc_markerB - osc_markerA);
  dt_us = (ds / OSC_SAMPLE_RATE) * 1e6f;

  // Zakładamy RS232: 1 bit = odległość A→B
  bit_time_us = dt_us;

  return true;
}












static void osc_pro_draw_baud_info_above_hex() {//rysowanie 9600 baud/X bits
  if (!osc_active) return;

  // Niezależne offsety Y POZYCJA W PIONIE 
  const int BAUD_INFO_OFFSET = - 5;   // 9600 baud (ms/bit)
  const int BITS_INFO_OFFSET = 32;    // ~X bits

  int baud_y = RS232_LINE1_Y + BAUD_INFO_OFFSET;
  int bits_y = RS232_LINE1_Y + BITS_INFO_OFFSET;

  // Obliczenia
  float bit_time_ms = 1000.0f / (float)rs232_baud_test;
  int visible_samples = OSC_W / (int)osc_zoom;
  float total_time_ms = (visible_samples / (float)OSC_I2S_SAMPLE_RATE) * 1000.0f;
  int bits_on_screen = (bit_time_ms > 0) ? (int)(total_time_ms / bit_time_ms) : 0;

  // Lewa strona – BAUD
  tft.setTextFont(1);
  tft.setTextColor(TFT_CYAN, COL_BG);
  tft.setTextDatum(TL_DATUM);

  char left_info[32];
  sprintf(left_info, "%d baud (%.3fms/bit)", rs232_baud_test, bit_time_ms);
  tft.fillRect(0, baud_y, 190, 9, COL_BG);
  tft.drawString(left_info, 10, baud_y);

  // Prawa strona – BITS
  if (bits_on_screen > 0) {
    tft.setTextColor(TFT_CYAN, COL_BG);
    tft.setTextDatum(TR_DATUM);

    char right_info[24];//rysowanie po prawej
    sprintf(right_info, "~%d bits", bits_on_screen);
    tft.fillRect(OSC_W - 70, bits_y, 70, 9, COL_BG);
    tft.drawString(right_info, OSC_W - 6, bits_y);
  }
}





static void osc_pro_draw_decoder_line() {

  // tło
  tft.fillRect(
    0,
    DECODER_Y,
    OSC_W,
    DECODER_H,
    COL_BG);

  char ascii =
    (rs232_byte >= 32 && rs232_byte <= 126)
      ? rs232_byte
      : '.';

  char buf[32];
  snprintf(buf, sizeof(buf),
           "RX: 0x%02X   ASCII: '%c'",
           rs232_byte, ascii);

  tft.setTextDatum(TL_DATUM);
  tft.setTextFont(2);
  tft.setTextColor(TFT_CYAN, COL_BG);

  }







/*
===============================================================================
    osc_pro_i2s_init()
-------------------------------------------------------------------------------
    Inicjalizuje sterownik I2S w trybie odbioru danych.
    Konfiguruje DMA, ustawia piny i startuje buforowanie.
===============================================================================
*/
void osc_pro_i2s_init() {
  i2s_driver_uninstall(I2S_NUM_0);
  i2s_driver_install(I2S_NUM_0, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &i2s_pin_config);

  i2s_zero_dma_buffer(I2S_NUM_0);
  i2s_start(I2S_NUM_0);

  Serial.println("[OSC PRO] I2S INIT OK");
}



/*
===============================================================================
    osc_pro_start_capture() / osc_pro_stop_capture()
-------------------------------------------------------------------------------
    Włącza/wyłącza przechwytywanie danych z DMA.
===============================================================================
*/
void osc_pro_start_capture() {
  osc_frame_ready = false;
  osc_scroll_offset = 0;
  i2s_zero_dma_buffer(I2S_NUM_0);
  i2s_start(I2S_NUM_0);
}

void osc_pro_stop_capture() {
  i2s_stop(I2S_NUM_0);
}




bool osc_pro_read_dma_frame() {

  if (osc_hold_active)
    return false;   // ⛔ NIE CZYTAJ DMA W HOLD
  
  if (osc_frame_locked) {
    return false;  // NIE aktualizuj ramki w trakcie rysowania
  }

  size_t br = 0;

  if (!osc_active)
    return false;

  // =====================================================
  // TRYB STREAM (USB / TEST) - POPRAWIONE
  // =====================================================
  static uint32_t stream_display_start = 0;
  static bool displaying_stream = false;

  if (osc_stream_active || displaying_stream) {
    
    // Określ długość strumienia do wyświetlenia
    int n = osc_stream_len;  // Użyj zamrożonej długości
    
    if (n <= 0) {
      n = osc_stream_pos;  // Fallback
    }
    
    if (n > OSC_I2S_SAMPLES) {
      n = OSC_I2S_SAMPLES;
    }

    // DEBUG: Sprawdź co mamy w buforze
    if (displaying_stream == false && n > 0) {
      Serial.printf("[STREAM-DMA] Displaying %d samples, first few: ", n);
      
      // POPRAWIONE: Użyj własnej funkcji zamiast min()
      int debug_limit = (n < 10) ? n : 10;
      for (int i = 0; i < debug_limit; i++) {
        Serial.printf("%d ", osc_stream_buf[i]);
      }
      Serial.println();
      
      stream_display_start = millis();
      displaying_stream = true;
    }

    // Kopiuj dane ze strumienia do osc_frame
    for (int i = 0; i < n; i++) {
      osc_frame[i] = osc_stream_buf[i] ? 1 : 0;
    }

    // Resztę wypełnij IDLE
    for (int i = n; i < OSC_I2S_SAMPLES; i++) {
      osc_frame[i] = 1;
    }

    // Auto-zakończenie po 2 sekundach (nie 40ms!)
    if (displaying_stream && millis() - stream_display_start > 2000) {
      Serial.println("[STREAM-DMA] Auto-ending stream display");
      osc_stream_active = false;
      displaying_stream = false;
      osc_stream_len = 0;
      osc_stream_pos = 0;
      
      // Wypełnij IDLE
      for (int i = 0; i < OSC_I2S_SAMPLES; i++) {
        osc_frame[i] = 1;
      }
    }

    return true;
  }

  // =====================================================
  // TRYB DMA / I2S (PRAWDZIWY SYGNAŁ)
  // =====================================================
  TickType_t timeout =
    (osc_run_mode == RUN_SINGLE)
      ? pdMS_TO_TICKS(100)
      : portMAX_DELAY;

  esp_err_t e = i2s_read(
    I2S_NUM_0,
    osc_rawbuf,
    OSC_I2S_SAMPLES * 2,
    &br,
    timeout);

  if (e == ESP_ERR_TIMEOUT)
    return false;

  if (e != ESP_OK || br < OSC_I2S_SAMPLES * 2)
    return false;

  uint16_t* raw16 = (uint16_t*)osc_rawbuf;

  // --- konwersja do logiki ---
  // Każde 16-bitowe słowo I2S to 16 kolejnych próbek linii DATA.
  // Stały próg (większość jedynek), a NIE średnia z bufora – przy
  // linii stale w IDLE średnia = 0xFFFF i wszystko wychodziło jako 0.
  for (int i = 0; i < OSC_I2S_SAMPLES; i++) {
    osc_frame[i] = (__builtin_popcount(raw16[i]) >= 8) ? 1 : 0;
  }

  // =====================================================
  // TRIGGER (TYLKO DMA)
  // =====================================================
  if (osc_trigger_enabled && !osc_hold_active) {
    osc_trigger_pos = osc_find_start_edge(0, OSC_I2S_SAMPLES);
    osc_trig_arm();
  }

  return true;
}



// ---------------------------------------------------------------------
// Wykrycie ramki RS232 (START + 8 danych + STOP) – wszystko w BITACH:
//  - zbocze 1->0 poprzedzone ciszą (IDLE=1) przez minIdleBits,
//  - środek bitu START = 0, środek bitu STOP = 1.
// Najpierw szukamy startu po dłuższej ciszy (pewna synchronizacja),
// potem – po zwykłym bicie STOP (bajty jeden za drugim).
// ---------------------------------------------------------------------
static bool osc_find_frame(float minIdleBits, bool firstEdgeOnly) {
  int baud = rs232_baud_test > 0 ? rs232_baud_test : 9600;
  float bt = OSC_SAMPLE_RATE / (float)baud;        // próbek na bit
  if (bt < 2.0f) return false;                      // za mało próbek na bit

  int frameLen = (int)(10.0f * bt + 0.5f);
  int idleNeed = (int)(minIdleBits * bt);
  if (idleNeed < 1) idleNeed = 1;

  for (int i = 1; i + frameLen < OSC_I2S_SAMPLES; i++) {
    if (!(osc_frame[i - 1] == 1 && osc_frame[i] == 0)) continue;
    if (i < idleNeed) {
      if (firstEdgeOnly) return false;
      continue;
    }

    bool idleOk = true;
    for (int k = i - idleNeed; k < i; k++) {
      if (osc_frame[k] == 0) { idleOk = false; break; }
    }

    bool ok = idleOk &&
              osc_frame[i + (int)(0.5f * bt)] == 0 &&   // START = 0
              osc_frame[i + (int)(9.5f * bt)] == 1;     // STOP  = 1
    if (!ok) {
      if (firstEdgeOnly) return false;   // tylko pierwsze zbocze w buforze
      continue;
    }

    rs232_start_idx = i;
    rs232_stop_idx = i + frameLen;   // koniec bitu STOP
    return true;
  }
  return false;
}

// Ile kolejnych, poprawnych ramek (START=0, STOP=1) zaczyna się od pozycji i.
// Między ramkami dopuszczamy ciszę – kolejny START szukamy w oknie 3 bitów.
static int osc_chain_len(int i, float bt) {
  int n = 0;
  int frameLen = (int)(10.0f * bt + 0.5f);
  while (i >= 1 && i + frameLen < OSC_I2S_SAMPLES) {
    if (osc_frame[i + (int)(0.5f * bt)] != 0) break;
    if (osc_frame[i + (int)(9.5f * bt)] != 1) break;
    n++;
    int next = -1;
    int from = i + (int)(9.5f * bt) + 1;   // od środka bitu STOP (zaokrąglenia!)
    int to = i + frameLen + (int)(3.0f * bt);
    for (int k = from; k < to && k < OSC_I2S_SAMPLES; k++) {
      if (osc_frame[k - 1] == 1 && osc_frame[k] == 0) { next = k; break; }
    }
    if (next < 0) break;
    i = next;
  }
  return n;
}

static bool osc_rs232_detect_frame_with_markers() {
  rs232_start_idx = -1;
  rs232_stop_idx = -1;

  int baud = rs232_baud_test > 0 ? rs232_baud_test : 9600;
  float bt = OSC_SAMPLE_RATE / (float)baud;
  if (bt < 2.0f) return false;

  // 1) Kandydat "pierwsze zbocze po ciszy na początku bufora" (typowo po triggerze)
  int firstI = -1, firstN = 0;
  if (osc_find_frame(1.0f, true)) {
    firstI = rs232_start_idx;
    firstN = osc_chain_len(firstI, bt);
  }

  // 2) Zbocze, od którego zaczyna się NAJDŁUŻSZY łańcuch poprawnych ramek
  //    (gdy bufor zaczyna się w środku transmisji)
  int bestI = -1, bestN = 0;
  int limit = (int)(11.0f * bt);   // prawdziwy START musi być w pierwszych ~11 bitach
  for (int i = 1; i < limit && i < OSC_I2S_SAMPLES; i++) {
    if (!(osc_frame[i - 1] == 1 && osc_frame[i] == 0)) continue;
    int n = osc_chain_len(i, bt);
    if (n > bestN) { bestN = n; bestI = i; }
  }
  // Pierwsze zbocze wygrywa, jeśli jego łańcuch jest co najmniej tak długi
  if (firstI >= 0 && firstN >= bestN) { bestI = firstI; bestN = firstN; }

  if (bestI >= 0) {
    rs232_start_idx = bestI;
    rs232_stop_idx = bestI + (int)(10.0f * bt + 0.5f);
    return true;
  }
  return false;
}



/*
===============================================================================
    Triggery – trig_match(prev, now)
-------------------------------------------------------------------------------
    Implementacja logiki triggerowania:

    • TRIG_ANY  — każde przejście 0 ↔ 1
    • TRIG_RISE — zbocze narastające
    • TRIG_FALL — zbocze opadające

    Używa historii dwóch ostatnich próbek, aby unikać drgań.
===============================================================================
*/
static inline bool trig_match(uint8_t prev, uint8_t now) {
  static uint8_t hist = 0;
  hist = (hist << 1) | now;

  switch (osc_trigger_mode) {
    case TRIG_ANY:
      return (prev != now);

    case TRIG_RISE:
      return (hist & 0b11) == 0b01;  // 0→1

    case TRIG_FALL:
      return (hist & 0b11) == 0b10;  // 1→0
  }
  return false;
}




bool osc_rs232_decode_byte(uint8_t& outByte) {
  const float sampleRate = OSC_I2S_SAMPLE_RATE;
  const float bitTime = sampleRate / rs232_baud_test;  // UŻYJ ZMIENNEJ, NIE STAŁEJ

  if (rs232_start_idx < 0 || rs232_baud_test <= 0) {
    return false;
  }

  int startIndex = rs232_start_idx;
  uint8_t value = 0;

  // Pobierz próbki w środku każdego bitu danych (8 bitów)
  for (int bit = 0; bit < 8; bit++) {
    // bit danych k leży ZA bitem START: środek = start + (k + 1.5) * bitTime
    int sampleIndex = startIndex + (int)((bit + 1.5f) * bitTime);

    if (sampleIndex >= OSC_I2S_SAMPLES) {
      return false;
    }

    if (osc_frame[sampleIndex]) {
      value |= (1 << bit);  // LSB first
    }
  }

  outByte = value;
  return true;
}

void osc_pro_process_frame() {
  if (!osc_active)
    return;

  int trigIndex = -1;

  // ------------------------------------------------
  // Szukanie triggera (tylko do stabilizacji / HOLD)
  // ------------------------------------------------
  if (osc_trigger_mode != TRIG_ANY) {
    for (int i = 1; i < OSC_I2S_SAMPLES; i++) {
      if (trig_match(osc_frame[i - 1], osc_frame[i])) {
        trigIndex = i;
        break;
      }
    }
  }

  // =================================================
  // AUTO — ZAWSZE RYSUJ
  // =================================================
  if (osc_run_mode == RUN_AUTO) {

    // bool fullFrame = osc_rs232_full_frame_detected();
    bool fullFrame = osc_rs232_detect_frame_with_markers();


    if (fullFrame) {

      if (trigIndex >= 0) {
        int shift = trigIndex - (OSC_I2S_SAMPLES * osc_pretrigger / 100);
        if (shift < 0) shift = 0;

        int visible = OSC_W / (int)osc_zoom;
        if (shift > OSC_I2S_SAMPLES - visible)
          shift = OSC_I2S_SAMPLES - visible;

        osc_scroll_offset = (osc_scroll_offset * 3 + shift) / 4;
      }

      // ===== HOLD TYLKO DLA PEŁNEJ RAMKI =====
      {
        uint8_t hb;
        if (osc_rs232_decode_byte(hb)) osc_hist_push(hb);
      }
      osc_hold_active = true;
      osc_hold_until = millis() + 1200;
    }

    // ===============================
    // DEKODOWANIE RS232 – ZAWSZE
    // ===============================
    uint8_t b;
    if (osc_rs232_decode_byte(b)) {
      rs232_byte = b;
      rs232_byte_valid = true;

      // ZAPISZ wszystkie dane jako ostatnie
      last_rs232_byte = b;
      last_ascii_char = (b >= 32 && b <= 126) ? b : '.';
      last_byte_valid = true;

      // Zapisz wszystkie bity (S + 8 data + P) - to wymaga wykrycia pełnej ramki
      if (rs232_start_idx >= 0 && rs232_stop_idx >= 0) {
        const float bitTime = OSC_SAMPLE_RATE / rs232_baud_test;

        // START bit (zawsze 0)
        last_bits[0] = 0;

        // 8 bitów danych (LSB first)
        for (int i = 0; i < 8; i++) {
          int sampleIndex = rs232_start_idx + (int)((i + 1.5f) * bitTime);
          if (sampleIndex < OSC_I2S_SAMPLES) {
            last_bits[i + 1] = osc_frame[sampleIndex];
          }
        }

        // STOP bit (zawsze 1)
        last_bits[9] = 1;
      }
    }



    osc_frame_ready = true;
    return;
  }
}













// ============================================================================
//  drawOscProScreen() – wrapper zgodny ze starym API
//  Umożliwia kompatybilność z kodem, który nadal odwołuje się do tej funkcji.
// ============================================================================
void drawOscProScreen() {
  // 1. Siatka
  //  osc_pro_draw_grid();

  // 2. Status + waveform + markery
  osc_pro_drawFrame();

  // 3. Softkeys
  osc_pro_draw_soft_keys();
}

// HOLD ma stałe miejsce w prawym rogu paska statusu (x 404..479) – chipy kończą się wcześniej
static const int OSC_HOLD_X = BEZEL_X;
static const int OSC_HOLD_W = SCREEN_W - BEZEL_X - 2;
static void osc_pro_clear_hold_area() {
  tft.fillRect(OSC_HOLD_X, 0, SCREEN_W - OSC_HOLD_X, UI_STATUS_H, INS_STATUS_BG);
}




static void osc_pro_draw_hold() {
  static int last_bucket = -1;     // 100ms bucket
  static bool last_active = false; // żeby wykryć wyjście z HOLD

  // --- jeśli HOLD już nieaktywny: wyczyść i zresetuj cache ---
  if (!osc_hold_active) {
    if (last_active) {
      osc_pro_clear_hold_area();   // <- KLUCZ: znika zawsze
    }
    last_active = false;
    last_bucket = -1;
    return;
  }

  last_active = true;

  int32_t remaining = (int32_t)osc_hold_until - (int32_t)millis();
  if (remaining < 0) remaining = 0;

  // Bucket co 100ms
  int bucket = remaining / 100;
  if (bucket == last_bucket) return;   // nic się nie zmieniło -> nie rysuj
  last_bucket = bucket;

  // --- przygotuj tekst ---
  char txt[16];
  if (remaining >= 5000) {
    // powyżej 5s pokazuj tylko sekundy
    snprintf(txt, sizeof(txt), "HOLD %lds", (long)(remaining / 1000));
  } else if (remaining >= 1000) {
    // 1.0–4.9s z 0.1s
    int deci = (remaining % 1000) / 100;
    snprintf(txt, sizeof(txt), "HOLD %ld.%ds", (long)(remaining / 1000), deci);
  } else {
    // poniżej 1s ms
    snprintf(txt, sizeof(txt), "HOLD %ldms", (long)remaining);
  }

  osc_pro_clear_hold_area();
  const int bh = 13, by = (UI_STATUS_H - bh) / 2;
  tft.fillRoundRect(OSC_HOLD_X, by, OSC_HOLD_W, bh, 3, TFT_RED);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_WHITE, TFT_RED);
  tft.drawString(txt, OSC_HOLD_X + OSC_HOLD_W / 2, by + bh / 2 + 1, 1);
}











// Funkcja synchronizacji baud rate z innymi modułami
void osc_sync_baud_rate(int baud) {
  if (baud < 300) baud = 300;
  if (baud > 115200) baud = 115200;

  rs232_baud_test = baud;

  Serial.printf("[OSC] Baud rate synced: %d\n", baud);

  // Automatycznie dostosuj widok
  if (osc_active) {
    osc_auto_adjust_view_for_baud(baud);

    // Dodatkowo: zresetuj strumień jeśli był aktywny
    if (osc_stream_active) {
      osc_reset_stream();
    }
  }
}

// Funkcja automatycznego dostosowania widoku
void osc_auto_adjust_view_for_baud(int baud) {
  if (!osc_active) return;

  int spb = OSC_I2S_SAMPLE_RATE / baud;
  if (spb < 1) spb = 1;

  // Reguła: pokaż około 15-20 bitów na ekranie
  int target_bits = 18;
  int needed_width = target_bits * spb;

  // Największe powiększenie, przy którym ramka (~18 bitów) jeszcze się mieści
  if (needed_width <= OSC_W / 4)      osc_zoom = ZOOM_X4;
  else if (needed_width <= OSC_W / 2) osc_zoom = ZOOM_X2;
  else                                osc_zoom = ZOOM_X1;

  // Wycentruj
  int visible = OSC_W / (int)osc_zoom;
  osc_scroll_offset = (OSC_I2S_SAMPLES / 2) - (visible / 2);
  osc_scroll_offset = constrain(osc_scroll_offset, 0, OSC_I2S_SAMPLES - visible);

  Serial.printf("[OSC] Auto-adjusted for baud %d: zoom=x%d, offset=%d, spb=%d\n",
                baud, (int)osc_zoom, osc_scroll_offset, spb);

  // Wymuś przerysowanie
  osc_frame_ready = true;
}



static int osc_chip(int x, const char* txt, uint16_t col, bool filled) {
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

static void osc_pro_draw_status() {
  static int last_zoom = -1, last_pre = -1, last_mode = -1, last_trig = -1, last_baud = -1;
  if (!osc_status_force_redraw && last_zoom == osc_zoom && last_pre == osc_pretrigger &&
      last_mode == osc_run_mode && last_trig == osc_trigger_mode && last_baud == rs232_baud_test)
    return;
  osc_status_force_redraw = false;
  last_zoom = osc_zoom; last_pre = osc_pretrigger; last_mode = osc_run_mode;
  last_trig = osc_trigger_mode; last_baud = rs232_baud_test;

  UI_DrawStatusFrame();
  char b[24];
  int x = 2;
  x = osc_chip(x, "OSC", KS.text_primary, true);
  x = osc_chip(x, "CH A", INS_CH_A, false);
  x = osc_chip(x, osc_run_mode == RUN_AUTO ? "AUTO" : "SINGLE",
               osc_run_mode == RUN_AUTO ? INS_OK : INS_WARN, true);
  snprintf(b, sizeof(b), "TRIG %s", osc_trigger_mode == TRIG_ANY ? "ANY" : osc_trigger_mode == TRIG_RISE ? "RISE" : "FALL");
  x = osc_chip(x, b, INS_CH_A, false);
  snprintf(b, sizeof(b), "x%d", (int)osc_zoom);
  x = osc_chip(x, b, KS.text_primary, false);
  snprintf(b, sizeof(b), "PRE %d%%", osc_pretrigger);
  x = osc_chip(x, b, 0xFD20, false);
  snprintf(b, sizeof(b), "%d Bd", rs232_baud_test);
  x = osc_chip(x, b, INS_WARN, false);
  osc_bezel_draw_all();
}





static void osc_pro_draw_waveform() {

  // 1. wyczyść sprite
  oscWaveSprite.fillSprite(COL_BG);

  const int H = WAVE_Y_BOTTOM - WAVE_Y_TOP;

  // 2. SIATKA (STATYCZNA)
  for (int x = 0; x < OSC_W; x += 50) {
    uint16_t c = (x % 100 == 0) ? COL_GRID2 : COL_GRID;
    oscWaveSprite.drawLine(x, 0, x, H, c);
  }
  for (int y = 0; y < H; y += 50) {
    uint16_t c = (y % 100 == 0) ? COL_GRID2 : COL_GRID;
    oscWaveSprite.drawLine(0, y, OSC_W, y, c);
  }

  // 3. BIT LABELS (TU!)
  oscWaveSprite.setTextFont(1);
  oscWaveSprite.setTextColor(TFT_LIGHTGREY, COL_BG);
  oscWaveSprite.setTextDatum(TC_DATUM);

  for (int i = 0; i < 10; i++) {
    int x = i * (OSC_W / 10) + (OSC_W / 20);
    oscWaveSprite.drawString(
      (i == 0) ? "S" : (i == 9) ? "P" : String(i - 1),
      x, 2
    );
  }

  // 4. WAVEFORM
  int spb = osc_samples_per_bit_local();
  if (spb <= 0) return;

  int start = osc_scroll_offset;
  const int pad = (osc_zoom == 1) ? 6 : 18;
  const int highY = pad;
  const int lowY  = H - pad;

  int lastY = -1;
  for (int x = 0; x < OSC_W; x++) {
    int s = start + x;
    if (s < 0 || s >= OSC_I2S_SAMPLES) break;

    int y = osc_frame[s] ? highY : lowY;

    if (lastY >= 0) {
      oscWaveSprite.drawLine(x - 1, lastY, x, lastY, COL_WAVE);
      if (y != lastY)
        oscWaveSprite.drawLine(x, lastY, x, y, COL_WAVE);
    }
    lastY = y;
  }

  // 5. PUSH (JEDEN)
  oscWaveSprite.pushSprite(0, WAVE_Y_TOP);
}




static inline void clear_marker_column(int x) {
  // Teraz markery są na spricie, więc nie trzeba czyścić na TFT
  // Zamiast tego odświeżamy cały sprite w następnej klatce
  // Możesz zostawić tę funkcję pustą lub usunąć jej wywołania
}



static inline int sample_to_x(int sample) {
  if (sample < 0) return -1;

  int visible = OSC_W / (int)osc_zoom;
  int startPos = osc_scroll_offset;

  if (sample < startPos || sample >= startPos + visible) return -1;   // poza ekranem
  return (sample - startPos) * (int)osc_zoom;
}



static void osc_pro_draw_markers() {
  // Teraz markery są rysowane w głównej funkcji drawFrame
  // Możesz zostawić tę funkcję pustą lub usunąć jej wywołanie
}
 








// =======================================================
// RS232 TEST STREAM – PRAWDZIWY STRUMIEŃ CZASU
// =======================================================

//static int osc_stream_pos = 0;
extern int rs232_baud_test;

void osc_stream_set_baud(int baud) {
  if (baud < 300) baud = 300;
  if (baud > 115200) baud = 115200;
  rs232_baud_test = baud;
}

int osc_stream_get_baud() {
  return rs232_baud_test;
}



void osc_pro_drawFrame() {
  if (!osc_active) return;
  osc_frame_locked = true;

  // 1. Narysuj status (TFT)
  osc_pro_draw_status();
  
  // 2. Przygotuj główny sprite (siatka + waveform + markery)
  if (!oscWaveSpriteReady) {
    int h = WAVE_Y_BOTTOM - WAVE_Y_TOP;
    oscWaveSprite.setColorDepth(8);
    oscWaveSprite.createSprite(OSC_W, h);
    oscWaveSpriteReady = true;
  }
  
  // 3. Wyczyść sprite
  oscWaveSprite.fillSprite(COL_BG);
  
  // 4. RYSUJ SIATKĘ NA SPRICIE
  for (int x = 0; x < OSC_W; x += 50) {
    uint16_t c = (x % 100 == 0) ? COL_GRID2 : COL_GRID;
    oscWaveSprite.drawLine(x, 0, x, WAVE_Y_BOTTOM - WAVE_Y_TOP, c);
  }
  for (int y = 0; y < (WAVE_Y_BOTTOM - WAVE_Y_TOP); y += 50) {
    uint16_t c = (y % 100 == 0) ? COL_GRID2 : COL_GRID;
    oscWaveSprite.drawLine(0, y, OSC_W, y, c);
  }
  
  // 5. RYSUJ WAVEFORM
  int spb = osc_samples_per_bit_local();
  if (spb > 0) {
    int start = osc_scroll_offset;
    const int pad = (osc_zoom == 1) ? 6 : 18;
    const int highY = pad;
    const int lowY  = (WAVE_Y_BOTTOM - WAVE_Y_TOP) - pad;
    
    int lastY = -1;
    for (int x = 0; x < OSC_W; x++) {
      int s = start + x / (int)osc_zoom;      // ZOOM xN = N pikseli na próbkę
      if (s < 0 || s >= OSC_I2S_SAMPLES) break;
      
      int y = osc_frame[s] ? highY : lowY;
      
      if (lastY >= 0) {
        oscWaveSprite.drawLine(x - 1, lastY, x, lastY, COL_WAVE);
        if (y != lastY)
          oscWaveSprite.drawLine(x, lastY, x, y, COL_WAVE);
      }
      lastY = y;
    }
  }
  
  // 6. RYSUJ MARKERY NA SPRICIE (PRZED pushSprite)
  markers_visible = false;
  
  // Marker PRE
  int preLineX = (OSC_W * osc_pretrigger) / 100;
  if (preLineX > 0 && preLineX < OSC_W) {
    int midY = (WAVE_Y_BOTTOM - WAVE_Y_TOP) / 2;
    int gapHeight = MARKER_GAP_HEIGHT;
    
    // Górna część
    int topStart = 10;
    int topEnd   = midY - gapHeight / 2;
    if (topEnd > topStart) {
      oscWaveSprite.drawFastVLine(preLineX, topStart, topEnd - topStart, COL_PRE);
    }
    
    // Dolna część
    int bottomStart = midY + gapHeight / 2;
    int bottomEnd   = (WAVE_Y_BOTTOM - WAVE_Y_TOP) - 15;
    if (bottomEnd > bottomStart) {
      oscWaveSprite.drawFastVLine(preLineX, bottomStart, bottomEnd - bottomStart, COL_PRE);
    }
    
    // Etykieta PRE (na górze sprite'a)
    oscWaveSprite.setTextFont(1);
    oscWaveSprite.setTextColor(COL_PRE, COL_BG);
    oscWaveSprite.setTextDatum(BC_DATUM);
    
    char preLabel[16];
    sprintf(preLabel, "PRE %d%%", osc_pretrigger);
    oscWaveSprite.drawString(preLabel, preLineX, 160);// <-- TU JEST 160 px od gór
    
    // Strzałka w dół (na dole sprite'a) - USUŃ, bo będzie na TFT
    // oscWaveSprite.setTextDatum(TC_DATUM);
    // oscWaveSprite.drawString("↓", preLineX, (WAVE_Y_BOTTOM - WAVE_Y_TOP) - 5);
    
    // Procent w środku
    oscWaveSprite.setTextDatum(MC_DATUM);
    oscWaveSprite.drawString("%", preLineX, midY);
    
    markers_visible = true;
  }
  
  // Markery START/STOP (jeśli są)
  int startX = sample_to_x(rs232_start_idx);
  int stopX  = sample_to_x(rs232_stop_idx);
  
  if (startX >= 0 && startX < OSC_W) {
    // Rysuj START marker
    const int DASH_LEN = 8;
    const int GAP_LEN = 4;
    
    for (int y = 0; y < (WAVE_Y_BOTTOM - WAVE_Y_TOP); y += DASH_LEN + GAP_LEN) {
      int yEnd = y + DASH_LEN;
      if (yEnd > (WAVE_Y_BOTTOM - WAVE_Y_TOP)) yEnd = (WAVE_Y_BOTTOM - WAVE_Y_TOP);
      oscWaveSprite.drawFastVLine(startX, y, yEnd - y, TFT_GREEN);
    }
    
    // Etykieta START (na górze sprite'a)
    oscWaveSprite.setTextFont(1);
    oscWaveSprite.setTextColor(TFT_GREEN, COL_BG);
    oscWaveSprite.setTextDatum(BC_DATUM);
    oscWaveSprite.drawString("START", startX, 2);
    
    markers_visible = true;
  }
  
  if (stopX >= 0 && stopX < OSC_W) {
    // Rysuj STOP marker
    const int DASH_LEN = 8;
    const int GAP_LEN = 4;
    
    for (int y = 0; y < (WAVE_Y_BOTTOM - WAVE_Y_TOP); y += DASH_LEN + GAP_LEN) {
      int yEnd = y + DASH_LEN;
      if (yEnd > (WAVE_Y_BOTTOM - WAVE_Y_TOP)) yEnd = (WAVE_Y_BOTTOM - WAVE_Y_TOP);
      oscWaveSprite.drawFastVLine(stopX, y, yEnd - y, TFT_RED);
    }
    
    // Etykieta STOP (na górze sprite'a)
    oscWaveSprite.setTextFont(1);
    oscWaveSprite.setTextColor(TFT_RED, COL_BG);
    oscWaveSprite.setTextDatum(BC_DATUM);
    oscWaveSprite.drawString("STOP", stopX, 2);
    
    markers_visible = true;
  }
  
  // Markery A/B (jeśli są)
  if (osc_markerA_active) {
    int ax = sample_to_x(osc_markerA);
    if (ax >= 0 && ax < OSC_W) {
      oscWaveSprite.drawFastVLine(ax, 0, WAVE_Y_BOTTOM - WAVE_Y_TOP, TFT_YELLOW);
      oscWaveSprite.setTextColor(TFT_YELLOW, COL_BG);
      oscWaveSprite.setTextDatum(TL_DATUM);
      oscWaveSprite.drawString("A", ax + 2, 2, 1);
      markers_visible = true;
    }
  }
  
  if (osc_markerB_active) {
    int bx = sample_to_x(osc_markerB);
    if (bx >= 0 && bx < OSC_W) {
      oscWaveSprite.drawFastVLine(bx, 0, WAVE_Y_BOTTOM - WAVE_Y_TOP, TFT_CYAN);
      oscWaveSprite.setTextColor(TFT_CYAN, COL_BG);
      oscWaveSprite.setTextDatum(TL_DATUM);
      oscWaveSprite.drawString("B", bx + 2, 2, 1);
      markers_visible = true;
    }
  }
  
  // 7. Push cały sprite na ekran
  oscWaveSprite.pushSprite(0, WAVE_Y_TOP);


  // Dodaj znaczniki czasu
  //osc_pro_draw_status();
osc_pro_draw_time_scale();  // <-- DODAJ TĘ LINIĘ
  
  // 8. RYSUJ STRZAŁKI PRE NA TFT (poniżej waveformu)
  if (preLineX > 0 && preLineX < OSC_W) {
    tft.setTextFont(1);
    tft.setTextColor(COL_PRE, COL_BG);
    tft.setTextDatum(TC_DATUM);
    tft.drawString("↓", preLineX, WAVE_Y_BOTTOM + 5);
  }
  
  // 9. Reszta UI (na TFT)
  if (last_byte_valid) {
    osc_draw_all_info();
  } else if (rs232_byte_valid) {
    osc_pro_draw_decoder_line();
  }
  osc_pro_draw_baud_info_above_hex();   // po opisie – nie zostanie zamazane
  
  // 10. Historia zdekodowanych bajtów
  if (osc_hist_dirty) {
    osc_hist_dirty = false;
    const int hy = 296;
    tft.fillRect(0, hy - 2, OSC_W, SCREEN_H - hy + 2, COL_BG);
    tft.drawFastHLine(0, hy - 4, OSC_W, INS_KEY_EDGE);
    tft.setTextFont(1);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(INS_DIM, COL_BG);
    tft.drawString("BAJTY:", 4, hy + 10);
    for (int i = 0; i < osc_hist_cnt; i++) {
      const int cx = 42 + i * 32;
      uint8_t v = osc_hist[i];
      uint16_t bg = i == 0 ? INS_CH_A : INS_KEY_BG;
      tft.fillRoundRect(cx, hy, 30, 20, 3, bg);
      char h[4]; snprintf(h, sizeof(h), "%02X", v);
      char a[2] = { (v >= 32 && v <= 126) ? (char)v : '.', 0 };
      tft.setTextDatum(TC_DATUM);
      tft.setTextColor(i == 0 ? TFT_BLACK : TFT_WHITE, bg);
      tft.drawString(h, cx + 15, hy + 2, 1);
      tft.setTextColor(i == 0 ? TFT_BLACK : INS_DIM, bg);
      tft.drawString(a, cx + 15, hy + 11, 1);
    }
    if (!osc_hist_cnt) {
      tft.setTextColor(INS_DIM, COL_BG);
      tft.drawString("brak - czekam na ramke RS232 na kanale A", 42, hy + 10);
    }
  }

  // 11. HOLD na końcu
  if (osc_hold_active) {
    osc_pro_draw_hold();
  }
  
  osc_frame_locked = false;
}



/*
===============================================================================
    SOFTKEYS – rysowanie i obsługa przycisków ekranowych
===============================================================================
*/


static const int OSC_BZ_H = 46, OSC_BZ_SP = 3;
static void osc_bezel_key(int i, bool pressed) {
  const char* lab = ""; const char* sub = nullptr; uint16_t col = KS.text_primary;
  static char subbuf[12];
  switch (i) {
    case 0: lab = osc_run_mode == RUN_AUTO ? "AUTO" : "SINGLE"; sub = "TRYB";
            col = osc_run_mode == RUN_AUTO ? INS_OK : INS_WARN; break;
    case 1: lab = "TRIG"; sub = osc_trigger_mode == TRIG_ANY ? "ANY" : osc_trigger_mode == TRIG_RISE ? "RISE" : "FALL";
            col = INS_CH_A; break;
    case 2: snprintf(subbuf, sizeof(subbuf), "%d %%", osc_pretrigger);
            lab = "PRE"; sub = subbuf; col = 0xFD20; break;
    case 3: snprintf(subbuf, sizeof(subbuf), "x%d", (int)osc_zoom);
            lab = "ZOOM"; sub = subbuf; col = KS.text_primary; break;
    case 4: lab = "CLEAR"; sub = "DEKODER"; col = INS_CH_B; break;
    default: lab = "EXIT"; sub = "MENU"; col = INS_ALARM; break;
  }
  UI_DrawKey(BEZEL_X, BEZEL_Y0 + i * (OSC_BZ_H + OSC_BZ_SP), BEZEL_W, OSC_BZ_H, lab, col, pressed, sub);
}
static void osc_bezel_draw_all() {
  for (int i = 0; i < 6; i++) osc_bezel_key(i, false);
}

void osc_pro_draw_soft_keys() {
  osc_bezel_draw_all();
}

static int osc_pro_softkey_hit(int x, int y) {
  // prawy bezel: strefa do krawędzi ekranu, przerwy należą do najbliższego klawisza
  if (x < BEZEL_X - 3 || y < BEZEL_Y0 - 4) return 0;
  int i = (y - BEZEL_Y0 + OSC_BZ_SP / 2) / (OSC_BZ_H + OSC_BZ_SP);
  if (i > 5) i = 5;
  osc_bezel_key(i, true);
  delay(100);
  osc_bezel_key(i, false);
  return i + 1;   // SK_RUNSTOP .. SK_EXIT
}



/*
===============================================================================
    osc_pro_softkey_press(id)
-------------------------------------------------------------------------------
    Reakcja na wciśnięcie jednego z 6 przycisków ekranowych.
===============================================================================
*/
void osc_pro_softkey_press(int id) {
  switch (id) {
    case SK_RUNSTOP:
      if (osc_run_mode == RUN_AUTO) {
        // AUTO → SINGLE
        osc_run_mode = RUN_SINGLE;

        // W SINGLE: wykonaj JEDNO przechwycenie i pokaż
        osc_frame_ready = false;

        // Odczytaj jedną ramkę (z timeoutem!)
        if (osc_pro_read_dma_frame()) {
          // Przetwórz ramkę
          int trigIndex = -1;
          if (osc_trigger_mode != TRIG_ANY) {
            for (int i = 1; i < OSC_I2S_SAMPLES; i++) {
              if (trig_match(osc_frame[i - 1], osc_frame[i])) {
                trigIndex = i;
                break;
              }
            }
          }

          // Jeśli znaleziono trigger LUB tryb ANY, pokaż
          if (trigIndex >= 0 || osc_trigger_mode == TRIG_ANY) {
            osc_frame_ready = true;
          }
        }

        // Jeśli nie udało się, wymuś pusty ekran
        if (!osc_frame_ready) {
          osc_frame_ready = true;
          // Wypełnij ramkę zerami
          for (int i = 0; i < OSC_I2S_SAMPLES; i++) {
            osc_frame[i] = 0;
          }
        }

        // Narysuj
        osc_pro_drawFrame();

      } else {
        // SINGLE → AUTO
        osc_run_mode = RUN_AUTO;
        osc_frame_ready = false;
        osc_pro_start_capture();  // Włącz ciągłe przechwytywanie
      }

      // Odśwież przyciski
      osc_pro_draw_soft_keys();
      break;

    case SK_TRIGGER:
      if (osc_trigger_mode == TRIG_ANY) osc_trigger_mode = TRIG_RISE;
      else if (osc_trigger_mode == TRIG_RISE) osc_trigger_mode = TRIG_FALL;
      else osc_trigger_mode = TRIG_ANY;
      osc_frame_ready = false;
      osc_pro_start_capture();
      break;

    case SK_PRETRIG:
      osc_pretrigger += 10;
      if (osc_pretrigger > 90) osc_pretrigger = 0;
      break;

    case SK_ZOOM:
      switch (osc_zoom) {
        case ZOOM_X1: osc_zoom = ZOOM_X2; break;
        case ZOOM_X2: osc_zoom = ZOOM_X4; break;
        case ZOOM_X4: osc_zoom = ZOOM_X1; break;
      }
      osc_scroll_offset = 0;
      break;

    case SK_CLEAR:
      last_byte_valid = false;
      rs232_byte_valid = false;
      memset(last_bits, 0, sizeof(last_bits));
      osc_hist_cnt = 0;
      osc_hist_dirty = true;

      // Wyczyść obszar informacji
      tft.fillRect(0, WAVE_Y_BOTTOM + 2, OSC_W, SCREEN_H - WAVE_Y_BOTTOM - 2, COL_BG);

      // Pokaż komunikat
      tft.setTextColor(TFT_DARKGREY, COL_BG);
      tft.setTextFont(2);
      tft.setTextDatum(TC_DATUM);
      tft.drawString("Data cleared", OSC_W / 2, RS232_LINE1_Y + 10);
      delay(500);
      break;

    case SK_EXIT:
      osc_pro_deactivate();
      return;
  }

  osc_pro_drawFrame();
  osc_pro_draw_soft_keys();
}

static inline bool osc_isWaveArea(int x, int y) {
  return (x < OSC_W && y >= WAVE_Y_TOP && y <= WAVE_Y_BOTTOM);
}


/*
===============================================================================
    DOTYK – obsługa scrollowania oraz klawiszy
===============================================================================
*/
static bool scrolling = false;
static int lastX = 0;


void osc_pro_handleTouch(int x, int y) {
  if (!osc_active || currentScreen != SCREEN_OSC_PRO)
    return;

  // ------------------------------------------------------------
  // 1. SOFTKEYS – ZAWSZE PIERWSZE
  // ------------------------------------------------------------
  int sk = osc_pro_softkey_hit(x, y);
  if (sk != 0) {
    osc_pro_softkey_press(sk);
    return;
  }

  // ------------------------------------------------------------
  // 2. TYLKO OBSZAR WYKRESU
  // ------------------------------------------------------------
  if (!osc_isWaveArea(x, y)) return;

  if (x >= OSC_W) return;
  int sample = osc_scroll_offset + x / (int)osc_zoom;
  sample = constrain(sample, 0, OSC_I2S_SAMPLES - 1);

  // ------------------------------------------------------------
  // 3. START DOTYKU
  // ------------------------------------------------------------
  if (!osc_touch_active) {
    osc_touch_active = true;
    osc_touch_long = false;
    osc_touch_t0 = millis();

    scrolling = false;
    lastX = x;

    // przygotuj marker A (ale jeszcze NIE ustawiaj)
    osc_active_marker = 1;
    return;
  }

  // ------------------------------------------------------------
  // 4. SCROLL (jeśli palec się rusza)
  // ------------------------------------------------------------
  int dx = x - lastX;
  if (abs(dx) > 2) {
    scrolling = true;
    osc_pro_scroll(-dx / (int)osc_zoom * 2);
    lastX = x;
    return;
  }

  // ------------------------------------------------------------
  // 5. MARKERY (tylko jeśli NIE scrollujemy)
  // ------------------------------------------------------------
  if (!scrolling) {

    // LONG PRESS → marker B
    if (!osc_touch_long && millis() - osc_touch_t0 > 500) {
      osc_touch_long = true;
      osc_active_marker = 2;
      osc_marker_setB(sample);
      return;
    }

    // SHORT TAP / MOVE → marker A lub B
    if (osc_active_marker == 1) {
      osc_marker_setA(sample);
    } else if (osc_active_marker == 2) {
      osc_marker_setB(sample);
    }
  }
}



// Obszar, w którym trzymany palec ma działać ciągle (przewijanie/markery)
bool osc_pro_isDragArea(int x, int y) {
  return osc_isWaveArea(x, y);
}

void osc_pro_touchEnd() {
  if (currentScreen != SCREEN_OSC_PRO)
    return;
  osc_touch_active = false;
  osc_touch_long = false;
  osc_active_marker = 0;
  scrolling = false;
}




/*
===============================================================================
    osc_pro_scroll(delta)
-------------------------------------------------------------------------------
    Przewija przebieg w poziomie bez odświeżania całej siatki.
===============================================================================
*/
void osc_pro_scroll(int delta) {
  int visible = OSC_W / (int)osc_zoom;

  if (!osc_active)
    return;


  osc_scroll_offset += delta;
  if (osc_scroll_offset < 0) osc_scroll_offset = 0;
  if (osc_scroll_offset > OSC_I2S_SAMPLES - visible)
    osc_scroll_offset = OSC_I2S_SAMPLES - visible;

  // Szybkie czyszczenie obszaru przebiegu
//  tft.fillRect(0, WAVE_Y_TOP, OSC_W, WAVE_Y_BOTTOM - WAVE_Y_TOP, COL_BG);

  osc_pro_drawFrame();
}

void osc_pro_activate() {
  wifi_suspend();   // AP Wi-Fi zjada ~60 kB sterty; sprite'y OSC (2 x ~72 kB) muszą się zmieścić
  // Dekoder OSC pracuje z tą samą prędkością co porty RS232
  extern int currentBaud;
  if (currentBaud >= 300) rs232_baud_test = currentBaud;

  osc_status_force_redraw = true;   // <<< TO JEST KLUCZ

  // ====== SPRITE – TWORZONY RAZ ======
  if (!oscWaveSpriteReady) {
    int h = WAVE_Y_BOTTOM - WAVE_Y_TOP;

    Serial.printf("[OSC] Creating oscWaveSprite: %d x %d\n", OSC_W, h);

    oscWaveSprite.setColorDepth(8);          // 8-bit = szybkie i stabilne
    oscWaveSprite.createSprite(OSC_W, h);
    if (!oscWaveSprite.created()) {
      Serial.printf("[OSC] ERROR: wave sprite alloc failed (free %u, max block %u)\n",
                    (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
    }
    oscWaveSprite.fillSprite(COL_BG);

    oscWaveSpriteReady = true;
  }

  // ====== SPRZĘT ======
  safeHardwareSwitch([]() {
    // UART A NIE jest zatrzymywany: I2S i UART mogą czytać ten sam pin
    // jednocześnie, a zatrzymanie UART zakłóciłoby mostek sprzętowy.

    i2s_driver_uninstall(I2S_NUM_0);
    i2s_driver_install(I2S_NUM_0, &i2s_config, 0, NULL);
    i2s_set_pin(I2S_NUM_0, &i2s_pin_config);
    i2s_zero_dma_buffer(I2S_NUM_0);
    i2s_start(I2S_NUM_0);
    passthrough_reapply();   // i2s_set_pin konfiguruje GPIO27 – przywróć mostek

    osc_active = true;
    osc_frame_ready = false;
  }, "OSC PRO Activation");

  currentScreen = SCREEN_OSC_PRO;

  // ====== PEŁNE CZYSZCZENIE EKRANU ======
  tft.fillScreen(COL_BG);
  osc_time_force_redraw = true;
osc_status_force_redraw = true;   // to co mieliśmy dla statusu
  osc_hist_dirty = true;

  osc_pro_draw_status();
  osc_pro_draw_soft_keys();

  osc_pro_build_grid_sprite();
oscGridSprite.pushSprite(0, WAVE_Y_TOP);
}




void osc_pro_deactivate() {
  // 1. Oznacz jako nieaktywny (zatrzyma pętlę)
  osc_active = false;
  osc_frame_ready = false;

  // 2. Bezpieczne wyłączenie sprzętu
  safeHardwareSwitch([]() {
    // Zatrzymaj I2S
    i2s_stop(I2S_NUM_0);
    i2s_driver_uninstall(I2S_NUM_0);
    delay(10);

    // UART A cały czas działa (z prędkością currentBaud) – nie ruszamy go.
    // Przywróć tylko mostek sprzętowy (i2s mógł zmienić konfigurację GPIO27).
    passthrough_reapply();
    Serial.println("[OSC PRO] I2S stopped, UART + HW bridge unchanged");
  },
                     "OSC PRO Deactivation");

  // 3. Zwolnij sprite'y OSC (2 x ~72 kB) – bez tego Wi-Fi nie ma miejsca na starcie i ESP się restartuje.
  //    Sprite'y są tworzone ponownie przy następnym wejściu do OSC (oscWaveSpriteReady / oscGridReady).
  oscWaveSprite.deleteSprite();  oscWaveSpriteReady = false;
  oscGridSprite.deleteSprite();  oscGridReady = false;

  // 4. Dopiero teraz przywróć AP Wi-Fi (jeśli był wyłączony na czas OSC)
  wifi_resume();

  // 5. Zmień ekran (nawet jeśli mutex się nie udał)
  currentScreen = SCREEN_MAIN;
  drawMainMenu();
}




void osc_pro_loop() {
  if (!osc_active || currentScreen != SCREEN_OSC_PRO || hardwareBusy)
    return;

  // ======================================
  // HOLD – ABSOLUTNY FREEZE DANYCH
  // ======================================
  if (osc_hold_active) {
    if (millis() < osc_hold_until) {
      // TYLKO RYSUJ, NIE DOTYKAJ DMA
      osc_pro_drawFrame();
      return;
    } else {
    // HOLD KONIEC
    osc_hold_active = false;

    // 1) wyczyść obszar HOLD (żeby ZNIKNĄŁ zawsze)
    osc_pro_clear_hold_area();

    // 2) opcjonalnie: odśwież sam statusbar (żeby napisy były spójne)
    osc_pro_draw_status();

    // 3) restart DMA
    osc_pro_start_capture();
    return;
  }
  }

  // ======================================
  // NORMALNA PRACA (DMA)
  // ======================================
  if (xSemaphoreTake(hardwareMutex, pdMS_TO_TICKS(10)) != pdTRUE)
    return;

  bool ok = osc_pro_read_dma_frame();

  xSemaphoreGive(hardwareMutex);

  if (!ok)
    return;

  osc_pro_process_frame();

  if (osc_frame_ready) {
    osc_frame_ready = false;
    osc_pro_drawFrame();
  }
}


void osc_request_live_mode() {
  if (!osc_active) return;

  osc_stream_active = false;
  osc_hold_active = false;
  osc_frame_ready = false;
  last_byte_valid = false;
  rs232_byte_valid = false;

  i2s_zero_dma_buffer(I2S_NUM_0);
  osc_trig_arm();

  Serial.println("[OSC] Live mode requested");
}

void osc_reset_stream() {
    if (!osc_active) return;
    
    Serial.println("[OSC] Resetting stream to live mode...");
    
    // 1. Zatrzymaj wyświetlanie streamu, ale NIE czyść osc_stream_len jeszcze
    //    (potrzebne do ostatniego wyświetlenia)
    osc_stream_active = false;
    // osc_stream_len = 0;  // NIE czyść tutaj!
    // osc_stream_pos = 0;  // NIE czyść tutaj!
    
    // 2. Wyczyść bufor strumienia (IDLE = 1) - ale zachowaj dane do wyświetlenia
    // for (int i = 0; i < 1024; i++) {  // NIE czyść!
    //     osc_stream_buf[i] = 1;
    // }
    
    // 3. Zresetuj flagi
    osc_hold_active = false;
    osc_frame_ready = false;
    rs232_byte_valid = false;
    last_byte_valid = false;
    
    // 4. Zresetuj markery RS232
    rs232_start_idx = -1;
    rs232_stop_idx = -1;
    
    // 5. Uzbrój trigger
    osc_trig_arm();
    
    // 6. Restart przechwytywania
    osc_pro_stop_capture();
    delay(10);
    osc_pro_start_capture();
    
    // 7. Wymuś przerysowanie (jeszcze z danymi testowymi)
    osc_frame_ready = true;
    
    Serial.println("[OSC] Stream marked for reset - data will disappear shortly");

}

// Proste funkcje do zmiany pozycji
void osc_set_info_positions(int hex_x, int hex_y, int marker_x, int marker_y) {
  layout.hex_x = hex_x;
  layout.hex_y = hex_y;
  layout.marker_x = marker_x;
  layout.marker_y = marker_y;
}

void osc_set_hex_position(int x, int y) {
  layout.hex_x = x;
  layout.hex_y = y;
}

void osc_set_marker_position(int x, int y) {
  layout.marker_x = x;
  layout.marker_y = y;
}