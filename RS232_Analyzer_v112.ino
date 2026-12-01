// =======================================================
// RS232 ANALYZER PRO – main.ino (wersja stabilna 5)
// =======================================================
#include <FS.h>      // DEFINIUJE typ File
#include <SPIFFS.h>  // dopiero potem SPIFFS
#include "at_panel.h"
#include "osc_pro_i2s.h"
#include <HardwareSerial.h>
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_FT6206.h>
#include "app_screens.h"
#include "sniffer_screen.h"
#include "UI_ProDraw.h"
#include "UI_ProTheme.h"
#include "cabletest_screen.h"
#include "frame_screen.h"
#include "terminal_screen.h"
#include "settings_screen.h"
#include "sniffer_data.h"
#include "layout_const.h"
#include "keyboard_screen.h"  // Zawiera keyboard_is_visible(), KEYBOARD_Y, itp.
#include "terminal_screen.h"  // Zawiera terminal_... funkcje
#include <TFT_eSPI.h>
#include "sniffer_logs.h"
#include "web_server.h"
#include "rs232_auto_detect.h"
#include "passthrough.h"
#include "uart_ports.h"
#include "capture.h"
#include "settings_store.h"
#include "esp_rom_crc.h"


// ========================================================
// DEFINICJE ZMIENNYCH OSC PRO (które były w .cpp)
// ========================================================

bool osc_active = false;
bool osc_hold_active = true;
uint32_t osc_hold_until = millis();
bool rs232_byte_valid = false;
uint8_t rs232_byte = 0;
uint8_t last_rs232_byte = 0;
bool last_byte_valid = false;
char last_ascii_char = '.';
uint8_t last_bits[10] = {0};

bool osc_show_bit_grid = false;
bool osc_byte_view = true;
bool osc_stream_active = false;
int osc_stream_pos = 0;
volatile int osc_stream_len = 0;
volatile bool osc_frame_locked = false;


// Tylko potrzebne dla resetu
extern bool osc_hold_active;
extern bool last_byte_valid;
extern bool rs232_byte_valid;
extern uint8_t last_rs232_byte;

// Bufory OSC
uint8_t osc_rawbuf[2048];        // OSC_I2S_SAMPLES * 2
uint8_t osc_frame[1024];         // OSC_I2S_SAMPLES
uint8_t osc_stream_buf[1024];    // OSC_I2S_SAMPLES

// Inne zmienne OSC (zdefiniowane tylko w .ino)
int rs232_baud_test = 9600;  // Upewnij się, że jest tu!

// I2S funkcje (musisz dodać deklaracje w osc_pro_i2s.h)
#include <driver/i2s.h>  // ✅ DODAJ ten include

// ========================================================
// DEKLARACJE Z OSC_PRO_I2S.CPP
// ========================================================
extern void osc_reset_stream();
extern void osc_test_inject_logic(uint8_t v);
extern void osc_trig_arm();
extern void osc_stream_idle_bits(int bits);
extern void osc_stream_push_byte(uint8_t b);
extern bool osc_stream_active;
extern int osc_stream_pos;
extern volatile int osc_stream_len;
extern uint8_t osc_stream_buf[1024];  // OSC_I2S_SAMPLES = 1024


// ====================================================
// AUTO overlay – global flag
// ====================================================
bool autoOverlayActive = false;
extern int rs232_baud_test;  // Dodaj tę linię
bool isRecording = false;  // flaga nagrywania
extern int snifferSoftkeyOffsetX;
bool snifferPortsActive = false;

// Dodaj te linie TUTAJ (w .ino pliku):
HardwareSerial SerialPortA(1);  // Dla Sniffer/Bridge
HardwareSerial SerialPortB(2);  // Dla Sniffer/Bridge
//HardwareSerial SerialPortFrame(1); // Dla Frame Analyzer


// ========================================================
// DODAJ TE DEKLARACJE PRZED setup():
// ========================================================

// Deklaracje z sniffer_screen.cpp
extern void addByteToBuffer(int port, uint8_t c);
extern void drawSnifferData();
extern void initDisplayWindows();
extern void clearWindow(int window);
extern void displayByteWithScroll(uint8_t data, int window, DispMode mode);
void loadExampleFrames();
void loadExampleFrames();  // Dodaj
void clearFrameBuffer();   // Dodaj
void handleAutoDetectProcess();

// Zmienne z sniffer_screen.cpp
extern char linesA[MAX_LINES][MAX_LINE_LEN + 1];
extern char linesB[MAX_LINES][MAX_LINE_LEN + 1];
extern int currentLineA, posInLineA;
extern int currentLineB, posInLineB;
extern bool windowsDirty[2];
extern int byteCountA, byteCountB;







// ========================================================
// DODAJ TE DEKLARACJE DLA FRAME ANALYZER:
// ========================================================

// Deklaracje z frame_screen.cpp
extern void drawFrameScreen();
extern void frame_handleTouch(int x, int y);
extern void frame_loop();
extern void captureRS232Frames();
extern void clearFrameBuffer();
extern void loadExampleFrames();
extern void addFrameToBuffer(const uint8_t* data, uint8_t len, const char* proto,
                             const uint8_t* src, const uint8_t* dst);
//extern const char* detectProtocol(const uint8_t* data, int length);

// Zmienne z frame_screen.cpp
extern FrameData frameBuffer[];
extern int frameCount;
extern int selectedFrame;
extern int frameScrollOffset;
extern bool autoScrollEnabled;  // ✅ DODAJ
extern bool autoFrameSelect;    // ✅ DODAJ
extern bool frameHexView;
extern FrameSettings frameSettings;
extern CaptureState captureState;
extern bool newFrameAvailable;


// Definiuj stałe jeśli nie są zdefiniowane
#ifndef MAX_FRAMES
#define MAX_FRAMES 100
#endif




// Typy danych
//enum DispMode { DISP_ASCII, DISP_HEX, DISP_MIXED };
//extern DispMode displayModeA, displayModeB;


static String bufferA = "";  // Bufor dla portu A
static String bufferB = "";  // Bufor dla portu B
bool bridgeEnabled = true;   // lub true, jeśli chcesz domyślnie włączony


// --- Efekt błysku BAUD ---
unsigned long baudFlashStart = 0;
bool baudFlashActive = false;
const int BAUD_FLASH_TIME = 150;  // ms mignięcia statusu

// --- Efekt błysku uniwersalnego (MODE / TEST / CLS itd.) ---
unsigned long statusFlashStart = 0;
String statusFlashText = "";
uint16_t statusFlashColor = TFT_YELLOW;
const int STATUS_FLASH_TIME = 150;

// --- Wysokość paska statusu ---
#define STATUS_H 20


// ---------------------------------------------
// Globalne obiekty
// ---------------------------------------------
TFT_eSPI tft = TFT_eSPI();
Adafruit_FT6206 ts = Adafruit_FT6206();

AppScreen currentScreen = SCREEN_MAIN;

// ---------------------------------------------
// Nazwy kafelków MENU PRO (globalne)
// ---------------------------------------------
const char* menuNames[6] = {
  "SNIFFER",
  "OSC PRO",
  "TEST KABLA",
  "ANALYZER",
  "TERMINAL",
  "USTAWIENIA"
};

// ========================================================
// KONFIGURACJA SPIFFS
// ========================================================
#define SPIFFS_ENABLED 1      // Włącz/wyłącz SPIFFS
#define SPIFFS_AUTO_FORMAT 1  // Automatyczne formatowanie przy błędzie
#define DEBUG_SPIFFS 0        // Debugowanie (listowanie plików)
#define SPIFFS_VERIFY_SAVE 0  // Weryfikacja zapisu przez odczyt

// Rozmiar SPIFFS (dostosuj do Twojej płytki)
#if defined(ESP32)
#define SPIFFS_SIZE (1 * 1024 * 1024)  // 1MB dla ESP32
#else
#define SPIFFS_SIZE (512 * 1024)  // 512KB dla innych
#endif

// ========================================================
// NOWE ZMIENNE DLA SZYBKOŚCI ODŚWIEŻANIA I SPIFFS
// ========================================================

enum RefreshSpeed {
  REFRESH_FAST = 0,  // 30 FPS
  REFRESH_MEDIUM,    // 15 FPS
  REFRESH_SLOW       // 5 FPS
};

RefreshSpeed currentRefreshSpeed = REFRESH_MEDIUM;
unsigned long lastScreenUpdate = 0;
int refreshInterval = 33;  // ms dla REFRESH_MEDIUM (~30 FPS) – patrz setRefreshSpeedIdx()

// Struktura ustawień do zapisu w SPIFFS
struct AppSettings {
  int baudRate;
  int displayMode;
  int refreshSpeed;
  bool bridgeEnabled;
  char atMacro1[64];
  char atMacro2[64];
  uint32_t crc32;   // Suma kontrolna dla bezpieczeństwa
  uint8_t version;  // Wersja struktury
  uint8_t reserved1;
  uint16_t reserved2;

  AppSettings() {
    version = 1;
    crc32 = 0;
    reserved1 = 0;
    reserved2 = 0;
  }
};

AppSettings appSettings;
bool settingsModified = false;


// =======================================================
// DODAJ NA GÓRZE PLIKU:
// =======================================================
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

// Mutex dla bezpiecznego przełączania UART/I2S
SemaphoreHandle_t hardwareMutex;

// Flaga bezpieczeństwa
volatile bool hardwareBusy = false;

// Funkcja bezpiecznego przełączania
bool safeHardwareSwitch(void (*func)(void), const char* operation) {
  if (hardwareBusy) {
    Serial.printf("[SAFETY] Hardware busy, skipping: %s\n", operation);
    return false;
  }

  if (xSemaphoreTake(hardwareMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
    Serial.printf("[SAFETY] Timeout acquiring mutex: %s\n", operation);
    return false;
  }

  hardwareBusy = true;
  func();
  hardwareBusy = false;
  xSemaphoreGive(hardwareMutex);

  Serial.printf("[SAFETY] Completed: %s\n", operation);
  return true;
}



// ---------------------------------------------
// Prototypy funkcji
// ---------------------------------------------
void drawOscProScreen();                 // Brakuje deklaracji
void osc_pro_activate();                 // Brakuje deklaracji
void osc_pro_deactivate();               // Brakuje deklaracji
void osc_pro_loop();                     // Brakuje deklaracji
void osc_pro_handleTouch(int x, int y);  // Brakuje deklaracji
//void osc_pro_read_dma_frame(); // Brakuje deklaracji
void osc_pro_touchEnd();  // Brakuje deklaracji
bool osc_pro_isDragArea(int x, int y);
bool readlog_isDragArea(int x, int y);
void logview_loop();
//bool osc_active = false;  // Zmienna globalna
void drawMainMenu();
void handleTouch();
void drawTileActive(int x, int y, int w, int h);
void drawTileNormal(int x, int y, int w, int h, const char* text);
void drawCabletestScreen_PROPLUS();
void cabletest_loop();
void drawFrameScreen();
void frame_loop();
void drawTerminalScreen();
void terminal_loop();
void drawSettingsScreen();
void settings_loop();
void sniffer_handleTouch(int x, int y);
void cabletest_handleTouch(int x, int y);
void frame_handleTouch(int x, int y);
void terminal_handleTouch(int x, int y);
void settings_handleTouch(int x, int y);

// Deklaracje funkcji SPIFFS
bool initSPIFFS();
void saveSettingsToSPIFFS();
void loadSettingsFromSPIFFS();
void listSPIFFSFiles();


void sniffer_calcMaxLines() {
  int usable_text_h = PANEL_H - 5;
  SNIFFER_MAX_LINES = usable_text_h / SNIFFER_LINE_HEIGHT;
}
// Baud rate
int currentBaud = 9600;  // DODAJ TĘ LINIĘ!
int baudIndex = 0;

void changeRefreshSpeed() {
  Serial.println("[REFRESH] Changing speed...");

  // FAST -> MED -> SLOW -> FAST
  setRefreshSpeedIdx((getRefreshSpeedIdx() + 1) % 3);

  // ---- Wyświetl status ----
  String speedText;
  uint16_t color = TFT_YELLOW;

  switch (currentRefreshSpeed) {
    case REFRESH_FAST:
      speedText = "FAST (MAX)";
      color = TFT_GREEN;
      break;

    case REFRESH_MEDIUM:
      speedText = "MED (30 FPS)";
      color = TFT_YELLOW;
      break;

    case REFRESH_SLOW:
      speedText = "SLOW (10 FPS)";
      color = TFT_ORANGE;
      break;
  }

  tft.fillRect(80, 140, 320, 50, TFT_BLACK);
  tft.drawRect(80, 140, 320, 50, color);
  tft.setTextColor(color, TFT_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.drawString("REFRESH: " + speedText, 240, 165, 2);

  delay(500);  // krótka informacja

  // ---- Odśwież etykietę przycisku ----
  drawSoftkeys_A2(
    currentRefreshSpeed == REFRESH_FAST ? "FAST" : currentRefreshSpeed == REFRESH_MEDIUM ? "MED"
                                                                                         : "SLOW",
    "SAVE",
    color,
    TFT_RED);

  settingsModified = true;

  Serial.printf("[REFRESH] Speed %s, interval %d ms\n",
                speedText.c_str(), refreshInterval);
}



void usb_test_handle() {
  static String cmd;

  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (cmd.length() > 0) {
        usb_test_execute(cmd);
        cmd = "";
      }
    } else {
      cmd += c;
    }
  }
}

void usb_send_ascii(const String& s) {
  for (int i = 0; i < s.length(); i++)
    usb_send_byte(s[i]);
}

void usb_demo_sequence() {
  Serial.println("USB DEMO START");
  usb_send_byte('A');
  usb_send_byte('T');
  usb_send_byte('\r');
  usb_send_byte('\n');
}

// --- STREAM CONTROL (USB -> OSC PRO) ---
//extern static volatile int osc_stream_len = 0;   // długość "zamrożonego" strumienia






// void usb_send_byte(uint8_t b) {
//  // Serial.printf("usb_send_byte: 0x%02X\n", b);


//   osc_stream_active = true;
//   //osc_stream_pos = 0;  // (opcjonalnie: reset przy nowej transmisji)


//   if (currentScreen == SCREEN_OSC_PRO) {

//     // idle przed bajtem
//     osc_stream_idle_bits(2);

//     // bajt w czasie
//     osc_stream_push_byte(b);

//     // idle po bajcie
//     osc_stream_idle_bits(2);

//    // Serial.printf("OSC STREAM BYTE: 0x%02X\n", b);
//     osc_trig_arm();

//     return;
//   }
//   osc_trig_arm();


//   // normalny tryb
//   SerialPortA.write(b);
// }

void usb_send_byte(uint8_t b) {
  if (currentScreen == SCREEN_OSC_PRO && osc_active) {
    // Dodaj do strumienia testowego
    if (osc_stream_pos < 1024) {
        // 1. IDLE bits przed bajtem
        osc_stream_idle_bits(2);
        
        // 2. Bajt
        osc_stream_push_byte(b);
        
        // 3. IDLE bits po bajcie
        osc_stream_idle_bits(2);
        
        Serial.printf("[TEST] Byte 0x%02X added to stream\n", b);
    }
    
    osc_trig_arm();
    return;
  }
  
  // Normalny tryb (sniffer/terminal)
  SerialPortA.write(b);
}


void osc_adjust_view_for_baud() {
    if (!osc_active) return;
    
    int baud = rs232_baud_test;
    if (baud < 300) baud = 300;
    int spb = OSC_I2S_SAMPLE_RATE / baud;
    if (spb < 1) spb = 1;
    
    Serial.printf("[OSC] Adjusting view: baud=%d, spb=%d\n", baud, spb);
    
    // PROSTA ZASADA:
    // 1. Dla spb < 50 → x1 (wysokie baud rate)
    // 2. Dla spb 50-100 → x2 (średnie baud rate)  
    // 3. Dla spb > 100 → x1 (niskie baud rate - potrzebujemy więcej miejsca!)
    
    if (spb < 50) {
        osc_zoom = ZOOM_X1;    // Wysokie baud: 9600, 115200
    } else if (spb < 100) {
        osc_zoom = ZOOM_X2;    // Średnie baud: 4800, 2400
    } else {
        osc_zoom = ZOOM_X1;    // Niskie baud: 300, 600 - potrzebujemy x1!
    }
    
    // Wyczyść offset
    osc_scroll_offset = 0;
    
    // Oblicz widoczne bity
    int visible_samples = 480 / (int)osc_zoom;
    int visible_bits = visible_samples / spb;
    
    Serial.printf("[OSC] Rule: zoom=x%d, %d bits visible\n",
                  (int)osc_zoom, visible_bits);
    
    osc_frame_ready = true;
}

void usb_test_execute(String cmd) {
  cmd.trim();
  cmd.toUpperCase();

  Serial.print("[USB CMD] ");
  Serial.println(cmd);

  // BAUD - osobna obsługa
  if (cmd.startsWith("BAUD ")) {
    int newBaud = cmd.substring(5).toInt();
    rs232_baud_test = newBaud;
    currentBaud = newBaud;
    
    Serial.printf("TEST BAUD = %d (synced with global: %d)\n", 
                  rs232_baud_test, currentBaud);
    
    if (osc_active) {
        osc_auto_adjust_view_for_baud(newBaud);
    }
    
    return;
  }

  // =====================================================
  // KOMENDY TESTU - POPRAWIONA SEKWENCJA
  // =====================================================
  if (cmd == "AT" || cmd == "AT+CSQ" || cmd.startsWith("AT+ID=") || 
      cmd.startsWith("SEND ") || cmd.startsWith("FRAME ") || cmd == "DEMO") {
    
    // 1. PRZYGOTUJ STRUMIEŃ
    if (osc_active && currentScreen == SCREEN_OSC_PRO) {
        // Zresetuj strumień
        osc_stream_pos = 0;
        osc_stream_len = 0;
        osc_stream_active = true;
        
        // Wypełnij bufor IDLE (1)
        for (int i = 0; i < 1024; i++) {
            osc_stream_buf[i] = 1;
        }
        
        Serial.println("[TEST] Stream prepared");
    }

    // 2. PRZYGOTUJ DANE
    String testData = "";
    
    if (cmd == "AT") {
        testData = "AT";  // 2 bajty
        Serial.println("[TEST] Sending 'AT' (2 bytes)");
    }
    else if (cmd == "AT+CSQ") {
        testData = "AT+CSQ\r\n+CSQ: 18,0\r\nOK\r\n";
        Serial.println("[TEST] Sending AT+CSQ response");
    }
    else if (cmd.startsWith("AT+ID=")) {
        testData = cmd + "\r\nOK\r\n";
    }
    else if (cmd.startsWith("SEND ")) {
        uint8_t v = strtoul(cmd.substring(5).c_str(), nullptr, 0);
        testData = String((char)v);
        Serial.printf("[TEST] Sending single byte: 0x%02X\n", v);
    }
    else if (cmd == "DEMO") {
        testData = "AT\r\nOK\r\n";
        Serial.println("[TEST] Sending demo sequence");
    }
    
    // 3. WYSYŁAJ DANE DO STRUMIENIA
    if (osc_active && currentScreen == SCREEN_OSC_PRO && !testData.isEmpty()) {
        Serial.printf("[TEST] Preparing %d bytes\n", testData.length());
        
        int spb = osc_get_samples_per_bit();
        Serial.printf("[TEST] Baud: %d, SPB: %d\n", rs232_baud_test, spb);
        
        // Dodaj IDLE na początku (mniej, żeby zmieścić się w buforze)
        osc_stream_idle_bits(2);
        
        for (int i = 0; i < testData.length(); i++) {
            uint8_t b = testData[i];
            
            // Sprawdź czy mamy miejsce
            int samples_needed = 10 * spb;  // 10 bitów na bajt
            
            if (osc_stream_pos + samples_needed > 1024) {
                Serial.printf("[TEST] Buffer full at byte %d/%d\n", i, testData.length());
                break;
            }
            
            // Dodaj bajt do strumienia
            osc_stream_push_byte(b);
            
            // Dodaj krótki IDLE między bajtami
            if (i < testData.length() - 1) {
                osc_stream_idle_bits(1);
            }
            
            Serial.printf("[TEST] Added byte %d: 0x%02X '%c', stream pos: %d\n", 
                          i, b, (b >= 32 && b < 127) ? b : '.', osc_stream_pos);
        }
        
        // Dodaj końcowe IDLE
        osc_stream_idle_bits(2);
        
        // ZAMROŹ STRUMIEŃ dla wyświetlenia
        osc_stream_len = osc_stream_pos;
        
        Serial.printf("[TEST] Stream frozen at %d samples\n", osc_stream_len);
        
        // 4. WYMUŚ NATYCHMIASTOWE WYŚWIETLENIE
        // a) Ustaw flagę stream_active
        osc_stream_active = true;
        
        // b) Wymuś HOLD na 2 sekundy
        osc_hold_active = true;
        osc_hold_until = millis() + 2000;
        
        // c) Wymuś odświeżenie ramki
        osc_frame_ready = true;
        
        // d) BEZPOŚREDNIE KOPIOWANIE do osc_frame (na wypadek)
        for (int i = 0; i < osc_stream_len; i++) {
            osc_frame[i] = osc_stream_buf[i] ? 1 : 0;
        }
        for (int i = osc_stream_len; i < 1024; i++) {
            osc_frame[i] = 1;  // IDLE
        }
        
        // e) NATYCHMIASTOWE PRZERYSOWANIE
        Serial.println("[TEST] Forcing immediate redraw...");
        osc_pro_drawFrame();
        
        // f) Poczekaj aż użytkownik zobaczy (2 sekundy)
        Serial.println("[TEST] Displaying for 2 seconds...");
        delay(2000);
        
        // 5. DOPIERO TERAZ RESET DO LIVE MODE
        Serial.println("[TEST] Resetting to live mode...");
        osc_reset_stream();
        
        // 6. Jeszcze jedno przerysowanie (czysty ekran)
        osc_pro_drawFrame();
        
        Serial.println("[TEST] Test complete");
    }
    else if (cmd.startsWith("FRAME ")) {
        // Specjalna obsługa FRAME
        usb_send_bitframe(cmd.substring(6));
        delay(2000);
        if (osc_active && currentScreen == SCREEN_OSC_PRO) {
            osc_reset_stream();
            osc_pro_drawFrame();
        }
    }
  }
  else if (cmd == "PASS" || cmd == "PASS STATUS") {
    passthrough_print_status();
  }
  else if (cmd == "PASS ON") {
    bridgeEnabled = true;
    passthrough_set(true);
    passthrough_print_status();
  }
  else if (cmd == "PASS OFF") {
    bridgeEnabled = false;
    passthrough_set(false);
    passthrough_print_status();
  }
  else if (cmd == "STATUS") {
    Serial.println("\n=== PORTY RS232 ===");
    Serial.printf("Baud: %d   HW bridge: %s\n", currentBaud, passthrough_enabled() ? "ON" : "OFF");
    Serial.printf("Port A: bajty=%d  przepelnienia=%lu  UART RX czeka=%d\n",
                  byteCountA, (unsigned long)overflowA, SerialPortA.available());
    Serial.printf("Port B: bajty=%d  przepelnienia=%lu  UART RX czeka=%d\n",
                  byteCountB, (unsigned long)overflowB, SerialPortB.available());
    Serial.printf("Bufor odbioru: zgubione=%lu (gdy zaden ekran nie odbiera)\n",
                  (unsigned long)capture_dropped());
    passthrough_print_status();   // routing mostka + czy UART-y slysza swoje piny

    Serial.println("\n=== OSC PRO STATUS ===");
    Serial.printf("Active: %d\n", osc_active);
    Serial.printf("Screen: %d\n", currentScreen);
    Serial.printf("Stream active: %d\n", osc_stream_active);
    Serial.printf("Stream pos: %d\n", osc_stream_pos);
    Serial.printf("Stream len: %d\n", osc_stream_len);
    Serial.printf("Baud test: %d\n", rs232_baud_test);
    
    int spb = osc_get_samples_per_bit();
    Serial.printf("Samples per bit: %d\n", spb);
    
    // Sprawdź zawartość bufora (POPRAWIONE - bez min())
    int debug_limit = (osc_stream_len < 10) ? osc_stream_len : 10;
    Serial.printf("First %d samples in buffer: ", debug_limit);
    for (int i = 0; i < debug_limit; i++) {
        Serial.printf("%d ", osc_stream_buf[i]);
    }
    Serial.println();
    
    Serial.println("=====================\n");
  }
  else if (cmd == "WIFI ON")  { wifi_set_enabled(true); }
  else if (cmd == "WIFI OFF") { wifi_set_enabled(false); }
  else if (cmd == "LOGLIST" || cmd == "LOGS") {
    reclog_print_list();
  }
  else if (cmd.startsWith("LOGDUMP ")) {
    reclog_dump_serial(cmd.substring(8).toInt() - 1);
  }
  else if (cmd == "RESET") {
    if (osc_active && currentScreen == SCREEN_OSC_PRO) {
      osc_reset_stream();
      osc_pro_drawFrame();
      Serial.println("[OSC] Manual reset to live mode");
    } else {
      Serial.println("[OSC] Not active or not in OSC PRO screen");
    }
  }
  else {
    Serial.println("ERR: UNKNOWN CMD");
  }
}

void usb_send_bitframe(const String& bits) {
  for (size_t i = 0; i < bits.length(); i++) {
    if (bits[i] == '0' || bits[i] == '1') {
      uint8_t v = (bits[i] == '1') ? 1 : 0;

      // symulacja poziomu logicznego
      osc_test_inject_logic(v);

      delayMicroseconds(104);  // ~9600 baud
    }
  }
}


void osc_test_inject_logic(uint8_t v) {
  static int pos = 0;
  osc_frame[pos++] = v;

  if (pos >= OSC_I2S_SAMPLES) {
    pos = 0;
  }
}


void osc_test_inject_frame(const uint8_t* data, int len) {

  if (!osc_active) return;

  // NIE czyść całej ramki
  // NIE centruj
  // Traktuj to jak strumień czasu

  static int writePos = 0;

  for (int i = 0; i < len; i++) {
    osc_frame[writePos++] = data[i];
    if (writePos >= OSC_I2S_SAMPLES)
      writePos = 0;
  }

  drawOscProScreen();
}

void osc_reset_to_live_mode() {
  if (!osc_active || currentScreen != SCREEN_OSC_PRO) return;
  
  // Wyłącz tryb stream
  osc_stream_active = false;
  osc_stream_pos = 0;
  osc_stream_len = 0;
  
  // ❌ USUŃ: i2s_zero_dma_buffer(I2S_NUM_0); // Nie mamy dostępu
  
  // Użyj funkcji z osc_pro_i2s.cpp zamiast bezpośredniego wywołania
  // Lub dodaj funkcję pomocniczą w osc_pro_i2s.cpp
  
  // Zamiast tego wywołaj restart capture
  osc_pro_stop_capture();
  delay(10);
  osc_pro_start_capture();
  
  // Wymuś nowe przechwycenie
  osc_frame_ready = false;
  // osc_hold_active = false; // Nie mamy bezpośredniego dostępu
  
  // Zresetuj trigger
  osc_trig_arm();
  
  // Wyczyść ostatni bajt (jeśli mamy dostęp)
  // last_byte_valid = false;
  // rs232_byte_valid = false;
  
  Serial.println("[OSC] Reset to live mode - ready for RS232 data");
  
  // Alternatywnie: wywołaj funkcję w osc_pro_i2s.cpp
  // która zrobi reset wewnętrznie
}

// =====================================================================
// USTAWIENIA TRWAŁE (settings_store.h)
// =====================================================================
const uint32_t SETTINGS_BAUDS[] = { 300, 600, 1200, 2400, 4800, 9600, 14400, 19200,
                                    28800, 38400, 57600, 76800, 115200, 230400 };
const int SETTINGS_BAUDS_N = sizeof(SETTINGS_BAUDS) / sizeof(SETTINGS_BAUDS[0]);

static const char*    SETTINGS_FILE    = "/settings.cfg";
static const uint32_t SETTINGS_MAGIC   = 0x52533233;   // "RS23"
static const uint16_t SETTINGS_VERSION = 1;

struct __attribute__((packed)) StoredSettings {
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  uint32_t baud;
  uint8_t  dispA;
  uint8_t  dispB;
  uint8_t  refresh;
  uint8_t  bridge;
  uint16_t frameGapMs;
  uint16_t reserved;
  uint32_t crc;          // CRC32 wszystkiego powyżej
};

static bool baudAllowed(uint32_t b) {
  for (int i = 0; i < SETTINGS_BAUDS_N; i++) if (SETTINGS_BAUDS[i] == b) return true;
  return false;
}

void setRefreshSpeedIdx(int idx) {
  switch (idx) {
    case 0:  currentRefreshSpeed = REFRESH_FAST;   refreshInterval = 0;   break;  // bez limitu
    case 2:  currentRefreshSpeed = REFRESH_SLOW;   refreshInterval = 100; break;  // ~10 FPS
    default: currentRefreshSpeed = REFRESH_MEDIUM; refreshInterval = 33;  break;  // ~30 FPS
  }
}

int getRefreshSpeedIdx() {
  return currentRefreshSpeed == REFRESH_FAST ? 0 : currentRefreshSpeed == REFRESH_SLOW ? 2 : 1;
}

const char* refreshSpeedLabel(int idx) {
  return idx == 0 ? "FAST" : idx == 2 ? "SLOW" : "MED";
}

void settingsApplyDefaults() {
  currentBaud = 9600;
  displayModeA = DISP_ASCII;
  displayModeB = DISP_ASCII;
  setRefreshSpeedIdx(1);
  bridgeEnabled = true;
  frameSettings.timeoutMs = 50;
  uartSetBaudBoth(currentBaud);
  passthrough_set(true);
}

bool settingsSave() {
  StoredSettings st = {};
  st.magic = SETTINGS_MAGIC;
  st.version = SETTINGS_VERSION;
  st.size = sizeof(StoredSettings);
  st.baud = (uint32_t)currentBaud;
  st.dispA = (uint8_t)displayModeA;
  st.dispB = (uint8_t)displayModeB;
  st.refresh = (uint8_t)getRefreshSpeedIdx();
  st.bridge = bridgeEnabled ? 1 : 0;
  st.frameGapMs = (uint16_t)frameSettings.timeoutMs;
  st.crc = esp_rom_crc32_le(0, (const uint8_t*)&st, offsetof(StoredSettings, crc));

  File f = SPIFFS.open(SETTINGS_FILE, FILE_WRITE);
  if (!f) {
    Serial.println("[SETTINGS] ERROR: cannot open file for write");
    return false;
  }
  size_t n = f.write((const uint8_t*)&st, sizeof(st));
  f.close();
  bool ok = (n == sizeof(st));
  Serial.printf("[SETTINGS] Save %s (baud=%lu refresh=%s bridge=%d gap=%u ms)\n",
                ok ? "OK" : "FAILED", (unsigned long)st.baud, refreshSpeedLabel(st.refresh),
                st.bridge, st.frameGapMs);
  if (ok) settingsModified = false;
  return ok;
}

// Stara funkcja (klawisz SAVE w Snifferze) – teraz naprawdę zapisuje
void saveSettingsToSPIFFS() {
  bool ok = settingsSave();
  uint16_t col = ok ? TFT_GREEN : TFT_RED;
  tft.fillRect(80, 140, 320, 50, TFT_BLACK);
  tft.drawRect(80, 140, 320, 50, col);
  tft.setTextColor(col, TFT_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(ok ? "SETTINGS SAVED" : "SAVE FAILED", 240, 165, 2);
  delay(800);
}bool settingsLoad() {
  if (!SPIFFS.exists(SETTINGS_FILE)) {
    Serial.println("[SETTINGS] No saved settings – defaults");
    return false;
  }
  File f = SPIFFS.open(SETTINGS_FILE, FILE_READ);
  if (!f) return false;
  StoredSettings st;
  size_t n = f.read((uint8_t*)&st, sizeof(st));
  f.close();

  if (n != sizeof(st) || st.magic != SETTINGS_MAGIC || st.version != SETTINGS_VERSION ||
      st.size != sizeof(st)) {
    Serial.println("[SETTINGS] Invalid file – defaults");
    return false;
  }
  uint32_t crc = esp_rom_crc32_le(0, (const uint8_t*)&st, offsetof(StoredSettings, crc));
  if (crc != st.crc) {
    Serial.println("[SETTINGS] CRC error – defaults");
    return false;
  }

  // Walidacja każdego pola – nic spoza zakresu nie trafia do programu
  if (baudAllowed(st.baud)) currentBaud = (int)st.baud;
  if (st.dispA <= DISP_MIXED) displayModeA = (DispMode)st.dispA;
  if (st.dispB <= DISP_MIXED) displayModeB = (DispMode)st.dispB;
  setRefreshSpeedIdx(st.refresh <= 2 ? st.refresh : 1);
  bridgeEnabled = (st.bridge != 0);
  if (st.frameGapMs >= 5 && st.frameGapMs <= 2000) frameSettings.timeoutMs = st.frameGapMs;

  Serial.printf("[SETTINGS] Loaded: baud=%d refresh=%s bridge=%d gap=%lu ms\n",
                currentBaud, refreshSpeedLabel(getRefreshSpeedIdx()), bridgeEnabled,
                (unsigned long)frameSettings.timeoutMs);
  return true;
}

// Stara nazwa – wołana w setup()
void loadSettingsFromSPIFFS() {
  settingsLoad();
}

bool initSPIFFS() {
  Serial.print("[SPIFFS] Initializing... ");

  if (!SPIFFS.begin(true)) {
    Serial.println("FAILED");
    return false;
  }

  Serial.println("OK");
  return true;
}

void listSPIFFSFiles() {
  if (!SPIFFS.begin(true)) return;

  Serial.println("\n[SPIFFS] File list:");
  Serial.println("===================");

  fs::File root = SPIFFS.open("/");  // UŻYJ fs::File
  if (!root) {
    Serial.println("Failed to open root");
    return;
  }

  fs::File file = root.openNextFile();  // UŻYJ fs::File
  while (file) {
    Serial.printf("  %-20s %8d bytes\n", file.name(), file.size());
    file = root.openNextFile();
  }

  root.close();
  Serial.println("===================\n");
}
bool deleteSPIFFSFile(const char* path) {
  if (!SPIFFS.begin(true)) return false;

  if (SPIFFS.exists(path)) {
    bool result = SPIFFS.remove(path);
    Serial.printf("[SPIFFS] Delete %s: %s\n", path, result ? "OK" : "FAILED");
    return result;
  }

  Serial.printf("[SPIFFS] File %s not found\n", path);
  return false;
}

void clearAllSettings() {
  Serial.println("[SPIFFS] Clearing all settings...");

  deleteSPIFFSFile("/settings.bin");
  deleteSPIFFSFile("/at_macros.json");

  // Możesz dodać inne pliki konfiguracyjne

  Serial.println("[SPIFFS] All settings cleared");
}







// =======================================================
// SETUP
// =======================================================

void setup() {
  // =============================================
  // 1. INICJALIZACJA SERIAL DEBUG
  // =============================================
  Serial.begin(115200);
  delay(100);
  Serial.println("\n\n[BOOT] RS232 Analyzer PRO v112 - Starting...");

// =============================================
// 2. KONFIGURACJA PINÓW UART (ważne: pin 27 używany też przez OSC!)
// =============================================
  // Piny UART zdefiniowane w sniffer_data.h (A: 27/26, B: 32/33)

  Serial.println("[UART] Configuring ports...");
  Serial.printf("[UART] Port A: RX=%d, TX=%d\n", UART1_RX, UART1_TX);
  Serial.printf("[UART] Port B: RX=%d, TX=%d\n", UART2_RX, UART2_TX);


  // =============================================
  // 3. INICJALIZACJA PORTÓW UART (na start)
  // =============================================
  // Sprzętowy, przezroczysty mostek A<->B – NAJPIERW, żeby linie
  // były połączone jak najszybciej po starcie.
  passthrough_begin();

  // UART-y tylko podsłuchują (bufory ustawiane przed begin()).
  uartStartBoth(currentBaud);
  snifferPortsActive = true;

  Serial.println("[UART] Ports initialized (listen-only, HW bridge)");

  // =============================================
  // 4. INICJALIZACJA WYŚWIETLACZA
  // =============================================
  Serial.println("[DISPLAY] Initializing TFT...");
  tft.init();
  tft.setRotation(1);

// Inicjalizacja KS (KeyColorScheme) jeśli istnieje
#ifdef KS
  tft.fillScreen(KS.bg);
  Serial.println("[DISPLAY] Using KS color scheme");
#else
  tft.fillScreen(TFT_BLACK);
  Serial.println("[DISPLAY] Using default colors");
#endif

  Serial.println("[DISPLAY] TFT ready");

  Serial.println("[SETUP] Initializing SPIFFS...");

  if (!initSPIFFS()) {
    Serial.println("[SETUP] WARNING: SPIFFS initialization failed");
    Serial.println("[SETUP] Settings will not be saved/loaded");

    // Możesz pokazać ostrzeżenie na ekranie
    tft.setTextColor(TFT_ORANGE, TFT_BLACK);
    tft.setCursor(50, 280);
    tft.print("SPIFFS: NOT AVAILABLE");

  } else {
// Lista plików na starcie (diagnostyka)
#if DEBUG_SPIFFS
    listSPIFFSFiles();
#endif

    reclog_init();
    if (wifi_cfg_enabled()) wifi_begin();

    // Zapisane ustawienia (jeden raz, z walidacją)
    settingsLoad();
  }

  // Zastosuj ustawienia: prędkość (UART-y) i stan mostka
  uartSetBaudBoth(currentBaud);
  passthrough_set(bridgeEnabled);

  // =============================================
  // 5. INICJALIZACJA DOTYKU
  // =============================================
  Serial.println("[TOUCH] Initializing touch controller...");
  if (!ts.begin(40)) {
    Serial.println("[TOUCH] ERROR – FT6206 not found!");
    // Kontynuuj bez dotyku - do debugowania
  } else {
    Serial.println("[TOUCH] Touch OK");
  }

// =============================================
// 6. KONFIGURACJA PINU OSC (pin 27) - TYLKO JAKO INPUT
// =============================================
#ifndef OSC_I2S_DATA_PIN
#define OSC_I2S_DATA_PIN 27  // POPRAWKA: pin 27 zamiast 25!
#endif

  // UWAGA: NIE wolno tu wołać pinMode(27, ...)! W rdzeniu ESP32 3.x pinMode()
  // odpina pin od UART1 RX (menedżer pinów) -> port A przestaje odbierać,
  // choć mostek sprzętowy dalej działa. Pin ustawia już UART jako wejście.
  Serial.printf("[OSC] Pin %d shared with UART1 RX (configured by UART)\n", OSC_I2S_DATA_PIN);
  Serial.println("[OSC] I2S NOT initialized on startup (pin shared with UART)");

  // =============================================
  // 7. INICJALIZACJA UI
  // =============================================
  // Ustaw flagi UI (z UI_ProDraw.h)
  UI_TopBarEnabled = false;
  UI_LeftMenuEnabled = false;

// 7.1 Inicjalizuj klawiaturę ekranową
#if defined(keyboard_init) || defined(KEYBOARD_SCREEN_H)
  keyboard_init();
#endif

// 7.2 Inicjalizuj panel AT
#if defined(atPanel_init) || defined(AT_PANEL_H)
  atPanel_init();
#endif

// 7.3 Inicjalizuj okna sniffera
#if defined(initDisplayWindows) || defined(SNIFFER_SCREEN_H)
  initDisplayWindows();
#endif

  // 7.4 Układ softkeys
  UI_LayoutSoftkeys(480);

  // =============================================
  // 8. INICJALIZACJA MUTEX DLA BEZPIECZEŃSTWA
  // =============================================
  Serial.println("[SYSTEM] Creating hardware mutex...");
  hardwareMutex = xSemaphoreCreateMutex();
  if (hardwareMutex == NULL) {
    Serial.println("[ERROR] Failed to create hardware mutex!");
  } else {
    Serial.println("[SYSTEM] Hardware mutex created");
  }

  // =============================================
  // 9. INICJALIZACJA ZMIENNYCH GLOBALNYCH
  // =============================================
  hardwareBusy = false;
  osc_active = false;  // Oscyloskop nieaktywny

  // =============================================
  // 9.1 INICJALIZACJA FRAME ANALYZER
  // =============================================
  Serial.println("[FRAME] Initializing Frame Analyzer...");
  frameHexView = true;  // Domyślnie widok HEX
  newFrameAvailable = false;

  // Ustawienia domyślne Frame Analyzer
  frameSettings.autoCapture = true;
  frameSettings.timeoutMs = 50;
  frameSettings.maxLength = 128;

  // Stan przechwytywania
  captureState.length = 0;
  captureState.startTime = 0;
  captureState.capturing = false;
  memset(captureState.buffer, 0, sizeof(captureState.buffer));
  frameCount = 0;
  selectedFrame = -1;
  frameScrollOffset = 0;
  dataScrollOffset = 0;
  autoScrollEnabled = true;  // ✅ Inicjalizuj
  autoFrameSelect = true;    // ✅ Inicjalizuj
  frameHexView = true;       // ✅ Inicjalizuj

  // Wyczyść bufor ramek
  //memset(frameBuffer, 0, sizeof(frameBuffer));

  Serial.println("[FRAME] Frame Analyzer initialized");

// Inicjalizuj liczniki bajtów sniffera
#ifdef byteCountA
  byteCountA = 0;
  byteCountB = 0;
#endif

  // =============================================
  // 10. RYSUJ EKRAN STARTOWY
  // =============================================
  drawMainMenu();

  // =============================================
  // 11. TEST: WYŚLIJ I WYŚWIETL KOMUNIKATY TESTOWE
  // =============================================
  // Testowe komunikaty
  String testMsgA = "[TEST] Port A ready (pin 27 as RX)";
  String testMsgB = "[TEST] Port B ready";

  // UWAGA: nic nie wysyłamy na linie RS232 – urządzenie ma być przezroczyste.

// Wyświetl na ekranie w panelach (jeśli mamy funkcje sniffera)
#if defined(addByteToBuffer) || defined(SNIFFER_SCREEN_H)
  // Symulacja odebrania danych na porcie A
  for (int i = 0; i < testMsgA.length(); i++) {
    addByteToBuffer(0, testMsgA[i]);  // Port 0 = A
  }
  // Dodaj znak nowej linii
  addByteToBuffer(0, '\r');
  addByteToBuffer(0, '\n');

  // Symulacja odebrania danych na porcie B
  for (int i = 0; i < testMsgB.length(); i++) {
    addByteToBuffer(1, testMsgB[i]);  // Port 1 = B
  }
  // Dodaj znak nowej linii
  addByteToBuffer(1, '\r');
  addByteToBuffer(1, '\n');

// Wyświetl dane na ekranie
#if defined(drawSnifferData)
  drawSnifferData();
#endif
#endif

  // =============================================
  // 12. PODSUMOWANIE
  // =============================================
  Serial.println("\n[BOOT] Setup complete!");
  Serial.println("==============================");
  Serial.println("[IMPORTANT] Pin 27 is shared: UART1_RX / OSC_I2S_DATA_PIN");
  Serial.println("[IMPORTANT] I2S will be initialized only when entering OSC mode");

  Serial.println("[READY] Device is ready for operation");
}


void loop() {
  static unsigned long lastMemoryCheck = 0;
  static unsigned long lastScreenUpdate = 0;

  unsigned long currentTime = millis();

  // ====================================================
  // 1) DIAGNOSTYKA
  // ====================================================
  if (currentTime - lastMemoryCheck > 30000) {
    //Serial.printf("[MEMORY] Heap: %d bytes, Refresh: %d ms\n",
                  ESP.getFreeHeap();//, refreshInterval);
    lastMemoryCheck = currentTime;
  }

  // ====================================================
  // 2) TOUCH + AUTO
  // ====================================================
  handleTouch();

  // REC działa w Snifferze i w podglądzie logów; wyjście na inny ekran
  // (terminal, ramki, OSC, test kabla...) kończy sesję i zamyka plik.
  if (isRecording && currentScreen != SCREEN_SNIFFER &&
      currentScreen != SCREEN_SNIFFER_READLOG) {
    reclog_stop("ZMIANA EKRANU");
  }
  reclog_service();
  wifi_loop();
  {  // ikonka Wi-Fi: odśwież przy zmianie stanu (tylko ekrany z paskiem statusu)
    static uint32_t wifiIconMs = 0;
    if (millis() - wifiIconMs > 500) {
      wifiIconMs = millis();
      if (currentScreen == SCREEN_SNIFFER || currentScreen == SCREEN_SNIFFER_READLOG ||
          currentScreen == SCREEN_CABLE || currentScreen == SCREEN_FRAME ||
          currentScreen == SCREEN_TERMINAL || currentScreen == SCREEN_SETTINGS)
        UI_WifiIconUpdate(false);
    }
  }

  rs232_auto_process();
  handleAutoDetectProcess();
  usb_test_handle();


  // ====================================================
  // 2.1) BLOKADA UI POD AUTO
  // ====================================================
  if (autoOverlayActive) {
#ifdef ESP32
    vTaskDelay(1);
#endif
    return;
  }

  // ====================================================
  // 3) ODCZYT PORTÓW
  //    Sniffer czyta porty w sniffer_loop(), tuż przed drawSnifferData().
  //    Bajty i ich czasy i tak buforuje zadanie UART (capture.cpp).
  // ====================================================
  if (currentScreen == SCREEN_FRAME) {
    captureRS232Frames();   // składanie ramek niezależnie od limitu FPS
  }

  // ====================================================
  // 4) LIMIT FPS
  // ====================================================
  if (currentTime - lastScreenUpdate < refreshInterval)
    return;
  lastScreenUpdate = currentTime;

  // ====================================================
  // 5) EKRANY
  // ====================================================
  switch (currentScreen) {

    case SCREEN_SNIFFER:
      if (!snifferPortsActive)
        activateSnifferPorts();
      sniffer_loop();
      break;

    case SCREEN_FRAME:
      frame_loop();
      break;

    case SCREEN_OSC_PRO:
      osc_pro_loop();
      break;

    case SCREEN_CABLE:
      cabletest_loop();
      break;

    case SCREEN_SNIFFER_READLOG:
      logview_loop();
      break;

    case SCREEN_TERMINAL:
      terminal_loop();
      break;

    case SCREEN_SETTINGS:
      settings_loop();
      break;

    case SCREEN_MAIN:
    default:
      break;
  }

  // ====================================================
  // 6) SPRZĄTANIE
  // ====================================================
  if (currentScreen != SCREEN_OSC_PRO) {
    osc_frame_ready = false;
  }

#ifdef ESP32
  vTaskDelay(1);
#endif
}


// =======================================================
// EKRAN GŁÓWNY – MENU PRO 2×3
// =======================================================
void drawMainMenu() {

  UI_TopBarEnabled = true;
  // *** TO MUSI BYĆ NA SAMYM POCZĄTKU ***
  tft.fillScreen(KS.bg);  // Czyści śmieci z poprzedniego ekranu
  tft.fillRect(0, 0, 480, 24, KS.bg_header);
  // TOPBAR
  UI_DrawTopBar("RS232 ANALYZER PRO");

  uint16_t tile_bg = KS.bg_panel;
  uint16_t tile_brdr = KS.btn_border;
  uint16_t tile_txt = KS.text_primary;

  // Wymiary kafelków (idealnie wyśrodkowane na 480x320)
  int tw = 140;
  int th = 70;
  int sx = 10;  // wyśrodkowane poziomo
  int sy = 72;  // wyśrodkowane pionowo
  int dx = 160;
  int dy = 95;
  int r = 10;

  int index = 0;

  // Rysowanie kafelków 2×3
  for (int row = 0; row < 2; row++) {
    for (int col = 0; col < 3; col++) {

      int x = sx + col * dx;
      int y = sy + row * dy;

      tft.fillRoundRect(x, y, tw, th, r, tile_bg);
      tft.drawRoundRect(x, y, tw, th, r, tile_brdr);

      tft.setTextColor(tile_txt);
      tft.setTextDatum(MC_DATUM);
      tft.drawString(menuNames[index], x + tw / 2, y + th / 2, 2);

      index++;
    }
  }
}

// =======================================================
// Animacja kafelków
// =======================================================
void drawTileActive(int x, int y, int w, int h) {
  tft.fillRoundRect(x, y, w, h, 10, KS.btn_active);
  tft.drawRoundRect(x, y, w, h, 10, KS.btn_border);
}

void drawTileNormal(int x, int y, int w, int h, const char* text) {
  tft.fillRoundRect(x, y, w, h, 10, KS.bg_panel);
  tft.drawRoundRect(x, y, w, h, 10, KS.btn_border);

  tft.setTextColor(KS.text_primary);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(text, x + w / 2, y + h / 2, 2);
}

// =======================================================
// OBSŁUGA DOTYKU – WERSJA POPRAWIONA (FINAL PRO)
// =======================================================
void handleTouch() {

  // ----------------------------------------------------
  // 0) BRAK DOTYKU → obsługa końca dotyku dla OSC PRO
  // ----------------------------------------------------
  // Dotyk reaguje na ZBOCZE (moment przyłożenia palca), a nie na każdy
  // obieg pętli – przytrzymanie nie powtarza akcji przycisku.
  // Puszczenie liczy się dopiero po TOUCH_RELEASE_MS bez dotyku
  // (FT6206 potrafi na chwilę "zgubić" palec).
  static const uint32_t TOUCH_RELEASE_MS = 60;
  static bool touchHeld = false;
  static uint32_t lastTouchSeen = 0;
  const uint32_t nowMs = millis();

  if (!ts.touched()) {
    if (touchHeld && nowMs - lastTouchSeen > TOUCH_RELEASE_MS) {
      touchHeld = false;
      if (currentScreen == SCREEN_OSC_PRO) osc_pro_touchEnd();
      extern bool scrollDragging;   // pasek przewijania logów
      scrollDragging = false;
    }
    return;
  }

  const bool pressEdge = !touchHeld;
  touchHeld = true;
  lastTouchSeen = nowMs;

  // ----------------------------------------------------
  // 1) MAMY DOTYK – pobieramy punkt (JEDYNE miejsce!)
  // ----------------------------------------------------
  TS_Point p = ts.getPoint();
  int x = p.y;
  int y = 320 - p.x;

  // Palec trzymany: dalej obsługujemy TYLKO przeciąganie
  // (przebieg OSC, pasek przewijania logów). Przyciski – tylko na zboczu.
  if (!pressEdge) {
    bool drag = (currentScreen == SCREEN_OSC_PRO && osc_pro_isDragArea(x, y)) ||
                (currentScreen == SCREEN_SNIFFER_READLOG && readlog_isDragArea(x, y)) ||
                (currentScreen == SCREEN_TERMINAL && terminal_isDragArea(x, y)) ||
                (currentScreen == SCREEN_FRAME && frame_isDragArea(x, y));
    if (!drag) return;
  }

  // ----------------------------------------------------
  // 2) PRIORYTET – KLAWIATURA TERMINALA
  // ----------------------------------------------------
  if (currentScreen == SCREEN_TERMINAL && keyboard_is_visible()) {
    if (y >= KEYBOARD_Y) {
      keyboard_handle_touch(x, y);
      return;
    }
  }

  // ----------------------------------------------------
  // 3) EKRAN READLOG – odcina WSZYSTKO INNE!
  // ----------------------------------------------------
  if (currentScreen == SCREEN_SNIFFER_READLOG) {
    // TYLKO obsługa softkeys UP / DOWN / BACK
    readlog_handleTouch(x, y);
    return;
  }

  // ----------------------------------------------------
  // 4) EKRAN READ (stary TXT loader)
  // ----------------------------------------------------
  if (currentScreen == SCREEN_SNIFFER_READ) {

    if (y >= SK_Y && y <= SK_Y + SK_H) {
      const int W = 90;
      const int sx = snifferSoftkeyOffsetX;

      int x_back = sx;

      if (x >= x_back && x < x_back + W) {
        currentScreen = SCREEN_SNIFFER;
        drawSnifferScreen_A2();
      }
    }

    return;
  }

  // ----------------------------------------------------
  // 5) SNIFFER — pełna obsługa paneli i softkeyów
  // ----------------------------------------------------
  if (currentScreen == SCREEN_SNIFFER) {
    sniffer_handleTouch(x, y);
    return;
  }

  // ----------------------------------------------------
  // 7) OSC PRO – DMA + touchscreen
  // ----------------------------------------------------
  if (currentScreen == SCREEN_OSC_PRO) {
    osc_pro_handleTouch(x, y);
    return;
  }

  // ----------------------------------------------------
  // 8) TEST KABLA
  // ----------------------------------------------------
  if (currentScreen == SCREEN_CABLE) {
    cabletest_handleTouch(x, y);
    return;
  }

  // ----------------------------------------------------
  // 9) FRAME ANALYZER
  // ----------------------------------------------------
  if (currentScreen == SCREEN_FRAME) {
    frame_handleTouch(x, y);  // To już masz - jest OK!
    return;
  }

  // ----------------------------------------------------
  // 10) TERMINAL
  // ----------------------------------------------------
  if (currentScreen == SCREEN_TERMINAL) {
    terminal_handleTouch(x, y);
    return;
  }

  // ----------------------------------------------------
  // 11) SETTINGS
  // ----------------------------------------------------
  if (currentScreen == SCREEN_SETTINGS) {
    settings_handleTouch(x, y);
    return;
  }

  // ----------------------------------------------------
  // 12) MENU GŁÓWNE
  // ----------------------------------------------------
  if (currentScreen == SCREEN_MAIN) {

    int tw = 140;
    int th = 70;
    int sx = 10;
    int sy = 72;
    int dx = 160;
    int dy = 95;

    int tile = -1;

    for (int row = 0; row < 2; row++) {
      for (int col = 0; col < 3; col++) {

        int tx = sx + col * dx;
        int ty = sy + row * dy;
        int index = row * 3 + col;

        if (x >= tx && x <= tx + tw && y >= ty && y <= ty + th) {
          tile = index;
        }
      }
    }

    if (tile != -1) {

      int col = tile % 3;
      int row = tile / 3;

      int xTile = sx + col * dx;
      int yTile = sy + row * dy;

      drawTileActive(xTile, yTile, tw, th);
      delay(120);
      drawTileNormal(xTile, yTile, tw, th, menuNames[tile]);

      switch (tile) {
        case 0:  // SNIFFER
          if (osc_active) {
            osc_pro_deactivate();
            delay(20);
          }
          // Porty działają cały czas (tylko nasłuch) – bez restartu UART.
          if (!snifferPortsActive) activateSnifferPorts();

          currentScreen = SCREEN_SNIFFER;
          drawSnifferScreen_A2();
          return;

        case 1:  // OSC PRO
          {
            if (!osc_active) {
              osc_pro_activate();  // uruchom I2S + DMA
            }

            currentScreen = SCREEN_OSC_PRO;
            drawOscProScreen();
            return;
          }


        case 2:  // TEST KABLA
          currentScreen = SCREEN_CABLE;
          cabletest_reset();          // rysuje ekran i startuje pomiar
          return;

        case 3:  // FRAME ANALYZER
          frame_open(SCREEN_MAIN);
          return;

        case 4:  // TERMINAL
          currentScreen = SCREEN_TERMINAL;
          terminal_init();
          return;

        case 5:  // SETTINGS
          currentScreen = SCREEN_SETTINGS;
          drawSettingsScreen();
          return;
          // W handleTouch() w przypadku 6: FRAME ANALYZER
        // W handleTouch() - case 6:
        case 6:  // FRAME ANALYZER
          {
            extern void drawLeftMenuKey(int i, bool pressed);
            drawLeftMenuKey(tile, true);
            delay(120);
            drawLeftMenuKey(tile, false);
          }

          frame_open(SCREEN_SNIFFER);
          break;
      }
    }
  }

  // ----------------------------------------------------
  // 13) KLAWISZE GLOBALNE BACK / HOME
  // ----------------------------------------------------
  int soft = SoftKeys_Hit(x, y);

  if (soft == 2) {  // HOME
    if (currentScreen == SCREEN_OSC_PRO)
      osc_pro_deactivate();
    currentScreen = SCREEN_MAIN;
    drawMainMenu();
    return;
  }

  if (soft == 1) {  // BACK
    if (currentScreen == SCREEN_OSC_PRO)
      osc_pro_deactivate();
    currentScreen = SCREEN_MAIN;
    drawMainMenu();
    return;
  }
}





void safeHardwareOperation(void (*op)(), const char* name, int timeoutMs = 200) {
  TaskHandle_t task = xTaskGetCurrentTaskHandle();
  UBaseType_t originalPriority = uxTaskPriorityGet(task);

  // Podnieś priorytet aby uniknąć deadlocków
  vTaskPrioritySet(task, configMAX_PRIORITIES - 1);

  // Wykonaj z timeoutem
  TickType_t start = xTaskGetTickCount();
  op();
  TickType_t duration = xTaskGetTickCount() - start;

  // Przywróć priorytet
  vTaskPrioritySet(task, originalPriority);

  if (duration > pdMS_TO_TICKS(timeoutMs)) {
    Serial.printf("[WARNING] %s took %lu ms (timeout: %d)\n",
                  name, pdTICKS_TO_MS(duration), timeoutMs);
  }
}

void logHardwareState() {
  Serial.printf("[STATE] OSC active: %d, Screen: %d, HW busy: %d\n",
                osc_active, currentScreen, hardwareBusy);
  Serial.printf("[STATE] Mutex available: %d\n",
                uxSemaphoreGetCount(hardwareMutex));
}

void testSPIFFS() {
  Serial.println("\n=== SPIFFS TEST ===");

  if (!initSPIFFS()) {
    Serial.println("TEST FAILED: Cannot initialize");
    return;
  }

  // Test zapisu - UŻYJ fs::File
  fs::File testFile = SPIFFS.open("/test.txt", "w");
  if (!testFile) {
    Serial.println("TEST FAILED: Cannot create file");
    return;
  }

  testFile.println("SPIFFS test - RS232 Analyzer PRO");
  testFile.printf("Timestamp: %lu\n", millis());
  testFile.printf("Free heap: %lu\n", (unsigned long)ESP.getFreeHeap());
  testFile.close();

  // Test odczytu
  testFile = SPIFFS.open("/test.txt", "r");
  if (!testFile) {
    Serial.println("TEST FAILED: Cannot read file");
    return;
  }

  Serial.println("File content:");
  while (testFile.available()) {
    Serial.write(testFile.read());
  }
  testFile.close();

  // Test usuwania
  if (SPIFFS.remove("/test.txt")) {
    Serial.println("TEST PASSED: SPIFFS is working correctly");
  } else {
    Serial.println("TEST WARNING: Cannot delete test file");
  }

  Serial.println("===================\n");
}

void deactivateSnifferPorts() {

  // NIE dezaktywuj jeśli jesteśmy w Frame Analyzer!
  if (currentScreen == SCREEN_FRAME) {
    return;
  }

  // Porty NIE są zatrzymywane: zatrzymanie UART chwilowo przejmuje pin TX
  // i mogłoby zakłócić przezroczysty mostek. Czyścimy tylko bufory.

  // wyczyść bufory sniffera
  portA_len = 0;
  portB_len = 0;
  memset(portA_buffer, 0, sizeof(portA_buffer));
  memset(portB_buffer, 0, sizeof(portB_buffer));
  windowsDirty[0] = true;
  windowsDirty[1] = true;

  Serial.println("[RS232] Ports deactivated.");
}


// void activateSnifferPorts()
// {
//     if (snifferPortsActive) return;

//     SerialPortA.begin(9600, SERIAL_8N1, UART1_RX, UART1_TX);
//     SerialPortB.begin(9600, SERIAL_8N1, UART2_RX, UART2_TX);

//     SerialPortA.setRxBufferSize(1024);
//     SerialPortB.setRxBufferSize(1024);

//     snifferPortsActive = true;

//     Serial.println("[RS232] Ports activated after touch.");
// }
void activateSnifferPorts() {
  if (snifferPortsActive) {
    Serial.println("[RS232] Ports already active");
    return;
  }

  Serial.println("[RS232] Activating ports...");

  uartStartBoth(currentBaud);

  snifferPortsActive = true;

  Serial.println("[RS232] Ports activated.");

  // Debug info
  // Serial.printf("[DEBUG] Baud rate: %d, Ports active: %d\n",
  //               currentBaud, snifferPortsActive);
}

void debugPortsState() {
  //  Serial.printf("[DEBUG] snifferPortsActive=%d\n", snifferPortsActive);
  //  Serial.printf("[DEBUG] currentScreen=%d\n", currentScreen);
  //  Serial.printf("[DEBUG] SerialPortA.baudRate()=%d\n", SerialPortA.baudRate());
  //  Serial.printf("[DEBUG] SerialPortB.baudRate()=%d\n", SerialPortB.baudRate());
}

void testSerialConnection() {
  static unsigned long lastTest = 0;

  // ❌ NIE TESTUJ, GDY AUTO AKTYWNE
  if (rs232_auto_state() != AUTO_IDLE) return;

  if (millis() - lastTest > 3000) {

    Serial.printf("[TEST] SerialPortA status: %s\n",
                  SerialPortA ? "ACTIVE" : "INACTIVE");
    Serial.printf("[TEST] Baud rate: %lu\n", (unsigned long)SerialPortA.baudRate());

    const char* testMsg = "FRAME_TEST";
    SerialPortA.write((const uint8_t*)testMsg, strlen(testMsg));
    SerialPortA.write('\n');

    lastTest = millis();
  }
}


// Funkcja aktywacji Frame Analyzer
void activateFrameAnalyzerPort() {
  Serial.println("[FRAME] Activating Frame Analyzer...");

  // Porty już działają (nasłuch, bufor 4 kB) – bez restartu UART,
  // żeby nie zakłócać mostka. Tylko zgubienie starych danych:
  capture_flush();

  Serial.println("[FRAME] Frame Analyzer activated");
}

void restoreSnifferPorts() {
  if (currentScreen == SCREEN_SNIFFER && snifferPortsActive) {
    return;  // Porty już aktywne
  }

  Serial.println("[PORT] Restoring Sniffer ports...");

  // Aktywuj Sniffer porty
  activateSnifferPorts();

  Serial.println("[PORT] Sniffer ports restored");
}