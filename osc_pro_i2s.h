#pragma once
#include <Arduino.h>

/*
===============================================================================
    OSC PRO DIGITAL – NAGŁÓWKI I DEFINICJE
-------------------------------------------------------------------------------
===============================================================================
*/

// ============================================================================
//   KONFIGURACJA I2S DLA OSCYLOSKOPU PRO
// ============================================================================

// Wejście danych cyfrowych z konwertera MAX3232
#define OSC_I2S_DATA_PIN      27

// Liczba próbek przechwytywanych w jednej klatce
#define OSC_I2S_SAMPLES       1024

// Częstotliwość próbkowania — 80 kHz stabilnie działa z przebiegami RS232
#define OSC_I2S_SAMPLE_RATE   80000


// ============================================================================
//   ENUM – Tryby zoom, tryggera i run-mode
// ============================================================================

// Zoom osi X — zmiana liczby próbek mieszczących się na ekranie
enum OscZoom {
    ZOOM_X1 = 1,
    ZOOM_X2 = 2,
    ZOOM_X4 = 4
};

// Tryb wyzwalania przebiegu
enum OscTriggerMode {
    TRIG_ANY = 0,   // reaguje na każdą zmianę stanu
    TRIG_RISE,      // zbocze narastające (0 → 1)
    TRIG_FALL       // zbocze opadające (1 → 0)
};

// Tryb pracy oscyloskopu
enum OscRunMode {
    RUN_AUTO = 0,   // ciągłe przechwytywanie klatek
    RUN_SINGLE      // jedna klatka po triggerze
};

// Identyfikatory przycisków ekranowych
enum OscSoftKeyID {
    SK_RUNSTOP = 1,
    SK_TRIGGER,
    SK_PRETRIG,
    SK_ZOOM,
    SK_CLEAR,  // Nowy przycisk - CLEAR
    SK_EXIT
};


extern bool markers_visible;

// ============================================================================
//   GLOBALNE ZMIENNE – deklaracje (definicje są w .cpp)
// ============================================================================

// Flaga aktywności oscyloskopu
extern bool osc_active;
extern int rs232_baud_test;  // Dodaj tę linię!

// Gettery/settery
bool osc_get_hold_active();
void osc_set_hold_active(bool value);
bool osc_get_last_byte_valid();
void osc_set_last_byte_valid(bool value);
bool osc_get_rs232_byte_valid();
void osc_set_rs232_byte_valid(bool value);
int osc_get_samples_per_bit();

// Bufor surowych danych 16-bit
//extern uint8_t osc_rawbuf[2048];  // OSC_I2S_SAMPLES * 2 = 1024 * 2 = 2048

// Bufor przetworzony (0 lub 1 dla każdej próbki)
extern uint8_t osc_frame[1024];   // OSC_I2S_SAMPLES = 1024

// Flaga — czy klatka jest gotowa do rysowania
extern volatile bool osc_frame_ready;

// Aktualne ustawienia trybów OSC PRO
extern OscTriggerMode osc_trigger_mode;
extern OscRunMode     osc_run_mode;
extern OscZoom        osc_zoom;

// Parametr pretrigger (% czasu przed zboczem)
extern int osc_pretrigger;

// Przesunięcie przebiegu przy scrollowaniu
extern int osc_scroll_offset;

// =====================================================
// STREAM TEST (USB → OSC PRO)
// =====================================================
extern bool osc_stream_active;
extern int  osc_stream_pos;
extern volatile int osc_stream_len;
extern uint8_t osc_stream_buf[1024];  // OSC_I2S_SAMPLES = 1024

// Funkcje strumienia
void osc_stream_idle_bits(int bits);
void osc_stream_push_byte(uint8_t b);
void osc_reset_stream();  // Reset strumienia i przejście do trybu live

// ===== BAUD RATE SYNCHRONIZATION =====
void osc_sync_baud_rate(int baud);
void osc_auto_adjust_view_for_baud(int baud);

// ===== TRIGGER START (RS232) =====
void osc_trig_set_enabled(bool en);
bool osc_trig_is_enabled();
void osc_trig_arm();

// ============================================================================
//   PUBLICZNE API — funkcje używane poza modułem
// ============================================================================

// Inicjalizacja I2S
void osc_pro_i2s_init();

// Start i stop przechwytywania sygnału
void osc_pro_start_capture();
void osc_pro_stop_capture();

// Odczyt ramki z DMA + konwersja 16-bit do 1-bit
bool osc_pro_read_dma_frame();

// Przetwarzanie ramkę (trigger + offset + run-mode)
void osc_pro_process_frame();

// Rysowanie pełnej klatki (status + waveform)
void osc_pro_drawFrame();

// Rysowanie UI oscyloskopu po zmianie trybu
void osc_pro_draw_soft_keys();
void drawOscProScreen();

// Obsługa panelu dotykowego
void osc_pro_handleTouch(int x, int y);
void osc_pro_touchEnd();
void osc_pro_scroll(int delta);

// Zarządzanie wejściem/wyjściem z trybu OSC PRO
void osc_pro_activate();
void osc_pro_deactivate();

// Główna pętla wykonywana w loop()
void osc_pro_loop();

// Gettery/settery
bool osc_get_hold_active();
void osc_set_hold_active(bool value);
bool osc_get_last_byte_valid();
void osc_set_last_byte_valid(bool value);
bool osc_get_rs232_byte_valid();
void osc_set_rs232_byte_valid(bool value);
int osc_get_samples_per_bit();

void osc_request_live_mode();

// ============================================================================
//   BEZPIECZEŃSTWO SPRZĘTOWE - deklaracje
// ============================================================================

#ifdef __cplusplus
extern "C" {
#endif

// Deklaracje funkcji bezpieczeństwa (zdefiniowane w głównym pliku)
extern bool safeHardwareSwitch(void (*func)(void), const char* operation);
extern void logHardwareState();
extern bool isHardwareBusy();

#ifdef __cplusplus
}
#endif

// Zmienne globalne (zadeklarowane jako extern)
extern SemaphoreHandle_t hardwareMutex;
extern volatile bool hardwareBusy;




// #pragma once
// #include <Arduino.h>

// void drawOscProScreen();
// void osc_pro_activate();
// void osc_pro_deactivate();   // (opcjonalnie)
// void osc_pro_loop();
// extern bool osc_active;
// void osc_request_live_mode();
// void osc_reset_stream();

// // Gettery/settery
// bool osc_get_hold_active();
// void osc_set_hold_active(bool value);
// bool osc_get_last_byte_valid();
// void osc_set_last_byte_valid(bool value);
// bool osc_get_rs232_byte_valid();
// void osc_set_rs232_byte_valid(bool value);

// //int osc_samples_per_bit_local();
// int osc_get_samples_per_bit();

// // Dodaj w sekcji publicznych funkcji
// void osc_reset_to_live_mode();
// // W sekcji extern zmiennych:
// extern bool osc_stream_active;
// extern int  osc_stream_pos;
// extern volatile int osc_stream_len;
// extern uint8_t osc_stream_buf[OSC_I2S_SAMPLES];

// // =====================================================
// // USB TEST STREAM – deklaracje
// // =====================================================
// #ifdef __cplusplus
// extern "C" {
// #endif

// void usb_test_execute(String cmd);
// void usb_send_byte(uint8_t b);
// void usb_send_bitframe(const String& bits);
// static void usb_stream_begin();
// static void usb_stream_end();

// #ifdef __cplusplus
// }
// #endif

// // ===== BAUD RATE SYNCHRONIZATION =====
// void osc_sync_baud_rate(int baud);
// void osc_auto_adjust_view_for_baud(int baud);

// /*
// ===============================================================================
//     OSC PRO DIGITAL – NAGŁÓWKI I DEFINICJE (WERSJA DOKUMENTACYJNA)
// -------------------------------------------------------------------------------
//     Ten plik zawiera:

//     • definicje parametrów pracy oscyloskopu,
//     • enumeracje trybów pracy,
//     • deklaracje buforów,
//     • deklaracje funkcji eksportowanych do reszty programu.

//     Jest to interfejs pomiędzy modułem OSC PRO
//     a główną aplikacją (menu, obsługa dotyku, loop główny).
// ===============================================================================
// */


// // ============================================================================
// //   KONFIGURACJA I2S DLA OSCYLOSKOPU PRO
// // ============================================================================

// // Wejście danych cyfrowych z konwertera MAX3232
// #define OSC_I2S_DATA_PIN      27

// // Liczba próbek przechwytywanych w jednej klatce
// #define OSC_I2S_SAMPLES       1024

// // Częstotliwość próbkowania — 80 kHz stabilnie działa z przebiegami RS232
// #define OSC_I2S_SAMPLE_RATE   80000//poprzednio 80000



// // ============================================================================
// //   ENUM – Tryby zoom, tryggera i run-mode
// // ============================================================================

// // Zoom osi X — zmiana liczby próbek mieszczących się na ekranie
// enum OscZoom {
//     ZOOM_X1 = 1,
//     ZOOM_X2 = 2,
//     ZOOM_X4 = 4
// };

// // Tryb wyzwalania przebiegu
// enum OscTriggerMode {
//     TRIG_ANY = 0,   // reaguje na każdą zmianę stanu
//     TRIG_RISE,      // zbocze narastające (0 → 1)
//     TRIG_FALL       // zbocze opadające (1 → 0)
// };

// // Tryb pracy oscyloskopu
// enum OscRunMode {
//     RUN_AUTO = 0,   // ciągłe przechwytywanie klatek
//     RUN_SINGLE      // jedna klatka po triggerze
// };

// // Identyfikatory przycisków ekranowych
// enum OscSoftKeyID {
//     SK_RUNSTOP = 1,
//     SK_TRIGGER,
//     SK_PRETRIG,
//     SK_ZOOM,
//      SK_CLEAR,  // Nowy przycisk - CLEAR
//     SK_EXIT
// };



// // ============================================================================
// //   GLOBALNE ZMIENNE – deklaracje (definicje są w .cpp)
// // ============================================================================

// // Flaga aktywności oscyloskopu
// extern bool osc_active;  // ← DODAJ TĄ LINIĘ

// // Bufor surowych danych 16-bit
// extern uint8_t osc_rawbuf[OSC_I2S_SAMPLES * 2];

// // Bufor przetworzony (0 lub 1 dla każdej próbki)
// extern uint8_t osc_frame[OSC_I2S_SAMPLES];

// // Flaga — czy klatka jest gotowa do rysowania
// extern volatile bool osc_frame_ready;

// // Aktualne ustawienia trybów OSC PRO
// extern OscTriggerMode osc_trigger_mode;
// extern OscRunMode     osc_run_mode;
// extern OscZoom        osc_zoom;

// // Parametr pretrigger (% czasu przed zboczem)
// extern int osc_pretrigger;

// // Przesunięcie przebiegu przy scrollowaniu
// extern int osc_scroll_offset;


// // =====================================================
// // STREAM TEST (USB → OSC PRO)
// // =====================================================
// extern bool osc_stream_active;
// extern int  osc_stream_pos;
// extern volatile int osc_stream_len;
// extern uint8_t osc_stream_buf[OSC_I2S_SAMPLES];

// // Funkcje strumienia
// void osc_stream_idle_bits(int bits);
// void osc_stream_push_byte(uint8_t b);
// void osc_reset_stream();  // Reset strumienia i przejście do trybu live

// // ===== BAUD RATE SYNCHRONIZATION =====
// void osc_sync_baud_rate(int baud);
// void osc_auto_adjust_view_for_baud(int baud);

// // ===== TRIGGER START (RS232) =====
// void osc_trig_set_enabled(bool en);
// bool osc_trig_is_enabled();
// void osc_trig_arm();





// // ============================================================================
// //   PUBLICZNE API — funkcje używane poza modułem
// // ============================================================================

// // Inicjalizacja I2S
// void osc_pro_i2s_init();

// // Start i stop przechwytywania sygnału
// void osc_pro_start_capture();
// void osc_pro_stop_capture();

// // Odczyt ramki z DMA + konwersja 16-bit do 1-bit
// bool osc_pro_read_dma_frame();

// // Przetwarzanie ramki (trigger + offset + run-mode)
// void osc_pro_process_frame();

// // Rysowanie pełnej klatki (status + waveform)
// void osc_pro_drawFrame();

// // Rysowanie UI oscyloskopu po zmianie trybu
// void osc_pro_draw_soft_keys();
// void drawOscProScreen();

// // Obsługa panelu dotykowego
// void osc_pro_handleTouch(int x, int y);
// void osc_pro_touchEnd();
// void osc_pro_scroll(int delta);

// // Zarządzanie wejściem/wyjściem z trybu OSC PRO
// void osc_pro_activate();
// void osc_pro_deactivate();

// // Główna pętla wykonywana w loop()
// void osc_pro_loop();

// // ============================================================================
// //   BEZPIECZEŃSTWO SPRZĘTOWE - deklaracje
// // ============================================================================

// #ifdef __cplusplus
// extern "C" {
// #endif

// // Deklaracje funkcji bezpieczeństwa (zdefiniowane w głównym pliku)
// extern bool safeHardwareSwitch(void (*func)(void), const char* operation);
// extern void logHardwareState();
// extern bool isHardwareBusy();

// #ifdef __cplusplus
// }
// #endif

// // Zmienne globalne (zadeklarowane jako extern)
// extern SemaphoreHandle_t hardwareMutex;
// extern volatile bool hardwareBusy;

// // ===== RS232 TEST STREAM (logic stream into osc_frame[]) =====
//  void osc_stream_idle_bits(int bits);
// void osc_stream_push_byte(uint8_t b);
// // void osc_stream_set_baud(int baud);   // opcjonalnie, ale przydatne
// // int  osc_stream_get_baud();

// // ===== TRIGGER START (RS232) =====
// void osc_trig_set_enabled(bool en);
// bool osc_trig_is_enabled();
// void osc_trig_arm();   // uzbrój trigger (np. po nowym bajcie)
// // =====================================================
// // STREAM TEST (USB → OSC PRO)
// // =====================================================
// extern bool osc_stream_active;
// extern int  osc_stream_pos;

