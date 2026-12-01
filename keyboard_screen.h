#ifndef KEYBOARD_SCREEN_H
#define KEYBOARD_SCREEN_H

#include <Arduino.h>

// =====================================================================
//  KLAWIATURA EKRANOWA – styl "A" (przyrząd), 5 rzędów x 10 kolumn
//  Rząd 0..3 zależy od trybu, rząd 4 wspólny:
//    MODE | SPACJA (2) | HIST | . | , | <-- | CLR | ENTER (2)
// =====================================================================

extern int KEYBOARD_Y;           // górna krawędź klawiatury (domyślnie 320 - KEYBOARD_TOTAL_H)
#define KEYBOARD_X     0
#define KEY_WIDTH      48
#define KEY_HEIGHT     29          // rzędy 0..3
#define KEY_HEIGHT_BOT 42          // rząd 4 (MODE/SPACJA/ENTER) – większe klawisze
#define KEYBOARD_TOTAL_H (4 * KEY_HEIGHT + KEY_HEIGHT_BOT)   // 158
#define KEYBOARD_ROWS  5
#define KEYBOARD_COLS  10

enum KeyboardMode {
  KB_LOWER = 0,    // abc
  KB_UPPER,        // ABC
  KB_NUMBERS,      // 123 + znaki sterujące (^Z, ESC, TAB...)
  KB_HEX,          // wpisywanie bajtów HEX + CRC16 Modbus
  KB_AT            // gotowe komendy AT
};
#define KB_MODE_COUNT 5

// Kody klawiszy specjalnych (poza zakresem bajtu 0..255)
#define KV_BS     0x100
#define KV_CLR    0x101
#define KV_ENTER  0x102
#define KV_MODE   0x103
#define KV_HIST   0x104
#define KV_CRC16  0x105
#define KV_NONE   0x1FF

// Callback: wartość 0..255 = bajt do wstawienia, >= 0x100 = klawisz specjalny
typedef void (*KeyboardCallback)(int);

void keyboard_init();
void keyboard_show();
void keyboard_hide();
bool keyboard_is_visible();
void keyboard_draw();
void keyboard_handle_touch(int x, int y);
void keyboard_set_callback(KeyboardCallback callback);
void keyboard_next_mode();
void keyboard_set_mode(KeyboardMode mode);
KeyboardMode keyboard_get_mode();
const char* keyboard_mode_name();

extern KeyboardMode kb_mode;
extern bool keyboard_visible;

#endif
