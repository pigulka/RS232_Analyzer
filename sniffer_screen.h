
#ifndef SNIFFER_SCREEN_H
#define SNIFFER_SCREEN_H

#pragma once
#include "layout_const.h"   // MUSI być pierwsze!
#include <Arduino.h>
#include <TFT_eSPI.h>

void readlog_handleTouch(int x, int y);     // <<< DODAJ TO

// ============================================================================
//   DEFINIcje STAŁYCH
// ============================================================================
#ifndef TERMINAL_INPUT_BUFFER_SIZE
#define TERMINAL_INPUT_BUFFER_SIZE 128
#endif

#ifndef TERMINAL_HISTORY_SIZE
#define TERMINAL_HISTORY_SIZE 10
#endif

#ifndef TERMINAL_MAX_LINES
#define TERMINAL_MAX_LINES 20
#endif

#ifndef TERMINAL_INPUT_Y
#define TERMINAL_INPUT_Y 150
#endif

#ifndef TERMINAL_INPUT_H
#define TERMINAL_INPUT_H 30
#endif

// Kolory
#ifndef COL_INFO
#define COL_INFO 0x07FF  // CYAN
#endif

#ifndef COL_RX
#define COL_RX 0xFBE0    // ORANGE
#endif

#ifndef COL_TX
#define COL_TX 0x7E0     // GREEN
#endif

#ifndef COL_INPUT_BG
#define COL_INPUT_BG TFT_BLACK
#endif

#ifndef COL_INPUT_TEXT
#define COL_INPUT_TEXT TFT_WHITE
#endif

#ifndef COL_CURSOR
#define COL_CURSOR TFT_WHITE
#endif

// ============================================================================
//   STRUKTURY
// ============================================================================
struct TerminalConfig {
    int port;
    long baud;
    int data_bits;
    char parity;
    int stop_bits;
    int flow_control;
};

// ============================================================================
//   DEKLARACJE FUNKCJI
// ============================================================================
void terminal_init();
void terminal_clear_screen();
void terminal_draw_screen();
void terminal_handleTouch(int x, int y);
void terminal_handle_key_press(char key);
void terminal_add_line(const char* text, uint16_t color = TFT_WHITE);
void terminal_send_string(const char* str);
void terminal_loop();

// ============================================================================
//   DEKLARACJE ZMIENNYCH GLOBALNYCH (extern)
// ============================================================================
extern bool terminal_active;
extern char terminal_input_buffer[];
extern int terminal_cursor_pos;
extern bool terminal_cursor_visible;
extern TerminalConfig terminal_config;
extern bool serial_connected;

#endif // TERMINAL_SCREEN_H

// DODAJ TE LINIE:
extern int byteCountA;
extern int byteCountB;

void drawSnifferData();
void sniffer_init();
void sniffer_loop();
void drawSnifferScreen_A2();
void sniffer_handleTouch(int x, int y);
void drawWatermark(const char* text, int x, int y, int w, int h);
void drawDataGrid_A2(int x, int y, int w, int h);
void clearPanelArea(int panel);



#ifndef MAX_LINE_LEN
#define MAX_LINE_LEN 70
#endif
#define MAX_LINES 12        // Maksymalna liczba linii w oknie

// Tryby wyświetlania
enum DispMode {
    DISP_ASCII,   // byłe MODE_ASCII
    DISP_HEX,     // byłe MODE_HEX  
    DISP_MIXED    // byłe MODE_MIXED
};

// Zmienne globalne
extern char linesA[MAX_LINES][MAX_LINE_LEN + 1];
extern char linesB[MAX_LINES][MAX_LINE_LEN + 1];
extern int currentLineA, posInLineA;
extern int currentLineB, posInLineB;
//extern DisplayMode displayModeA, displayModeB;
extern bool windowsDirty[2];

// Prototypy funkcji
void scrollWindowUp(int window);
void initDisplayWindows();
void displayByteWithScroll(uint8_t data, int window, DispMode mode);
//void scrollWindowUp(int window);
void redrawWindow(int window, int panelY, uint16_t color);
void clearWindow(int window);
void drawDisplayData();

// DEKLARACJE ZMIENNYCH (extern - definicje w .cpp)
extern DispMode displayModeA;
extern DispMode displayModeB;
extern bool windowsDirty[2];



