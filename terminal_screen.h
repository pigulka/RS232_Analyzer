#ifndef TERMINAL_SCREEN_H
#define TERMINAL_SCREEN_H

#include <Arduino.h>

void drawTerminalScreen();
void terminal_init();
void terminal_handleTouch(int x, int y);
void terminal_loop();
bool terminal_isDragArea(int x, int y);

// Dodaj deklaracje bufora i kursora
extern char terminal_input_buffer[128];
extern int terminal_cursor_pos;
extern bool terminal_cursor_visible;
extern bool terminal_active;

extern String terminal_input;

#endif