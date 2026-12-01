#ifndef UI_LAYOUT_A2_H
#define UI_LAYOUT_A2_H

// Deklaracje funkcji dostępnych globalnie dla wszystkich ekranów

void drawStatusBar_A2();
void drawLeftMenu_A2();
void drawSoftkeys_A2(const char* btn3, const char* btn4, uint16_t color3, uint16_t color4);
int  LeftMenu_Hit(int x, int y);
void drawMainMenu();

#endif
