#ifndef AT_PANEL_H
#define AT_PANEL_H

#include <Arduino.h>
#include <vector>

// ===========================================================
//   AT PANEL PRO — OSOBNY TRYB DO WYBORU KOMEND AT
//   Wyświetlany po naciśnięciu przycisku [AT]
// ===========================================================

// Stan widoczności panela
extern bool atPanelVisible;

// Struktura jednego przycisku AT
struct ATButton {
    String label;      // tekst przycisku (np. "AT+CSQ?")
    int x, y;          // pozycja
    int w, h;          // wymiary
};

// Lista przycisków AT PANEL
extern std::vector<ATButton> atButtons;

// Makra użytkownika (M1, M2)
extern String atMacro1;
extern String atMacro2;

// Inicjalizacja — ładuje makra + przygotowuje układ
void atPanel_init();

// Rysowanie pełnego panela AT
void atPanel_draw();

// Ukrywa panel
void atPanel_hide();

// Obsługa dotyku AT PANEL
// Zwraca TRUE, jeśli dotknięcie zostało obsłużone (i NIE należy już obsługiwać dotyku klawiatury)
bool atPanel_handleTouch(int tx, int ty);

// Ustaw callback, który otrzyma wybraną komendę AT
void atPanel_setCallback(void (*callback)(String));

// ===========================================================
//  FUNKCJE POMOCNICZE (wykorzystywane w .cpp)
// ===========================================================

// rysuje pojedynczy przycisk AT
void atPanel_drawButton(const ATButton& b);

// ładuje makra M1 i M2 ze SPIFFS (jeśli istnieją)
void atPanel_loadMacros();

// zapisuje makra do SPIFFS
void atPanel_saveMacros();

#endif // AT_PANEL_H
