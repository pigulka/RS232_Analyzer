// UI_ProTheme.h - TYLKO struktura, bez definicji zmiennych
#pragma once
#include <stdint.h>

struct KeyColorScheme {
    uint16_t bg;
    uint16_t bg_panel;
    uint16_t bg_header;
      uint16_t bg_panel_dark;    // DODAJ TO
    uint16_t text_primary;
      uint16_t text_secondary;   // DODAJ TO
    uint16_t text_disabled;    // DODAJ TO
    uint16_t accentA;
    uint16_t accentB;
    uint16_t btn_bg;
    uint16_t btn_border;
    uint16_t btn_active;
    // DODAJ TE - ale tylko jako deklaracje pól w strukturze
    uint16_t bg_status;
    uint16_t status_text;
};

// TYLKO deklaracja zewnętrzna
extern KeyColorScheme KS;