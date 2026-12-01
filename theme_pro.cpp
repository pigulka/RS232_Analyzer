// theme_pro.cpp - TUTAJ definiujemy KS
#include "UI_ProTheme.h"

// DEFINICJA zmiennej KS (tylko tutaj!)
KeyColorScheme KS = {

    // --- TŁA ---
    .bg             = 0x0000,   // czarny
    .bg_panel       = 0x2104,   // ciemny grafit
    .bg_header      = 0x2104,   // ciemny grafit
    .bg_panel_dark  = 0x1082,   // jeszcze ciemniejszy grafit

    // --- TEKST ---
    .text_primary   = 0xFFFF,   // biały
    .text_secondary = 0xC618,   // jasny szary
    .text_disabled  = 0x8410,   // ciemny szary

    // --- AKCENTY ---
    .accentA        = 0x07FF,   // cyjan
    .accentB        = 0xFFE0,   // żółty

    // --- PRZYCISKI ---
    .btn_bg         = 0x2104,   // grafit
    .btn_border     = 0x3186,   // szary
    .btn_active     = 0x52AA,   // zielonkawy

    // --- STATUS ---
    .bg_status      = 0x2104,   // grafit
    .status_text    = 0xFFFF    // biały
};
