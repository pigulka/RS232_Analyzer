#include <Arduino.h>
#include <TFT_eSPI.h>
#include <SPIFFS.h>
#include "at_panel.h"

extern TFT_eSPI tft;

// =============================================================
//  GLOBALNE
// =============================================================

bool atPanelVisible = false;
std::vector<ATButton> atButtons;

String atMacro1 = "AT+RST";
String atMacro2 = "AT+CSQ?";

static void (*at_callback)(String) = nullptr;

// Stała pozycja – pojawia się NAD klawiaturą
static const int PANEL_X = 0;
static const int PANEL_Y = 40;      // AT PANEL pojawia się na górze ekranu
static const int PANEL_W = 480;
static const int PANEL_H = 150;

// PARAMETRY PRZYCISKÓW W AT PANELU
static const int BTN_W = 120;
static const int BTN_H = 28;
static const int BTN_MARGIN = 4;

// =============================================================
//  ŁADOWANIE I ZAPIS MAKR
// =============================================================

void atPanel_loadMacros() {
    if (!SPIFFS.begin(true)) return;

    if (!SPIFFS.exists("/at_macros.json")) return;

    fs::File f = SPIFFS.open("/at_macros.json", "r");

    if (!f) return;

    String content = f.readString();
    f.close();

    int m1pos = content.indexOf("\"M1\"");
    int m2pos = content.indexOf("\"M2\"");

    if (m1pos >= 0) {
        int q1 = content.indexOf("\"", m1pos + 4);
        int q2 = content.indexOf("\"", q1 + 1);
        atMacro1 = content.substring(q1 + 1, q2);
    }

    if (m2pos >= 0) {
        int q1 = content.indexOf("\"", m2pos + 4);
        int q2 = content.indexOf("\"", q1 + 1);
        atMacro2 = content.substring(q1 + 1, q2);
    }
}

void atPanel_saveMacros() {
    if (!SPIFFS.begin(true)) return;

    fs::File f = SPIFFS.open("/at_macros.json", "w");
    if (!f) return;

    f.print("{\"M1\":\"" + atMacro1 + "\",\"M2\":\"" + atMacro2 + "\"}");
    f.close();
}

// =============================================================
//  TWORZENIE UKŁADU PRZYCISKÓW W AT PANELU
// =============================================================

void atPanel_init() {
    atButtons.clear();

    // lista komend AT
    const char* items[] = {
        "AT",
        "AT+CSQ?",
        "AT+GCLI?",
        "AT+RST",
        "AT+ATR",
        "AT+CREG?",
        "AT+CPIN?",
        "AT+CGATT?",
        "AT+CGDCONT?",
        "M1",
        "M2",
        "X"
    };

    atPanel_loadMacros();

    int idx = 0;

    for (int r = 0; r < 4; r++) {
        for (int c = 0; c < 3; c++) {

            if (idx >= 12) break;

            ATButton b;
            b.label = items[idx];
            b.w = BTN_W;
            b.h = BTN_H;

            b.x = c * (BTN_W + BTN_MARGIN);
            b.y = PANEL_Y + r * (BTN_H + BTN_MARGIN);

            atButtons.push_back(b);

            idx++;
        }
    }
}

// =============================================================
//  RYSOWANIE JEDNEGO PRZYCISKU
// =============================================================

void atPanel_drawButton(const ATButton& b) {
    tft.fillRect(b.x, b.y, b.w, b.h, 0x528A);
    tft.drawRect(b.x, b.y, b.w, b.h, TFT_WHITE);

    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_WHITE, 0x528A);
    tft.drawString(b.label, b.x + b.w/2, b.y + b.h/2, 2);
}

// =============================================================
//  RYSOWANIE CAŁEGO PANELU
// =============================================================

void atPanel_draw() {
    if (!atPanelVisible) return;

    tft.fillRect(PANEL_X, PANEL_Y, PANEL_W, PANEL_H, 0x2104);

    for (auto& b : atButtons)
        atPanel_drawButton(b);
}

// =============================================================
//  UKRYWANIE PANELU
// =============================================================

void atPanel_hide() {
    atPanelVisible = false;
    // odśwież UI terminala / klawiatury w miejscu panela
    tft.fillRect(PANEL_X, PANEL_Y, PANEL_W, PANEL_H, TFT_BLACK);
}

// =============================================================
//  OBSŁUGA DOTYKU
// =============================================================

bool atPanel_handleTouch(int tx, int ty) {
    if (!atPanelVisible)
        return false;

    for (auto& b : atButtons) {
        if (tx >= b.x && tx <= b.x + b.w &&
            ty >= b.y && ty <= b.y + b.h) {

            if (b.label == "X") {
                atPanel_hide();
                return true;
            }

            String cmd = b.label;

            if (cmd == "M1") cmd = atMacro1;
            if (cmd == "M2") cmd = atMacro2;

            if (at_callback)
                at_callback(cmd);

            atPanel_hide();
            return true;
        }
    }

    return true;
}

// =============================================================
//  CALLBACK
// =============================================================

void atPanel_setCallback(void (*callback)(String)) {
    at_callback = callback;
}
