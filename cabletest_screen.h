#pragma once
#include <Arduino.h>
#include <TFT_eSPI.h>

extern TFT_eSPI tft;

// =====================================================
// Struktura wyników testu kabla
// =====================================================
struct CableTestResult {
    bool ab_ok;
    bool ba_ok;
    bool loopA_ok;
    bool loopB_ok;

    String cableType;
    String fault;
    int quality;
};

extern CableTestResult CT;

// =====================================================
// ZMIENNE TESTU
// =====================================================
// UWAGA: musi być uint8_t, a nie int
extern uint8_t scan_progress;      
extern uint32_t scan_lastUpdate;
extern bool cabletest_done;


// =====================================================
// FUNKCJE PUBLICZNE (tylko te 3)
// =====================================================
void drawCabletestScreen_PROPLUS();
void cabletest_loop();
void cabletest_handleTouch(int x, int y);
void cabletest_reset();   // wywołaj przy WEJŚCIU do testu (startuje nowy pomiar)
