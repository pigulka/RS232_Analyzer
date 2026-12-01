#pragma once
#include <Arduino.h>

enum AppScreen {
  SCREEN_MAIN,
  SCREEN_SNIFFER,
  SCREEN_OSC,
  SCREEN_OSC_PRO,     // <<< NOWY MODUŁ
  SCREEN_CABLE,
  SCREEN_FRAME,
  SCREEN_TERMINAL,
  SCREEN_SETTINGS,
  // NOWE EKRANY
    SCREEN_SNIFFER_SAVED,
    SCREEN_SNIFFER_READ,
    SCREEN_SNIFFER_READLOG
};


extern AppScreen currentScreen;
void drawMainMenu(); 
//SCREEN_SNIFFER_READ;


