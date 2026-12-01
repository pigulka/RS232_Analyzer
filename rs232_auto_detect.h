#pragma once
#include <Arduino.h>

// ==================================================
// STANY AUTO DETECT
// ==================================================
enum AutoDetectState {
  AUTO_IDLE,
  AUTO_LISTENING,
  AUTO_DETECTED,
  AUTO_TIMEOUT
};

// ==================================================
// WYNIK DETEKCJI JEDNEGO PORTU
// ==================================================
struct AutoDetectPortResult {
  bool     valid      = false;
  uint32_t baud       = 0;
  uint8_t  dataBits   = 8;
  float    confidence = 0.0f;
};

// Kompatybilność ze starym kodem (Twoje sniffer_screen.cpp)
typedef AutoDetectPortResult RS232AutoResult;

// ==================================================
// WYNIK DETEKCJI DUAL (A+B)
// ==================================================
struct AutoDetectDualResult {
  bool     ok       = false;   // A i B wykryte i zgodne
  bool     mismatch = false;   // A i B wykryte, ale różne
  bool     partial  = false;   // wykryto tylko jeden port
  uint32_t baudA    = 0;
  uint32_t baudB    = 0;
};

// ==================================================
// API
// ==================================================
bool rs232_auto_start();
void rs232_auto_cancel();
AutoDetectState rs232_auto_state();

// Stary interfejs (dla zgodności) – zwraca wynik PORT A
RS232AutoResult rs232_auto_result();

// Nowe: wyniki per-port
AutoDetectPortResult rs232_auto_resultA();
AutoDetectPortResult rs232_auto_resultB();

// Nowe: ocena zgodności A+B
AutoDetectDualResult rs232_auto_dual_result();

// pętla procesu (wywoływana w loop)
void rs232_auto_process();
