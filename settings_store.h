#pragma once
#include <Arduino.h>

// =====================================================================
//  Ustawienia trwałe – /settings.cfg w SPIFFS (magic + wersja + CRC32)
// =====================================================================

// Prędkości dostępne w ustawieniach / BAUD
extern const uint32_t SETTINGS_BAUDS[];
extern const int SETTINGS_BAUDS_N;

bool settingsSave();            // zapis bieżącego stanu; true = OK
bool settingsLoad();            // odczyt + walidacja + zastosowanie; false = brak/błąd
void settingsApplyDefaults();   // wartości fabryczne (bez zapisu)

// Odświeżanie: 0 = FAST (bez limitu), 1 = MED (33 ms), 2 = SLOW (100 ms)
void setRefreshSpeedIdx(int idx);
int  getRefreshSpeedIdx();
const char* refreshSpeedLabel(int idx);
