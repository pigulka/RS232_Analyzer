#pragma once
// Wi-Fi AP + strona WWW: pobieranie logów i podgląd na żywo
#define WIFI_SSID "RS232-Analyzer"
#define WIFI_PASS "rs232pass"
void wifi_begin();      // start AP 192.168.4.1
void wifi_end();
void wifi_loop();       // wywoływać w loop()
bool wifi_on();
void wifi_suspend();            // tymczasowo wyłącz AP (zwolnienie sterty dla OSC), bez zmiany ustawienia
void wifi_resume();             // przywróć AP, jeśli był wyłączony przez wifi_suspend()
int  wifi_clients();
bool wifi_cfg_enabled();         // zapisane w /wifi.cfg (domyślnie ON)
void wifi_set_enabled(bool on);  // włącz/wyłącz + zapisz
bool clock_valid();              // czas ustawiony z przeglądarki
bool clock_fmt(char* out, int n); // "14.11.2026 09:30:05"
