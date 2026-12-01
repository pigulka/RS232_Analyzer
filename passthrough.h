#pragma once
// =====================================================================
//  PASSTHROUGH – sprzętowy, przezroczysty mostek A <-> B
// ---------------------------------------------------------------------
//  Linie RX/TX są łączone bezpośrednio w macierzy GPIO ESP32
//  (sygnały SIG_IN_FUNC224/225), bez udziału CPU i UART:
//
//      A_RX (GPIO 27) ──────────────► B_TX (GPIO 33)
//      B_RX (GPIO 32) ──────────────► A_TX (GPIO 26)
//
//  - opóźnienie: kilkadziesiąt ns (+ propagacja MAX3232),
//  - działa przy KAŻDEJ prędkości / formacie / błędnych ramkach,
//  - nic nie jest buforowane, przetwarzane ani przesuwane w czasie.
//  UART1/UART2 nadal podsłuchują te same piny RX (tylko odczyt).
//
//  UWAGA: każde SerialPortX.begin()/end() przejmuje pin TX,
//  dlatego po nim trzeba wywołać passthrough_reapply()
//  (robią to funkcje uartStartA/B w uart_ports.cpp).
// =====================================================================

void passthrough_begin();      // włącz mostek (i zapamiętaj, że ma być włączony)
void passthrough_end();        // wyłącz mostek, oddaj piny TX do UART
void passthrough_set(bool on); // ON/OFF (przycisk BRIDGE)
bool passthrough_enabled();    // stan żądany przez użytkownika
void passthrough_reapply();    // przywróć routing po begin()/end() UART

// Chwilowe zawieszenie (np. test kabla musi sam nadawać).
// Nie zmienia passthrough_enabled().
void passthrough_pause();
void passthrough_resume();

// Diagnostyka: wypisuje stan routingu z rejestrów macierzy GPIO
void passthrough_print_status();

// Chwilowe przejęcie pinu TX jednego portu przez UART (np. Terminal nadaje).
// port: 0 = A (GPIO26), 1 = B (GPIO33). Drugi kierunek mostka działa dalej.
void passthrough_tx_take(int port);
void passthrough_tx_release(int port);
