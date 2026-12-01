#pragma once
#include <Arduino.h>

// =====================================================================
//  CAPTURE – odbiór z portów A/B ze znacznikiem czasu KAŻDEGO bajtu
// ---------------------------------------------------------------------
//  Bajty odbiera zadanie UART (onReceive), a nie pętla loop(), więc
//  czas odbioru nie zależy od rysowania ekranu ani od refreshInterval.
//  Czas bajtu = chwila odbioru ostatniego bajtu paczki minus czas
//  trwania kolejnych bajtów (10 bitów / baud). Dokładność: ~2 znaki.
//
//  Producent: zadania UART1/UART2.  Konsument: loop() (Sniffer/Frame).
// =====================================================================

struct CapByte {
  uint32_t t_us;   // czas odbioru (micros)
  uint8_t  b;      // bajt
  uint8_t  port;   // 0 = A, 1 = B
};

void     capture_attach_A();    // podpina onReceive (po każdym begin portu A)
void     capture_attach_B();
void     capture_detach();      // odpina oba (np. test kabla czyta port sam)
bool     capture_pop(CapByte& out);
void     capture_flush();       // zgubienie starych danych (wejście na ekran)
uint32_t capture_dropped();     // ile bajtów przepadło, bo nikt nie odbierał
