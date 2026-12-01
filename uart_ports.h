#pragma once
#include <Arduino.h>

// Jedyne miejsce, które uruchamia / zatrzymuje porty RS232.
// Ustawia bufory PRZED begin() (wymóg rdzenia ESP32 3.x)
// i po każdej zmianie przywraca sprzętowy mostek A<->B.

#define UART_RX_BUF 4096
#define UART_TX_BUF 1024

void uartStartA(uint32_t baud);
void uartStartB(uint32_t baud);
void uartStartBoth(uint32_t baud);
void uartStopA();
void uartStopB();
void uartSetBaudBoth(uint32_t baud);  // zmiana prędkości bez restartu
