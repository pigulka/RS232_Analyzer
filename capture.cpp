#include "capture.h"
#include <HardwareSerial.h>

extern HardwareSerial SerialPortA;
extern HardwareSerial SerialPortB;
extern int currentBaud;

#define CAP_RING_SIZE 4096   // potęga 2; 4096 x 8 B = 32 kB

static CapByte ring[CAP_RING_SIZE];
static volatile uint32_t head = 0;   // zapis (zadania UART)
static volatile uint32_t tail = 0;   // odczyt (loop)
static volatile uint32_t dropped = 0;
static portMUX_TYPE capMux = portMUX_INITIALIZER_UNLOCKED;

static void drainPort(HardwareSerial& port, uint8_t portId) {
  uint8_t buf[128];
  for (;;) {
    int n = port.available();
    if (n <= 0) break;
    if (n > (int)sizeof(buf)) n = sizeof(buf);
    n = port.read(buf, n);
    if (n <= 0) break;

    // Ostatni bajt odebrany "teraz"; wcześniejsze cofamy o czas znaku
    uint32_t now = micros();
    uint32_t baud = currentBaud > 0 ? (uint32_t)currentBaud : 9600;
    uint32_t byteUs = 10000000UL / baud;

    portENTER_CRITICAL(&capMux);
    for (int i = 0; i < n; i++) {
      uint32_t next = (head + 1) & (CAP_RING_SIZE - 1);
      if (next == tail) {          // pełny – gubimy najnowsze
        dropped = dropped + 1;
        continue;
      }
      CapByte& c = ring[head];
      c.t_us = now - (uint32_t)(n - 1 - i) * byteUs;
      c.b = buf[i];
      c.port = portId;
      head = next;
    }
    portEXIT_CRITICAL(&capMux);
  }
}

static void onRxA() { drainPort(SerialPortA, 0); }
static void onRxB() { drainPort(SerialPortB, 1); }

void capture_attach_A() {
  SerialPortA.setRxTimeout(2);       // zdarzenie po 2 znakach ciszy
  SerialPortA.onReceive(onRxA, false);
}

void capture_attach_B() {
  SerialPortB.setRxTimeout(2);
  SerialPortB.onReceive(onRxB, false);
}

void capture_detach() {
  SerialPortA.onReceive(NULL);
  SerialPortB.onReceive(NULL);
}

bool capture_pop(CapByte& out) {
  bool ok = false;
  portENTER_CRITICAL(&capMux);
  if (tail != head) {
    out = ring[tail];
    tail = (tail + 1) & (CAP_RING_SIZE - 1);
    ok = true;
  }
  portEXIT_CRITICAL(&capMux);
  return ok;
}

void capture_flush() {
  portENTER_CRITICAL(&capMux);
  tail = head;
  portEXIT_CRITICAL(&capMux);
}

uint32_t capture_dropped() {
  return dropped;
}
