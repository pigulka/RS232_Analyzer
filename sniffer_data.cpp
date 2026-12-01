#include "sniffer_data.h"
#include "sniffer_screen.h"
#include <HardwareSerial.h>
#include "passthrough.h"
#include "capture.h"
#include "rec_log.h"
#include "sniffer_data.h"


volatile bool portA_dataReady = false;
volatile bool portB_dataReady = false;

volatile uint32_t overflowA = 0;
volatile uint32_t overflowB = 0;

volatile SnifferViewMode snifferViewMode = VIEW_ASCII;

// sniffer_data.cpp - DODAJ TE LINIE (przed funkcjami):
int byteCountA = 0;
int byteCountB = 0;


#define DEBUG_SERIAL 1  // 1 = włącz debug, 0 = wyłącz

extern bool bridgeEnabled;  // <--- DODAJ TO!

uint8_t portA_buffer[PORT_BUFFER_SIZE];
uint8_t portB_buffer[PORT_BUFFER_SIZE];
int portA_len = 0;
int portB_len = 0;


// DODAJ TE DEKLARACJE (jeśli potrzebne):
extern DispMode displayModeA;
extern DispMode displayModeB;

bool rxA = false, txA = false;
bool rxB = false, txB = false;

unsigned long lastRxA = 0, lastTxA = 0;
unsigned long lastRxB = 0, lastTxB = 0;


extern HardwareSerial SerialPortA;
extern HardwareSerial SerialPortB;



// DODAJ TE ZMIENNE:
char byteValueA = 0;
char byteValueB = 0;
int countBytesA = 0;
int countBytesB = 0;
unsigned long lastRealData = 0;
SnifferMode snifferMode = MODE_ASCII;


// --- Prędkości transmisji ---
int baudRates[] = { 300, 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600 };
extern int baudIndex;
extern int currentBaud;

// --- Struktura optymalnych ustawień dla każdej prędkości ---
typedef struct {
  int baudRate;
  int rxBufferSize;     // Rozmiar bufora odbioru ESP32
  int txBufferSize;     // Rozmiar bufora wysyłania ESP32
  int readChunkSize;    // Ile bajtów czytać na raz
  int bridgeChunkSize;  // Ile bajtów wysyłać na raz przez bridge
  int timeoutMs;        // Timeout dla readBytes()
} BaudConfig;

BaudConfig baudConfigs[] = {
  // baud, rxBuf, txBuf, readChunk, bridgeChunk, timeout
  { 300, 64, 64, 1, 1, 50 },  // Bardzo wolne
  { 1200, 128, 128, 2, 2, 20 },
  { 2400, 128, 128, 4, 4, 10 },
  { 4800, 256, 256, 8, 8, 5 },
  { 9600, 256, 256, 16, 16, 3 },
  { 19200, 512, 512, 32, 32, 2 },
  { 38400, 512, 512, 64, 64, 1 },
  { 57600, 1024, 1024, 128, 128, 1 },
  { 115200, 2048, 2048, 256, 256, 1 },
  { 230400, 4096, 4096, 512, 512, 0 },
  { 460800, 4096, 4096, 1024, 1024, 0 },
  { 921600, 8192, 8192, 2048, 2048, 0 }
};

BaudConfig* currentConfig = &baudConfigs[0];

void setBaudRate(int newBaudIndex) {
  if (newBaudIndex < 0 || newBaudIndex >= sizeof(baudConfigs) / sizeof(baudConfigs[0])) {
    return;
  }

  baudIndex = newBaudIndex;
  currentBaud = baudRates[baudIndex];
  currentConfig = &baudConfigs[baudIndex];

  // Zmiana prędkości bez restartu UART (nie zakłóca mostka sprzętowego)
  SerialPortA.updateBaudRate(currentBaud);
  SerialPortB.updateBaudRate(currentBaud);



  Serial.printf("[CONFIG] Baud: %d, RXbuf: %d, TXbuf: %d, Chunk: %d\n",
                currentBaud, currentConfig->rxBufferSize,
                currentConfig->txBufferSize, currentConfig->readChunkSize);
}


// ======================================================
// ODBIÓR
// ======================================================
void processByte(uint8_t b, int port) {
  unsigned long now = millis();

  if (port == 0) {
    byteCountA++;
    rxA = true;
    lastRxA = now;
  } else {
    byteCountB++;
    rxB = true;
    lastRxB = now;
  }
}

void sniffer_readPorts() {
  // Bajty z obu portów przychodzą z zadania UART (capture.cpp) już ze
  // znacznikiem czasu. Tu tylko je rozkładamy na panele A/B.
  // UWAGA: przekazywanie A<->B robi SPRZĘT (passthrough.cpp) – NIC nie
  // jest wysyłane na linie.
  const bool hwBridge = passthrough_enabled();
  CapByte c;
  int budget = 2048;   // nie blokuj UI na zbyt długo

  while (budget-- > 0 && capture_pop(c)) {
    reclog_byte(c.port, c.b, c.t_us);   // nagrywanie: surowy bajt + czas (niezależnie od ekranu)
    if (c.port == 0) {
      if (portA_len < PORT_BUFFER_SIZE) {
        portA_buffer[portA_len++] = c.b;
        portA_dataReady = true;
      } else {
        overflowA = overflowA + 1;
      }
      if (hwBridge) { txB = true; lastTxB = millis(); }   // przeszło sprzętowo na B
    } else {
      if (portB_len < PORT_BUFFER_SIZE) {
        portB_buffer[portB_len++] = c.b;
        portB_dataReady = true;
      } else {
        overflowB = overflowB + 1;
      }
      if (hwBridge) { txA = true; lastTxA = millis(); }   // przeszło sprzętowo na A
    }
    processByte(c.b, c.port);
  }
}
