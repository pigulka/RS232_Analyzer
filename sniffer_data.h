

#ifndef SNIFFER_DATA_H
#define SNIFFER_DATA_H


#include <stdint.h>
#include <Arduino.h>

// === UART PINS CONFIG ===
// Bezpieczne piny dla UART (nie ADC, nie używane przez inne funkcje)
// Port A = UART1, Port B = UART2. Te same piny tworzą sprzętowy mostek:
//   GPIO27 (A RX) -> GPIO33 (B TX),  GPIO32 (B RX) -> GPIO26 (A TX)
#define UART1_RX 27  // Port A RX (z MAX3232 #1); ten sam pin czyta OSC PRO (I2S)
#define UART1_TX 26  // Port A TX (do MAX3232 #1)
#define UART2_RX 32  // Port B RX (z MAX3232 #2)
#define UART2_TX 33  // Port B TX (do MAX3232 #2)

extern volatile bool portA_dataReady;
extern volatile bool portB_dataReady;
extern volatile uint32_t overflowA;
extern volatile uint32_t overflowB;

void processByte(uint8_t data, int port);
void sniffer_readPorts();

#define FRAME_GAP_MS 40   // 30–50 ms to dobry start dla RS232


#include <Arduino.h>

extern int baudIndex;
extern int currentBaud;

enum SnifferViewMode {
    VIEW_ASCII = 0,
    VIEW_HEX,
    VIEW_MIXED
};

extern volatile SnifferViewMode snifferViewMode;


enum SnifferMode {
    MODE_ASCII = 0,
    MODE_HEX   = 1,
    MODE_BOTH  = 2
};

#define PORT_BUFFER_SIZE 1024

extern uint8_t portA_buffer[PORT_BUFFER_SIZE];
extern uint8_t portB_buffer[PORT_BUFFER_SIZE];
extern int portA_len;
extern int portB_len;


extern SnifferMode snifferMode;


// sniffer_data.h - DODAJ TE LINIE:
extern int byteCountA;
extern int byteCountB;

// Flagi zdarzeń
extern bool rxA, txA;
extern bool rxB, txB;

extern unsigned long lastRxA, lastTxA;
extern unsigned long lastRxB, lastTxB;

// DODAJ TE ZMIENNE Z PROTO TYPU:
extern char byteValueA;
extern char byteValueB;
extern int countBytesA;
extern int countBytesB;
extern unsigned long lastRealData;

// Funkcja odbioru
void sniffer_readPorts();

#endif
