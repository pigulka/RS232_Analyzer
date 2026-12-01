#include "uart_ports.h"
#include "sniffer_data.h"   // UART1_RX/TX, UART2_RX/TX
#include "passthrough.h"
#include "capture.h"
#include <HardwareSerial.h>
#include "soc/gpio_struct.h"
#include "hal/gpio_ll.h"

extern HardwareSerial SerialPortA;
extern HardwareSerial SerialPortB;

// Gdy UART zwalnia pin TX, pin przechodzi na zwykłe GPIO.
// Ustawiamy wtedy poziom 1 (= stan spoczynkowy linii), żeby nie
// wygenerować na linii impulsu BREAK.
static void idleHigh(int tx) {
  gpio_ll_set_level(&GPIO, tx, 1);
}

static void startPort(HardwareSerial& port, uint32_t baud, int rx, int tx) {
  idleHigh(tx);
  port.end();                        // bufory można zmienić tylko gdy port stoi
  port.setRxBufferSize(UART_RX_BUF);
  port.setTxBufferSize(UART_TX_BUF);
  port.begin(baud, SERIAL_8N1, rx, tx);
  port.setTimeout(0);
}

void uartStartA(uint32_t baud) {
  startPort(SerialPortA, baud, UART1_RX, UART1_TX);
  capture_attach_A();
  passthrough_reapply();
}

void uartStartB(uint32_t baud) {
  startPort(SerialPortB, baud, UART2_RX, UART2_TX);
  capture_attach_B();
  passthrough_reapply();
}

void uartStartBoth(uint32_t baud) {
  startPort(SerialPortA, baud, UART1_RX, UART1_TX);
  startPort(SerialPortB, baud, UART2_RX, UART2_TX);
  capture_attach_A();
  capture_attach_B();
  passthrough_reapply();
  Serial.printf("[UART] A+B started @ %lu, RX buf %d\n", (unsigned long)baud, UART_RX_BUF);
}

void uartStopA() {
  idleHigh(UART1_TX);
  SerialPortA.end();
  passthrough_reapply();
}

void uartStopB() {
  idleHigh(UART2_TX);
  SerialPortB.end();
  passthrough_reapply();
}

void uartSetBaudBoth(uint32_t baud) {
  SerialPortA.updateBaudRate(baud);
  SerialPortB.updateBaudRate(baud);
}
