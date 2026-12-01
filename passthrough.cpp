#include <Arduino.h>
#include "passthrough.h"
#include "sniffer_data.h"   // UART1_RX/TX, UART2_RX/TX

#include "esp_rom_gpio.h"
#include "soc/gpio_sig_map.h"
#include "soc/gpio_struct.h"
#include "soc/io_mux_reg.h"
#include "hal/gpio_ll.h"

// Sygnały "przelotowe" macierzy GPIO: wejście N -> wyjście N
#define PT_SIG_A_TO_B  SIG_IN_FUNC224_IDX
#define PT_SIG_B_TO_A  SIG_IN_FUNC225_IDX

static bool ptWanted = true;   // domyślnie mostek włączony
static bool ptPaused = false;
static bool ptActive = false;

static void routeIn(int pin, uint32_t sig) {
  esp_rom_gpio_pad_select_gpio(pin);
  PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[pin]);
  esp_rom_gpio_connect_in_signal(pin, sig, false);
}

static void routeOut(int pin, uint32_t sig) {
  esp_rom_gpio_pad_select_gpio(pin);
  PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[pin]);   // odczyt zwrotny poziomu (diagnostyka PASS)
  esp_rom_gpio_connect_out_signal(pin, sig, false, false);
  // Włączenie wyjścia sterujemy rejestrem GPIO_ENABLE (a nie "peryferium")
  GPIO.func_out_sel_cfg[pin].oen_sel = 1;
  gpio_ll_output_enable(&GPIO, pin);
}

static void applyRouting() {
  // A_RX -> B_TX
  routeIn(UART1_RX, PT_SIG_A_TO_B);
  routeOut(UART2_TX, PT_SIG_A_TO_B);
  // B_RX -> A_TX
  routeIn(UART2_RX, PT_SIG_B_TO_A);
  routeOut(UART1_TX, PT_SIG_B_TO_A);
  ptActive = true;
}

static void releaseRouting() {
  // Piny TX z powrotem do UART (stan spoczynkowy = 1 z UART)
  esp_rom_gpio_connect_out_signal(UART1_TX, U1TXD_OUT_IDX, false, false);
  esp_rom_gpio_connect_out_signal(UART2_TX, U2TXD_OUT_IDX, false, false);
  ptActive = false;
}

void passthrough_reapply() {
  if (ptWanted && !ptPaused) applyRouting();
}

void passthrough_begin() {
  ptWanted = true;
  passthrough_reapply();
  Serial.printf("[PASS] HW bridge ON: GPIO%d->GPIO%d, GPIO%d->GPIO%d\n",
                UART1_RX, UART2_TX, UART2_RX, UART1_TX);
}

void passthrough_end() {
  ptWanted = false;
  releaseRouting();
  Serial.println("[PASS] HW bridge OFF");
}

void passthrough_set(bool on) {
  if (on) passthrough_begin();
  else passthrough_end();
}

bool passthrough_enabled() {
  return ptWanted;
}

void passthrough_pause() {
  ptPaused = true;
  if (ptActive) releaseRouting();
}

void passthrough_resume() {
  ptPaused = false;
  passthrough_reapply();
}

void passthrough_print_status() {
  Serial.println("\n=== HW BRIDGE STATUS ===");
  Serial.printf("wanted=%d paused=%d active=%d\n", ptWanted, ptPaused, ptActive);
  // Wyjścia: jaki sygnał steruje pinem TX
  Serial.printf("GPIO%d (A TX) out_sel=%u (oczekiwane %d)\n", UART1_TX,
                (unsigned)GPIO.func_out_sel_cfg[UART1_TX].func_sel, PT_SIG_B_TO_A);
  Serial.printf("GPIO%d (B TX) out_sel=%u (oczekiwane %d)\n", UART2_TX,
                (unsigned)GPIO.func_out_sel_cfg[UART2_TX].func_sel, PT_SIG_A_TO_B);
  // Wejścia: z którego pinu czytany jest sygnał
  Serial.printf("sig%d in_sel=GPIO%u (oczekiwane %d)\n", PT_SIG_A_TO_B,
                (unsigned)GPIO.func_in_sel_cfg[PT_SIG_A_TO_B].func_sel, UART1_RX);
  Serial.printf("sig%d in_sel=GPIO%u (oczekiwane %d)\n", PT_SIG_B_TO_A,
                (unsigned)GPIO.func_in_sel_cfg[PT_SIG_B_TO_A].func_sel, UART2_RX);
  // Podsłuch UART: czy RX UART1/UART2 jest podpięty do właściwych pinów
  uint32_t u1 = GPIO.func_in_sel_cfg[U1RXD_IN_IDX].func_sel;
  uint32_t u2 = GPIO.func_in_sel_cfg[U2RXD_IN_IDX].func_sel;
  Serial.printf("UART1 RX (port A) <- GPIO%u %s\n", (unsigned)u1, u1 == UART1_RX ? "OK" : "BLAD! port A nie odbiera");
  Serial.printf("UART2 RX (port B) <- GPIO%u %s\n", (unsigned)u2, u2 == UART2_RX ? "OK" : "BLAD! port B nie odbiera");
  Serial.printf("Poziomy teraz: A_RX=%d B_RX=%d A_TX=%d B_TX=%d\n",
                gpio_ll_get_level(&GPIO, UART1_RX), gpio_ll_get_level(&GPIO, UART2_RX),
                gpio_ll_get_level(&GPIO, UART1_TX), gpio_ll_get_level(&GPIO, UART2_TX));
  Serial.println("========================");
}

void passthrough_tx_take(int port) {
  if (port == 0) esp_rom_gpio_connect_out_signal(UART1_TX, U1TXD_OUT_IDX, false, false);
  else           esp_rom_gpio_connect_out_signal(UART2_TX, U2TXD_OUT_IDX, false, false);
}

void passthrough_tx_release(int port) {
  if (!(ptWanted && !ptPaused)) return;   // mostek wyłączony – pin zostaje przy UART
  if (port == 0) routeOut(UART1_TX, PT_SIG_B_TO_A);
  else           routeOut(UART2_TX, PT_SIG_A_TO_B);
}
