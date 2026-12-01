// =====================================================================
//  RS232 AUTO BAUD – prawdziwy pomiar prędkości na liniach RX A i B
// ---------------------------------------------------------------------
//  Przerwanie na KAŻDYM zboczu GPIO27 (A RX) i GPIO32 (B RX) zapisuje
//  szerokości impulsów w cyklach CPU (240 MHz -> rozdzielczość ~4 ns).
//  Czas bitu = najkrótszy powtarzalny impuls (min. 3 podobne), potem
//  dopasowanie do najbliższej standardowej prędkości.
//
//  UWAGA: przerwanie ustawiamy przez IDF (gpio_isr_handler_add), a NIE
//  przez attachInterrupt()/pinMode() – te w rdzeniu 3.x odpinają pin od
//  UART (menedżer pinów) i port przestałby odbierać.
//
//  Zakres: 300 .. 115200 bodów (wyżej opóźnienie przerwań jest zbyt
//  duże względem czasu bitu, wynik byłby niepewny).
// =====================================================================
#include "rs232_auto_detect.h"
#include "sniffer_data.h"          // UART1_RX, UART2_RX
#include "driver/gpio.h"
#include "esp_cpu.h"

#define AD_MAX_W        256         // szerokości zapamiętane na port
#define AD_MIN_EDGES    40          // tyle zboczy wystarczy do decyzji
#define AD_TIMEOUT_MS   3000        // maks. czas nasłuchu
#define AD_MIN_US       3.0f        // krótsze impulsy = zakłócenia

static AutoDetectState state = AUTO_IDLE;
static AutoDetectPortResult resultA;
static AutoDetectPortResult resultB;
static unsigned long startTime = 0;

struct EdgeLog {
  volatile uint32_t lastCycles;
  volatile bool     haveLast;
  volatile uint16_t count;          // ile szerokości zapisano
  volatile uint32_t edges;          // ile zboczy łącznie
  uint32_t          w[AD_MAX_W];    // szerokości impulsów w cyklach CPU
};
static EdgeLog logA, logB;
static bool isrInstalled = false;

static const uint32_t STD_BAUDS[] = {
  300, 600, 1200, 2400, 4800, 9600, 14400, 19200,
  28800, 38400, 57600, 76800, 115200
};

// ---------------------------------------------------------------------
// ISR – tylko zapis czasu, nic więcej
// ---------------------------------------------------------------------
static void IRAM_ATTR edgeIsr(void* arg) {
  EdgeLog* L = (EdgeLog*)arg;
  uint32_t now = esp_cpu_get_cycle_count();
  if (L->haveLast) {
    uint16_t c = L->count;
    if (c < AD_MAX_W) { L->w[c] = now - L->lastCycles; L->count = c + 1; }
  }
  L->lastCycles = now;
  L->haveLast = true;
  L->edges = L->edges + 1;
}

static void armPin(int pin, EdgeLog* L) {
  L->haveLast = false;
  L->count = 0;
  L->edges = 0;
  gpio_set_intr_type((gpio_num_t)pin, GPIO_INTR_ANYEDGE);
  gpio_isr_handler_add((gpio_num_t)pin, edgeIsr, L);
  gpio_intr_enable((gpio_num_t)pin);
}

static void disarmPin(int pin) {
  gpio_intr_disable((gpio_num_t)pin);
  gpio_isr_handler_remove((gpio_num_t)pin);
  gpio_set_intr_type((gpio_num_t)pin, GPIO_INTR_DISABLE);
}

static void disarmAll() {
  disarmPin(UART1_RX);
  disarmPin(UART2_RX);
}

// ---------------------------------------------------------------------
// Analiza szerokości impulsów jednego portu
// ---------------------------------------------------------------------
static AutoDetectPortResult analyze(EdgeLog& L) {
  AutoDetectPortResult r;
  int n = L.count;
  if (n < 8) return r;

  const float cyclesPerUs = (float)getCpuFrequencyMhz();
  static float us[AD_MAX_W];
  int m = 0;
  for (int i = 0; i < n; i++) {
    float v = L.w[i] / cyclesPerUs;
    if (v >= AD_MIN_US && v < 40000.0f) us[m++] = v;   // < 40 ms (poniżej 300 bd to przerwa)
  }
  if (m < 8) return r;

  // sortowanie (n <= 256)
  for (int i = 1; i < m; i++) {
    float k = us[i]; int j = i - 1;
    while (j >= 0 && us[j] > k) { us[j + 1] = us[j]; j--; }
    us[j + 1] = k;
  }

  // Najkrótszy POWTARZALNY impuls: min. 3 szerokości w oknie +30% od najkrótszej
  float T = 0;
  for (int i = 0; i < m && T == 0; i++) {
    int cnt = 0; float sum = 0;
    for (int k = i; k < m && us[k] <= us[i] * 1.30f; k++) { cnt++; sum += us[k]; }
    if (cnt >= 3) T = sum / cnt;
  }
  if (T <= 0) return r;

  // Dopasowanie do standardowej prędkości
  float measured = 1000000.0f / T;
  uint32_t best = 0; float bestErr = 1e9;
  for (uint32_t b : STD_BAUDS) {
    float err = fabsf(measured - b) / b;
    if (err < bestErr) { bestErr = err; best = b; }
  }
  if (bestErr > 0.15f) return r;

  // Pewność: jaka część impulsów to całkowite wielokrotności bitu
  float bitUs = 1000000.0f / best;
  int good = 0;
  for (int i = 0; i < m; i++) {
    float k = us[i] / bitUs;
    float frac = fabsf(k - roundf(k));
    if (roundf(k) >= 1 && frac < 0.25f) good++;
  }
  r.confidence = (float)good / m;
  if (r.confidence < 0.6f) return r;

  r.valid = true;
  r.baud = best;
  r.dataBits = 8;
  return r;
}

// --------------------------------------------------
// START AUTO
// --------------------------------------------------
bool rs232_auto_start() {
  if (state != AUTO_IDLE) return false;

  if (!isrInstalled) {
    esp_err_t e = gpio_install_isr_service(0);
    isrInstalled = (e == ESP_OK || e == ESP_ERR_INVALID_STATE);  // już zainstalowany = OK
  }

  resultA = {};
  resultB = {};
  armPin(UART1_RX, &logA);
  armPin(UART2_RX, &logB);
  startTime = millis();
  state = AUTO_LISTENING;
  Serial.println("[AUTO] Listening on A (GPIO27) and B (GPIO32)...");
  return true;
}

// --------------------------------------------------
// CANCEL AUTO
// --------------------------------------------------
void rs232_auto_cancel() {
  if (state == AUTO_LISTENING) disarmAll();
  state = AUTO_IDLE;
}

AutoDetectState rs232_auto_state() {
  return state;
}

RS232AutoResult rs232_auto_result() {
  return resultA;
}

AutoDetectPortResult rs232_auto_resultA() {
  return resultA;
}

AutoDetectPortResult rs232_auto_resultB() {
  return resultB;
}

AutoDetectDualResult rs232_auto_dual_result() {
  AutoDetectDualResult d;
  d.baudA = resultA.valid ? resultA.baud : 0;
  d.baudB = resultB.valid ? resultB.baud : 0;
  if (resultA.valid && resultB.valid) {
    d.ok = (resultA.baud == resultB.baud);
    d.mismatch = !d.ok;
  } else if (resultA.valid || resultB.valid) {
    d.partial = true;
  }
  return d;
}

// --------------------------------------------------
// PĘTLA (wywoływana z loop)
// --------------------------------------------------
void rs232_auto_process() {
  if (state != AUTO_LISTENING) return;

  bool enoughA = logA.count >= AD_MIN_EDGES;
  bool enoughB = logB.count >= AD_MIN_EDGES;
  bool timeout = millis() - startTime > AD_TIMEOUT_MS;

  // Czekamy na oba porty; po 1 s wystarczy jeden (druga strona może milczeć)
  bool done = (enoughA && enoughB) ||
              ((enoughA || enoughB) && millis() - startTime > 1000) ||
              timeout;
  if (!done) return;

  disarmAll();
  resultA = analyze(logA);
  resultB = analyze(logB);

  Serial.printf("[AUTO] A: edges=%lu baud=%lu conf=%.2f | B: edges=%lu baud=%lu conf=%.2f\n",
                (unsigned long)logA.edges, (unsigned long)resultA.baud, resultA.confidence,
                (unsigned long)logB.edges, (unsigned long)resultB.baud, resultB.confidence);

  state = (resultA.valid || resultB.valid) ? AUTO_DETECTED : AUTO_TIMEOUT;
}
