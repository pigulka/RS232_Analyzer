#include "rec_log.h"
#include "web_server.h"
#include "passthrough.h"

extern int currentBaud;

String logFiles[MAX_LOG_FILES] = {
  "/sniffer_log1.txt",
  "/sniffer_log2.txt",
  "/sniffer_log3.txt",
  "/sniffer_log4.txt",
  "/sniffer_log5.txt"
};

int currentLogIndex = 0;

static const char* LOG_IDX_FILE = "/log_idx.txt";
static File      recFile;
static uint32_t  maxFileSize   = 64 * 1024;
static uint32_t  lastFlushMs   = 0;
static uint32_t  sessionStartMs = 0;
static uint32_t  sessionBytes  = 0;
static uint32_t  markerCount   = 0;

// czas sesji liczony z czasów bajtów (micros, z obsługą przepełnienia)
static uint32_t  lastUs  = 0;
static uint64_t  accUs   = 0;
static bool      timeInit = false;

struct PendingLine {
  char     txt[RECLOG_LINE_CHARS + 8];
  int      len;
  uint64_t startUs;     // czas sesji pierwszego bajtu linii
  uint64_t lastByteUs;  // czas sesji ostatniego bajtu
  uint32_t lastWallMs;  // millis() dopisania ostatniego bajtu
};
static PendingLine pl[2];

// Podgląd na żywo (Wi-Fi): ostatnie linie w RAM, niezależnie od REC
static const int LIVE_N = 96;
static const int LIVE_W = RECLOG_PREFIX_LEN + RECLOG_LINE_CHARS + 4;
static char (*liveTxt)[LIVE_W] = nullptr;      // na stercie (DRAM statyczny jest pełny)
static uint32_t  liveSeq = 0;           // numer ostatnio dodanej linii

static void livePush(const char* line) {
  liveSeq++;
  if (!liveTxt) liveTxt = (char (*)[LIVE_W])calloc(LIVE_N, LIVE_W);
  if (!liveTxt) return;
  char* d = liveTxt[liveSeq % LIVE_N];
  strncpy(d, line, LIVE_W - 1);
  d[LIVE_W - 1] = 0;
  size_t n = strlen(d);
  if (n && d[n - 1] == '\n') d[n - 1] = 0;
}

uint32_t reclog_live_seq() { return liveSeq; }

// dopisuje do out linie o numerach > since (max ~LIVE_N), zwraca ostatni numer
uint32_t reclog_live_get(uint32_t since, String& out) {
  uint32_t from = since + 1;
  if (liveSeq >= (uint32_t)LIVE_N && from < liveSeq - LIVE_N + 1) from = liveSeq - LIVE_N + 1;
  if (!liveTxt) return liveSeq;
  for (uint32_t i = from; i <= liveSeq; i++) { out += liveTxt[i % LIVE_N]; out += '\n'; }
  return liveSeq;
}

// ---------------------------------------------------------------------
static void saveIndex() {
  File f = SPIFFS.open(LOG_IDX_FILE, FILE_WRITE);
  if (f) { f.print(currentLogIndex); f.close(); }
}

uint32_t reclog_file_size(int idx) {
  if (idx < 0 || idx >= MAX_LOG_FILES) return 0;
  if (isRecording && idx == currentLogIndex && recFile) return recFile.size();
  if (!SPIFFS.exists(logFiles[idx])) return 0;
  File f = SPIFFS.open(logFiles[idx], FILE_READ);
  if (!f) return 0;
  uint32_t s = f.size();
  f.close();
  return s;
}

uint32_t reclog_max_size()       { return maxFileSize; }
uint32_t reclog_session_bytes()  { return sessionBytes; }
uint32_t reclog_session_ms()     { return isRecording ? millis() - sessionStartMs : 0; }

void reclog_init() {
  // Limit pliku: 70% flasha na 5 plików, 32..128 kB
  uint32_t total = SPIFFS.totalBytes();
  uint32_t per = (total / 100 * 70) / MAX_LOG_FILES;
  if (per < 32 * 1024)  per = 32 * 1024;
  if (per > 128 * 1024) per = 128 * 1024;   // indeks podglądu: max ~28 kB RAM
  maxFileSize = per & ~1023u;

  currentLogIndex = 0;
  if (SPIFFS.exists(LOG_IDX_FILE)) {
    File f = SPIFFS.open(LOG_IDX_FILE, FILE_READ);
    int idx = f.parseInt();
    f.close();
    if (idx >= 0 && idx < MAX_LOG_FILES) currentLogIndex = idx;
  }
  Serial.printf("[LOG] SPIFFS %u/%u B used, file limit %u B, active LOG%d\n",
                (unsigned)SPIFFS.usedBytes(), (unsigned)total,
                (unsigned)maxFileSize, currentLogIndex + 1);
}

// ---------------------------------------------------------------------
static void fmtTime(char* out, size_t n, uint64_t us) {
  uint32_t ms = (uint32_t)(us / 1000ULL);
  snprintf(out, n, "T+%06lu.%03lu", (unsigned long)(ms / 1000), (unsigned long)(ms % 1000));
}

static bool writeRaw(const char* s) {
  if (!recFile) return false;
  size_t n = strlen(s);
  if (recFile.write((const uint8_t*)s, n) != n) {
    // pełny flash – zatrzymaj nagrywanie zamiast gubić dane po cichu
    Serial.println("[LOG] write failed (flash full?) - REC stopped");
    recFile.close();
    isRecording = false;
    return false;
  }
  return true;
}

static void writeHeader(const char* what, int fromIdx) {
  char b[120];
  writeRaw("\n");
  char ck[24];
  if (clock_fmt(ck, sizeof(ck))) { snprintf(b, sizeof(b), "# DATA %s\n", ck); writeRaw(b); }
  if (fromIdx >= 0)
    snprintf(b, sizeof(b), "# %s  LOG%d (cd. z LOG%d)  %d 8N1  MOST %s\n",
             what, currentLogIndex + 1, fromIdx + 1, currentBaud,
             passthrough_enabled() ? "ON" : "OFF");
  else
    snprintf(b, sizeof(b), "# %s  LOG%d  %d 8N1  MOST %s\n",
             what, currentLogIndex + 1, currentBaud,
             passthrough_enabled() ? "ON" : "OFF");
  writeRaw(b);
}

static bool openCurrent() {
  recFile = SPIFFS.open(logFiles[currentLogIndex], FILE_APPEND);
  if (!recFile) {
    Serial.printf("[LOG] cannot open %s\n", logFiles[currentLogIndex].c_str());
    return false;
  }
  saveIndex();
  return true;
}

// następny plik (najstarszy) – czyszczony
static void advance() {
  currentLogIndex = (currentLogIndex + 1) % MAX_LOG_FILES;
  SPIFFS.remove(logFiles[currentLogIndex]);
  saveIndex();
}

static void rotateIfNeeded() {
  if (!recFile || recFile.size() < maxFileSize) return;
  int from = currentLogIndex;
  char b[48];
  snprintf(b, sizeof(b), "# CONTINUED IN LOG%d\n", (from + 1) % MAX_LOG_FILES + 1);
  writeRaw(b);
  recFile.close();
  advance();
  if (!openCurrent()) { isRecording = false; return; }
  writeHeader("SESSION CONTINUED", from);
}

static void flushLine(int p) {
  PendingLine& L = pl[p];
  if (L.len == 0) return;
  L.txt[L.len] = 0;
  char t[20];
  fmtTime(t, sizeof(t), L.startUs);
  char line[RECLOG_PREFIX_LEN + RECLOG_LINE_CHARS + 16];
  snprintf(line, sizeof(line), "%s %c> %s\n", t, p ? 'B' : 'A', L.txt);
  L.len = 0;
  livePush(line);
  if (!isRecording) return;
  rotateIfNeeded();
  if (isRecording) writeRaw(line);
}

// ---------------------------------------------------------------------
bool reclog_start() {
  if (isRecording) return true;

  // bieżący plik pełny -> następny
  if (reclog_file_size(currentLogIndex) >= maxFileSize) advance();
  if (!openCurrent()) return false;

  isRecording   = true;
  sessionStartMs = millis();
  sessionBytes  = 0;
  markerCount   = 0;
  timeInit      = false;
  accUs         = 0;
  pl[0].len = pl[1].len = 0;
  lastFlushMs   = millis();

  writeHeader("SESSION START", -1);
  recFile.flush();
  Serial.printf("[LOG] REC -> %s\n", logFiles[currentLogIndex].c_str());
  return isRecording;
}

void reclog_stop(const char* reason) {
  if (!isRecording && !recFile) return;
  flushLine(0);
  flushLine(1);
  if (recFile) {
    char t[20], b[96];
    fmtTime(t, sizeof(t), accUs);
    char c[24]; clock_fmt(c, sizeof(c));
    snprintf(b, sizeof(b), "# SESSION STOP  %s  %lu B  (%s)%s%s\n", t,
             (unsigned long)sessionBytes, reason ? reason : "STOP", c[0] ? "  " : "", c);
    writeRaw(b);
    recFile.close();
  }
  isRecording = false;
  Serial.printf("[LOG] REC stopped (%s)\n", reason ? reason : "STOP");
}

static inline int escLen(uint8_t b) {
  if (b >= 32 && b <= 126 && b != '<') return 1;
  if (b == '\r' || b == '\n') return 4;            // <CR> <LF>
  if (b == '\t') return 5;                         // <TAB>
  if (b == 0x1B) return 5;                         // <ESC>
  return 4;                                        // <XX>
}

static inline void escPut(PendingLine& L, uint8_t b) {
  char* d = &L.txt[L.len];
  if (b >= 32 && b <= 126 && b != '<') { d[0] = (char)b; L.len += 1; return; }
  if (b == '\r') { memcpy(d, "<CR>", 4);  L.len += 4; return; }
  if (b == '\n') { memcpy(d, "<LF>", 4);  L.len += 4; return; }
  if (b == '\t') { memcpy(d, "<TAB>", 5); L.len += 5; return; }
  if (b == 0x1B) { memcpy(d, "<ESC>", 5); L.len += 5; return; }
  static const char hx[] = "0123456789ABCDEF";
  d[0] = '<'; d[1] = hx[b >> 4]; d[2] = hx[b & 15]; d[3] = '>';
  L.len += 4;
}

void reclog_byte(uint8_t port, uint8_t b, uint32_t t_us) {
  // linie składane zawsze (podgląd Wi-Fi); do pliku tylko przy REC
  port &= 1;

  if (!timeInit) { lastUs = t_us; timeInit = true; }
  int32_t d = (int32_t)(t_us - lastUs);
  if (d > 0) { accUs += (uint32_t)d; lastUs = t_us; }

  PendingLine& L = pl[port];
  // przerwa w transmisji: ~30 znaków, min. 20 ms
  uint64_t gapUs = (uint64_t)300000000ULL / (uint32_t)max(currentBaud, 300);
  if (gapUs < 20000) gapUs = 20000;

  // Zmiana kierunku: zamknij linię drugiego portu TYLKO, gdy ten port już
  // skończył nadawać (cisza >= 2 znaki). Przy pełnym dupleksie (A i B nadają
  // jednocześnie) obie linie rosną niezależnie i nie rozpadają się na bajty.
  {
    PendingLine& O = pl[port ^ 1];
    uint64_t charUs = 10000000ULL / (uint32_t)max(currentBaud, 300);
    if (O.len && accUs - O.lastByteUs >= 2 * charUs) flushLine(port ^ 1);
  }
  if (L.len && accUs - L.lastByteUs > gapUs) flushLine(port);
  if (L.len + escLen(b) > RECLOG_LINE_CHARS) flushLine(port);

  if (L.len == 0) L.startUs = accUs;
  escPut(L, b);
  L.lastByteUs = accUs;
  L.lastWallMs = millis();
  if (isRecording) sessionBytes++;

  if (b == '\n') flushLine(port);
}

void reclog_marker() {
  if (!isRecording) return;
  flushLine(0);
  flushLine(1);
  char t[20], b[64];
  fmtTime(t, sizeof(t), accUs);
  snprintf(b, sizeof(b), "! MARKER %lu  %s\n", (unsigned long)++markerCount, t);
  writeRaw(b);
}

void reclog_flush() {
  if (recFile) recFile.flush();
  lastFlushMs = millis();
}

void reclog_service() {
  uint32_t now = millis();
  // linia "wisi" (brak dalszych bajtów) – zapisz ją
  for (int p = 0; p < 2; p++)
    if (pl[p].len && now - pl[p].lastWallMs > 500) flushLine(p);
  if (isRecording && now - lastFlushMs > 1000) reclog_flush();
}

bool reclog_delete(int idx) {
  if (idx < 0 || idx >= MAX_LOG_FILES) return false;
  if (isRecording && idx == currentLogIndex) reclog_stop("DELETED");
  return SPIFFS.remove(logFiles[idx]);
}

void reclog_print_list() {
  Serial.println("=== LOG FILES ===");
  for (int i = 0; i < MAX_LOG_FILES; i++) {
    Serial.printf("LOG%d %-18s %7lu B%s\n", i + 1, logFiles[i].c_str(),
                  (unsigned long)reclog_file_size(i),
                  (isRecording && i == currentLogIndex) ? "  (REC)" : "");
  }
  Serial.printf("SPIFFS: %u / %u B, limit pliku %u B\n",
                (unsigned)SPIFFS.usedBytes(), (unsigned)SPIFFS.totalBytes(),
                (unsigned)maxFileSize);
}

void reclog_dump_serial(int idx) {
  if (idx < 0 || idx >= MAX_LOG_FILES) return;
  if (isRecording && idx == currentLogIndex) reclog_flush();
  File f = SPIFFS.open(logFiles[idx], FILE_READ);
  if (!f) { Serial.printf("=== LOG%d: brak pliku ===\n", idx + 1); return; }
  Serial.printf("\n=== BEGIN LOG%d (%lu B) ===\n", idx + 1, (unsigned long)f.size());
  uint8_t buf[256];
  while (f.available()) {
    int n = f.read(buf, sizeof(buf));
    if (n <= 0) break;
    Serial.write(buf, n);
    reclog_service();     // nagrywanie nie może stać podczas wysyłki
  }
  f.close();
  Serial.printf("\n=== END LOG%d ===\n", idx + 1);
}

bool reclog_select(int idx) {
  if (isRecording || idx < 0 || idx >= MAX_LOG_FILES) return false;
  currentLogIndex = idx;
  saveIndex();
  return true;
}
