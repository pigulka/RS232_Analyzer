// =====================================================================
//  DEKODER PROTOKOŁÓW: CMUX (GSM 07.10), PPP (LCP/IPCP/IP/PAP/CHAP), AT
//  Wejście: surowe bajty jednej ramki/linii. Wyjście: krótki opis po polsku.
// =====================================================================
#include "proto_decode.h"
#include <string.h>
#include <stdio.h>

static const char* pppCode(uint8_t c) {
  switch (c) {
    case 1: return "Conf-Req";  case 2: return "Conf-Ack";  case 3: return "Conf-Nak";
    case 4: return "Conf-Rej";  case 5: return "Term-Req";  case 6: return "Term-Ack";
    case 7: return "Code-Rej";  case 9: return "Echo-Req";  case 10: return "Echo-Rep";
    default: return "kod?";
  }
}

// PPP w ramce HDLC (7E ... 7E, escape 7D)
static bool decodePPP(const uint8_t* d, int n, char* out, int on) {
  uint8_t u[48];
  int k = 0;
  for (int i = 0; i < n && k < (int)sizeof(u); i++) {
    if (d[i] == 0x7E) { if (k) break; else continue; }
    if (d[i] == 0x7D && i + 1 < n) { u[k++] = d[++i] ^ 0x20; continue; }
    u[k++] = d[i];
  }
  int p = 0;
  if (k >= 2 && u[0] == 0xFF && u[1] == 0x03) p = 2;          // adres/sterowanie
  if (k - p < 2) return false;
  uint16_t proto;
  if (u[p] & 1) { proto = u[p]; p += 1; }                      // kompresja pola protokołu
  else { proto = (u[p] << 8) | u[p + 1]; p += 2; }
  const char* pn = nullptr;
  switch (proto) {
    case 0xC021: pn = "LCP";  break;
    case 0x8021: pn = "IPCP"; break;
    case 0xC023: pn = "PAP";  break;
    case 0xC223: pn = "CHAP"; break;
    case 0x80FD: pn = "CCP";  break;
    case 0x0021: snprintf(out, on, "PPP IP pakiet"); return true;
    default: snprintf(out, on, "PPP proto %04X", proto); return true;
  }
  if (k - p < 2) { snprintf(out, on, "PPP %s", pn); return true; }
  const uint8_t code = u[p], id = u[p + 1];
  int w = snprintf(out, on, "PPP %s %s id%02X", pn, pppCode(code), id);
  // IPCP: opcja 3 = adres IP
  if (proto == 0x8021 && code <= 4) {
    int q = p + 4;
    while (q + 1 < k && w < on) {
      uint8_t t = u[q], l = u[q + 1];
      if (l < 2) break;
      if (t == 3 && l == 6 && q + 5 < k)
        w += snprintf(out + w, on - w, " IP %u.%u.%u.%u", u[q + 2], u[q + 3], u[q + 4], u[q + 5]);
      q += l;
    }
  }
  if (proto == 0xC021 && code == 5) snprintf(out + w, on - w, " (ZERWANIE)");
  return true;
}

static const char* dlci0Msg(uint8_t t, bool& cmd) {
  cmd = t & 2;
  switch (t >> 2) {
    case 0x38: return "MSC";
    case 0x08: return "TEST";
    case 0x20: return "PN";
    case 0x30: return "CLD";
    case 0x28: return "FCon";
    case 0x18: return "FCoff";
    case 0x10: return "PSC";
    case 0x04: return "NSC";
    default:   return "ster.";
  }
}

// tekst z bajtów: drukowalne, CR/LF pominięte
static void textOf(const uint8_t* d, int n, char* out, int on) {
  int k = 0;
  for (int i = 0; i < n && k < on - 1; i++) {
    uint8_t c = d[i];
    if (c == '\r' || c == '\n') { if (k && out[k - 1] != ' ') out[k++] = ' '; continue; }
    out[k++] = (c >= 32 && c <= 126) ? (char)c : '.';
  }
  while (k && out[k - 1] == ' ') k--;
  out[k] = 0;
}

static bool decodeCMUX(const uint8_t* d, int n, char* out, int on) {
  int i = 0;
  while (i < n && d[i] == 0xF9) i++;
  if (i == 0 || n - i < 3) return false;
  const uint8_t addr = d[i], ctrl = d[i + 1];
  if (!(addr & 1)) return false;
  const int dlci = addr >> 2;
  const bool cr = addr & 2;
  int len, h = i + 2;
  if (d[h] & 1) { len = d[h] >> 1; h += 1; }
  else { if (h + 1 >= n) return false; len = (d[h] >> 1) | (d[h + 1] << 7); h += 2; }
  const uint8_t c = ctrl & ~0x10;
  const char* fn;
  switch (c) {
    case 0x2F: fn = "SABM"; break;
    case 0x63: fn = "UA";   break;
    case 0x0F: fn = "DM";   break;
    case 0x43: fn = "DISC"; break;
    case 0xEF: fn = "UIH";  break;
    case 0x03: fn = "UI";   break;
    default:   fn = "?";    break;
  }
  int w = snprintf(out, on, "CMUX D%d %s", dlci, fn);
  if (c != 0xEF && c != 0x03) {
    if (c == 0x2F) snprintf(out + w, on - w, " (otwarcie)");
    else if (c == 0x43) snprintf(out + w, on - w, " (zamkniecie)");
    else if (c == 0x63) snprintf(out + w, on - w, " (potwierdz.)");
    else if (c == 0x0F) snprintf(out + w, on - w, " (odmowa)");
    return true;
  }
  const uint8_t* info = d + h;
  int il = n - h;
  if (il > len) il = len;
  if (il <= 0) return true;
  if (dlci == 0) {
    bool cmd;
    const char* m = dlci0Msg(info[0], cmd);
    snprintf(out + w, on - w, " %s %s", m, cmd ? "kom." : "odp.");
    return true;
  }
  if (info[0] == 0x7E) {
    char pp[64];
    if (decodePPP(info, il, pp, sizeof(pp))) { snprintf(out + w, on - w, " %s", pp); return true; }
  }
  char t[48];
  textOf(info, il, t, sizeof(t));
  snprintf(out + w, on - w, " %s %s", cr ? ">" : "<", t);
  (void)cr;
  return true;
}

bool proto_describe(const uint8_t* d, int n, char* out, int on) {
  out[0] = 0;
  if (n <= 0) return false;
  if (d[0] == 0xF9) return decodeCMUX(d, n, out, on);
  if (d[0] == 0x7E) return decodePPP(d, n, out, on);
  return false;
}

// "<F9><0B>..." -> bajty
int proto_unescape(const char* s, uint8_t* out, int max) {
  int k = 0;
  while (*s && k < max) {
    if (*s == '<') {
      const char* e = strchr(s, '>');
      if (e && e - s <= 5) {
        int l = e - s - 1;
        if (l == 2 && !strncmp(s + 1, "CR", 2)) out[k++] = '\r';
        else if (l == 2 && !strncmp(s + 1, "LF", 2)) out[k++] = '\n';
        else if (l == 3 && !strncmp(s + 1, "TAB", 3)) out[k++] = '\t';
        else if (l == 3 && !strncmp(s + 1, "ESC", 3)) out[k++] = 0x1B;
        else if (l == 2) {
          unsigned v;
          if (sscanf(s + 1, "%2x", &v) == 1) out[k++] = (uint8_t)v;
        }
        s = e + 1;
        continue;
      }
    }
    out[k++] = (uint8_t)*s++;
  }
  return k;
}
