#pragma once
#include <stdint.h>

// Opis ramki CMUX / PPP (false = nierozpoznana). out: krótki tekst.
bool proto_describe(const uint8_t* data, int len, char* out, int outLen);
// Zamiana zapisu logu ("<F9><0B>AT<CR>") na bajty. Zwraca liczbę bajtów.
int  proto_unescape(const char* s, uint8_t* out, int max);
