#pragma once
#include <Arduino.h>
#include <FS.h>
#include <SPIFFS.h>

// =====================================================================
//  REC – zapis ruchu RS232 do plików na SPIFFS (5 plików, rotacja)
// ---------------------------------------------------------------------
//  Zapis jest NIEZALEŻNY od ekranu i trybu wyświetlania (ASCII/HEX):
//  trafiają tu surowe bajty z capture.cpp razem z czasem odbioru.
//  Format jest bezstratny (każdy bajt da się odtworzyć):
//
//    T+000012.345 A> AT+CGCLI?<CR><LF>
//    T+000012.391 B> +CGCLI: 1<CR><LF>
//    # SESSION START  LOG2  9600 8N1  MOST ON
//    ! MARKER 1  T+000020.004
//
//  - czas względem startu sesji (ms), A> = dane z portu A (do B), B> odwrotnie,
//  - znaki drukowalne wprost, reszta jako <CR> <LF> <TAB> <ESC> <XX>,
//  - nowa linia w pliku: po <LF>, po przerwie w transmisji, przy zmianie
//    kierunku albo gdy linia osiągnie RECLOG_LINE_CHARS znaków.
// =====================================================================

#define MAX_LOG_FILES      5
#define RECLOG_LINE_CHARS  38      // tyle znaków danych mieści wiersz podglądu
#define RECLOG_PREFIX_LEN  16      // "T+000012.345 A> "

extern String logFiles[MAX_LOG_FILES];
extern int    currentLogIndex;     // plik, do którego nagrywamy
extern bool   isRecording;

void     reclog_init();                        // po SPIFFS.begin(): indeks, limit rozmiaru
bool     reclog_start();                       // REC
void     reclog_stop(const char* reason);      // STOP (dopisuje stopkę, zamyka plik)
void     reclog_byte(uint8_t port, uint8_t b, uint32_t t_us);
void     reclog_marker();                      // znacznik użytkownika
void     reclog_service();                     // wywoływać często: przerwy, flush, rotacja
void     reclog_flush();                       // zapis bufora na flash (np. przed odczytem)

uint32_t reclog_file_size(int idx);            // rozmiar pliku (0 = brak)
uint32_t reclog_max_size();                    // limit jednego pliku
uint32_t reclog_session_bytes();               // bajtów zapisanych w bieżącej sesji
uint32_t reclog_session_ms();                  // czas trwania sesji
bool     reclog_delete(int idx);               // kasuje plik (zatrzymuje REC, jeśli to ten)
void     reclog_dump_serial(int idx);          // wysyła plik przez USB (Serial)
void     reclog_print_list();                  // lista plików na USB
bool     reclog_select(int idx);
uint32_t reclog_live_seq();
uint32_t reclog_live_get(uint32_t since, String& out);   // podgląd na żywo (Wi-Fi)
