#pragma once
#include <Arduino.h>

// ==========================================================
// UKŁAD "A" (przyrząd pomiarowy) – 480 x 320
//   [status 0..22]
//   lewe menu x 2..82 | panele x 88..400 | prawy bezel x 404..480
// ==========================================================
static const int UI_TOPBAR_H = 0;
static const int UI_STATUS_H = 22;
static const int UI_STATUS_Y = 0;

// Lewy panel menu – 7 klawiszy 80 x 38, odstęp 3
static const int LEFT_MENU_X  = 2;
static const int LEFT_MENU_Y0 = 26;
static const int LEFT_MENU_W  = 80;
static const int LEFT_MENU_H  = 38;
static const int LEFT_MENU_SP = 3;

// Panele danych A/B (z 16 px nagłówkiem)
static const int PANEL_X     = 88;
static const int PANEL_W     = 312;
static const int PANEL_H     = 140;
static const int PANEL_A_Y   = 26;
static const int PANEL_B_Y   = 172;
static const int PANEL_HDR_H = 16;
static const int PANEL_TEXT_OFF_X = 4;
static const int PANEL_TEXT_OFF_Y = 4;
static const int PANEL_TEXT_H     = PANEL_H - PANEL_HDR_H - 2;

// Prawy bezel – kolumna klawiszy funkcyjnych
static const int BEZEL_X  = 404;
static const int BEZEL_W  = 76;
static const int BEZEL_Y0 = 26;
static const int BEZEL_SP = 3;

//oblicz ilość kratek  PANEL_H = 122 px  
//                     SNIFFER_LINE_HEIGHT = 10 px
//122 / 10 = 12,2 → realnie 12 linii




// **********************************************
// GLOBALNE USTAWIENIA TEKSTU W PANELACH SNIFFERA
// **********************************************

// wysokość jednej linii tekstu (px)
// font=1 ≈ 16 px, font=2 ≈ 20 px, font=4 ≈ 26 px
inline int SNIFFER_LINE_HEIGHT = 10;   // wspólna dla całego programu

// maksymalna liczba linii w panelu
inline int SNIFFER_MAX_LINES = 12;   // JEDNA zmienna dla całego programu (C++17 inline)   // obliczane dynamicznie przy starcie

// Rozmiar ekranu w poziomie (setRotation(1)). NIE używamy TFT_WIDTH/TFT_HEIGHT
// z TFT_eSPI – tam to wymiary w pionie (np. ST7796: 320 x 480).
#define SCREEN_W 480
#define SCREEN_H 320
#define BYTES_PER_ASCII 1 // 1 znak

// Każdy bajt HEX zajmuje 3 znaki (np. "FF "), więc dzielimy szerokość panelu przez 3*średnia_szerokość_znaku
#define BYTES_PER_HEX 3

// Załóżmy, że dla fontu 1 każdy znak ma ok. 6 px szerokości
#define CHAR_PIXEL_WIDTH 6

// Oblicz, ile bajtów HEX zmieści się w szerokości 460 px
#define MAX_HEX_BYTES_PER_LINE ((PANEL_W - 8) / (CHAR_PIXEL_WIDTH * BYTES_PER_HEX))

// Całkowita długość linii (w znakach)
#define MAX_LINE_LEN (MAX_HEX_BYTES_PER_LINE * BYTES_PER_HEX)


