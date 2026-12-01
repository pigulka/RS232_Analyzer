#ifndef UI_PRODRAW_H
#define UI_PRODRAW_H

#include <TFT_eSPI.h>
#include "app_screens.h"
#include "UI_ProTheme.h"

// Deklaracje dla ekranu analizatora ramek
void drawFrameScreen();
void handleFrameScreenTouch(int tx, int ty);
void handleFrameGridTouch(int relX, int relY);
void handleFrameSoftkeys(int key);
void frame_loop();
void captureRS232Frames();
void loadExampleFrames();
// Deklaracje dla ekranu analizatora ramek
void frame_handleTouch(int x, int y);
void frame_handleTouchWithGesture(int x, int y, bool touchStarted);
// Jeśli chcesz używać gestów, dodaj też:
void frame_handleGesture(int startX, int startY, int endX, int endY, unsigned long duration);

// DODAJ TE DEKLARACJE:
void initTestFrames();
void captureFrameFromUART();

// Deklaracje globalne (dodaj do UI_ProDraw.h)
#define MAX_FRAMES 100
#define FRAME_COLS 4  // Kolumny w widoku siatki


void handleFrameScreenTouch(int tx, int ty);
// void addFrameToBuffer(const uint8_t* data, uint8_t len, const char* proto, 
//                      const uint8_t* src, const uint8_t* dst);
// void clearFrameBuffer();


extern TFT_eSPI tft;
extern bool UI_TopBarEnabled;

void UI_PopupOk(const char* msg);
int SoftKeys_Hit(int x, int y);
int LeftMenu_Hit(int x, int y);
void drawStatusBar_A2();
void drawLeftMenu_A2();
void drawMainMenu();
// Dodaj tę linię w UI_ProDraw.h:
int UI_CheckSoftkeys(int x, int y);
int UI_SoftkeyIndexAt(int x, int y);   // 0..5 albo -1 (ta sama geometria co drawSoftkeys_A2)

// ---- Styl "A" (przyrząd pomiarowy) ----
// Kolory instrumentu
#define INS_KEY_BG     0x18E3   // klawisz
#define INS_KEY_EDGE   0x4208   // obrys
#define INS_KEY_HI     0x31A6   // górna krawędź (połysk)
#define INS_CH_A       0x07FF   // kanał A – cyjan
#define INS_CH_B       0xFD20   // kanał B – bursztyn
#define INS_OK         0x07E0
#define INS_WARN       0xFFE0
#define INS_ALARM      0xF800
#define INS_DIM        0x7BEF
// Klawisz: listwa-akcent po lewej, etykieta, opcjonalny podpis, stan wciśnięcia
void UI_DrawKey(int x, int y, int w, int h, const char* label, uint16_t accent,
                bool pressed = false, const char* sub = nullptr);
#define INS_STATUS_BG  0x0000   // pasek statusu – czarne "okno LCD", odcięte od paneli
#define INS_STATUS_SEP 0x8410   // linia oddzielająca pasek statusu
void UI_WifiIconUpdate(bool force);             // ikonka Wi-Fi w prawym rogu paska statusu
void UI_DrawStatusFrame();                     // tło + separator paska statusu
bool UI_BezelActive();                         // ekran używa prawej kolumny klawiszy
bool UI_BezelKeyRect(int sem, int& x, int& y, int& w, int& h);
void UI_FlashSoftkey(int sem);                 // 120 ms podświetlenie klawisza



// --- ZMIENNE GLOBALNE SOFTKEYS (widoczne wszędzie) ---
extern int SK_W, SK_H, SK_R;
extern int SK_Y;
extern int SK_BACK_X, SK_HOME_X, SK_INFO_X, SK_OPT_X;
extern bool UI_LeftMenuEnabled;


//#define UI_TOPBAR_H 0
#define UI_BOTTOMBAR_H 0

void UI_DrawTopBar(const char* title);
void UI_DrawBottomBar(bool back, bool home, bool info);
// Zmień deklarację na:
void drawSoftkeys_A2(const char* btn3 = NULL, const char* btn4 = NULL, 
                     uint16_t color3 = 0, uint16_t color4 = 0);

void UI_LayoutSoftkeys(int rightEdge);

//void drawSoftkeys_A2();
void frame_loop();  // DODAJ TĘ LINIĘ

#endif
