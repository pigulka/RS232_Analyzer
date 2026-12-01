#pragma once
#include <stdint.h>

#define MAX_FRAMES 100
#define FRAME_MAX_LEN 128

extern int  dataScrollOffset;
extern bool frameDiffEnabled;
extern bool frameDetailsDirty;

enum FrameDirection {
  DIR_A_TO_B = 0,
  DIR_B_TO_A = 1
};

// Typ ramki rozpoznany po treści
enum FrameKind : uint8_t {
  FK_BINARY = 0,
  FK_ASCII,
  FK_TEXT,        // tekst zakończony CR/LF
  FK_STXETX,      // 02 ... 03
  FK_MODBUS,      // Modbus RTU z poprawnym CRC16
  FK_CMUX,        // GSM 07.10 F9..F9
  FK_PPP          // HDLC 7E..7E
};

struct FrameData {
  uint8_t  data[FRAME_MAX_LEN];
  uint8_t  length;
  unsigned long timestamp;     // ms od startu analizatora (pierwszy bajt)
  unsigned long idleBefore;    // przerwa przed ramką w tym kierunku [us]
  uint32_t durUs;              // czas trwania ramki [us]
  char     protocol[16];
  uint8_t  source[6];
  uint8_t  destination[6];
  uint8_t  direction;
  uint8_t  asciiPercent;
  uint8_t  repeatCount;
  uint8_t  kind;               // FrameKind
  bool     truncated;          // ramka dłuższa niż bufor
  unsigned long frameNumber;
  bool     seen;
};

struct FrameSettings {
  bool autoCapture;
  unsigned long timeoutMs;
  uint16_t maxLength;
};

struct CaptureState {
  bool capturing;
  uint16_t length;
  uint8_t buffer[256];
  unsigned long startTime;
  unsigned long idleBefore;
};

extern FrameData frameBuffer[];
extern int frameCount;
extern int selectedFrame;
extern int frameScrollOffset;
extern bool frameHexView;
extern FrameSettings frameSettings;
extern CaptureState captureState;
extern bool newFrameAvailable;
extern unsigned long lastFrameEndTime;

void frame_open(int returnScreen);     // wejście do analizatora (AppScreen powrotu)
void drawFrameScreen();
void frame_handleTouch(int x, int y);
bool frame_isDragArea(int x, int y);
void frame_loop();
void captureRS232Frames();
void addFrameToBuffer(const uint8_t* data, uint8_t len, const char* proto,
                      const uint8_t* src, const uint8_t* dst);
void clearFrameBuffer();
void resetDataScroll();
void loadExampleFrames();
