#include <string.h>
#include <stdio.h>
#include <Adafruit_GFX.h>    // Core graphics library
#include <Adafruit_ST7735.h> // Hardware-specific library for ST7735
#include <Adafruit_ST7789.h> // Hardware-specific library for ST7789
#include <SPI.h>
#include <EEPROM.h>
      
#include "Helpers.h"

//#include <Fonts/FreeSans18pt7b1-8.h>
#include "FreeSans18pt7b1-8.h"

#define SCREENSAVER 1

#define C2_CALIB_ROM 0
#define C4_CALIB_ROM 2
#define SCRSAV_ROM   4
#define RED_BLUE_ROM 6
#define FASTMODE_ROM 10
#define INV_LCD_ROM 12

#define TFT_CS  10
#define TFT_DC  8
#define TFT_RST 9

#define LCD_WIDTH 240
#define LCD_HEIGHT 135
#define LINE_HEIGHT 27
#define LEFT_WIDTH 160

Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);

bool altcol = false;
uint16_t bg;
uint16_t border;
uint16_t dkbg;

#define ENCODER_STEP 2

#include "Bounce2.h"
#include <Encoder.h>

#include "TimerOne.h"

bool fastmode = false;
bool invLCD = true;

unsigned long lastbeattime = 0;
float bpm = 200;  // FIXME - just use one bpm in the state struct
int lastupdatebpm = 0;
int samples = 0;

float clockfactor = 1.0;
float newclockfactor = 0;
bool clockfactorupdate = false;
bool needclockupdatecheck = false;

int c2value = 395;
int c4value = 572;

#define BUFFERSIZE 11
#define MIDBUFFER (BUFFERSIZE >> 1)
float clockbuffer[BUFFERSIZE] = { 0 };
float sortbuffer[BUFFERSIZE];
int clockbufferindex = 0;

#define STEPS 8
#define SUBTICKS 24

volatile bool timerfired = false;
volatile unsigned long timercount = 0;
volatile int timertarget = SUBTICKS;

bool useScreenSaver = true;

#define SLEEP_MILLIS (5 * 60 * 1000L)  // 5 minute screen sleep
unsigned long lastactiontime = 0;
bool sleeping = false;
void wake(bool startUp);

#define MANAGE_SLEEP { if (useScreenSaver) { lastactiontime = millis(); if (sleeping) { wake(false); return; }}}

#define TEMPO A7
#define TEMPO_LED 1

#define VOCT_IN A6

#define TRIG_IN 2
#define ADV 19
#define RUN 16
#define RESET 3

#define RUN_SW 15
#define RUN_LED 17

#define ENC1_A  4
#define ENC1_B  5
#define ENC1_SW 6

#define ENC2_A   7
#define ENC2_B  12
#define ENC2_SW 14

#define CLK_SRC 18

Bounce *runSw;

volatile byte triggerstate = LOW;
int tempoLEDstate = false;

int loopcount = 0;
unsigned long now = millis();

unsigned long end = millis();
bool advstate = LOW;
bool nexttriggerreset = false;

bool cvmode = false;

#define NUM_MODES 6
typedef enum { NORMAL, REVERSE, BOUNCE, ODDSANDEVENS, SHUFFLE, RANDOM } mode;
mode tempMode = NORMAL;

#define CV_IN (NUM_MODES)
#define SET_STEP1 (NUM_MODES + 1)

#define NUM_OPTIONS (NUM_MODES + 2)

const char *modeStr[] = { "Normal", "Reverse", "Bounce", "Odd/Even", "Shuffle", "Random", "CV Mode", "Set step 1" };

Encoder *enc1;
Bounce *enc1Sw;
Encoder *enc2;
Bounce *enc2Sw;
int rawenc1pos = 0;
int enc1pos = 0;
int rawenc2pos = 0;
int enc2pos = 0;

#define OFFSET_ENC2 ((enc2pos + STEPS) % STEPS)

unsigned long block = 0;
long lastbpm = 0;

void showCurrentMode(bool showsteps);
void handleEncoderRotation(int d);
void showBPM(long bpm, bool force = false);

bool needsrefreshDisplay = false;

typedef enum { CLK_INT, CLK_EXT } clocktype; 
class EWMA
{
  public:
    EWMA(float w, float initval, float th)
    {
      a = w;
      ave = initval;
      thresh = thresh;
    }

    float update(float v)
    {      
      if (thresh && (abs(v - ave) > thresh))
        ave = v;
      else
        ave = a * v + (1 - a) * ave;
      return ave;
    }

    float reset(float v)
    {
      ave = v;
      return v;
    }

  private:
    float a;
    float ave;
    float thresh;
};

EWMA tempoAve(0.05, 512, 5);
EWMA intBPMAve(0.3, 120, fastmode ? 15 : 3);

typedef struct
{
  mode curMode;
  int length;
  int activeStep; // the currently active step on the DFAM (0 to 7)
  bool bounceforward;
  int shuffleindex;
  volatile clocktype clock;
  long bpm;
  bool running;
  int steps[STEPS];
} state;

state curState = {NORMAL, 8, 0, true, 0, CLK_INT, 120, false, 
  {0, 1, 2, 3, 4, 5, 6, 7}};
  
void timer_callback()
{
  if (curState.clock != CLK_INT)
    return;
  ++timercount;
  if (timercount >= timertarget)
  {
    tempoLEDstate = HIGH;
    // expander.digitalWrite(TEMPO_LED, tempoLEDstate);
    timerfired = true;
  }
  else if (timercount >= timertarget / 2)
  {
    if (tempoLEDstate)
    {
      tempoLEDstate = LOW;
      // expander.digitalWrite(TEMPO_LED, tempoLEDstate);
    }
  }
}

volatile bool triggerfired = false;
void exttrigger()
{
  if (curState.clock != CLK_EXT)
    return;

  tempoLEDstate = !digitalRead(TRIG_IN);
  if (digitalRead(TRIG_IN) == HIGH)
    return;

  tempoLEDstate = !digitalRead(TRIG_IN);
  triggerfired = tempoLEDstate;
  
  if (cvmode || triggerfired)
    MANAGE_SLEEP
}

class CVHelper *cvHelper;

void resetBPMMonitor()
{
  lastbeattime = 0;
  lastupdatebpm = 0;
  bpm = 0;
  samples = 0;
  clockbufferindex = 0;
}
 
int sort_desc(const void *cmp1, const void *cmp2)
{
  // Need to cast the void * to int *
  float a = *((float *)cmp1);
  float b = *((float *)cmp2);
  return b - a;
}

float median() 
{
  memcpy(sortbuffer, clockbuffer, BUFFERSIZE * sizeof(float));
  qsort(sortbuffer, BUFFERSIZE, sizeof(sortbuffer[0]), sort_desc);
  return sortbuffer[MIDBUFFER];
}

void updateBPMMonitor()
{
  samples++;
  unsigned long thisbeattime = micros();
  float savebpm = bpm;
  if (lastbeattime > 0 && thisbeattime > lastbeattime)
  {
    float newbpm = 60.0 * 1000.0 / (1.0 * thisbeattime - lastbeattime) * 1000;
    clockbuffer[clockbufferindex] = newbpm;
    clockbufferindex = (clockbufferindex + 1) % BUFFERSIZE;
    if (samples >= BUFFERSIZE)
    {
      bpm = median();
    }
    if (abs(bpm - savebpm) / savebpm > 0.25)
    {
      bpm = newbpm;
    }
  }
  lastbeattime = thisbeattime;
}

void lineatrow(int r, uint16_t c) 
{
  int y = r * LINE_HEIGHT + 2;
  tft.drawLine(0, y, LCD_WIDTH, y, c);
}

void prepTFT(int c, int r, int w)
{
  tft.fillRect(c, r * LINE_HEIGHT, w, LINE_HEIGHT, ST77XX_BLACK);
  tft.setCursor(c, r * LINE_HEIGHT + 3);
}

unsigned long hightime = 0;
void doMicroSteps(int n)
{
//  int delay_us = 1;
//#if SERIAL_DEBUG    
//    Serial.print(n);Serial.println(" microsteps");
//#endif    
  if (advstate == HIGH)
    digitalWrite(ADV, LOW);
  for (int i = 0; i < n; ++i)
  {
    digitalWrite(ADV, HIGH);
//    delayMicroseconds(delay_us);
    digitalWrite(ADV, LOW);
//    delayMicroseconds(delay_us);
  }
  digitalWrite(ADV, HIGH);
  hightime = micros();
//  delayMicroseconds(250);
//  digitalWrite(ADV, LOW);
  advstate = HIGH;
}

void showLength(int s)
{
  prepTFT(192, 1, 12);
  if (s > 0)
    tft.print(s);
}

#define STEPTOOFAST -1
void showStep(int s)
{
  static int laststep = 10000;
  if (s && curState.bpm > 1500 && laststep == STEPTOOFAST) 
    return;
  tft.setFont(&FreeSans18pt7b);
  int left = 180;
  int width = 60;
  int height = 2.5 * LINE_HEIGHT;
  if (s > 0)
  {
    if (curState.bpm > 1500)
    {
//      tft.print("X");
      tft.fillRect(left + 2, 2 * LINE_HEIGHT + 2, width - 4, height - 4, dkbg);
      laststep = STEPTOOFAST;
    }
    else if (laststep != s)
    {
      tft.fillRect(left + 2, 2 * LINE_HEIGHT + 2, width - 4, height - 4, bg);
      tft.setCursor(left + 8, 4 * LINE_HEIGHT + 2);
      tft.print(s);
      laststep = s;
    }
  }
  tft.setFont();
}

void showCurrentMode(bool showsteps)
{
  int n;
  
  if (cvmode)
    n = CV_IN;
  else
    n = (int)curState.curMode;
  
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(2);
  const char* s = modeStr[n];
  prepTFT(0, 1, LEFT_WIDTH);
  tft.print(modeStr[n]);

  tft.setCursor(180, LINE_HEIGHT + 3);
  tft.print("[");
  tft.setCursor(204, LINE_HEIGHT + 3);
  tft.print("]");
  showLength(curState.length);

  if (showsteps)
  {
    prepTFT(0, 3, LEFT_WIDTH);
    tft.print("Set steps:");
    prepTFT(132, 3, 25);
    tft.print(enc2pos + 1);
  }

  showStep(0);
}

void updateClockFactor(int key)
{
  if (key < 4)
    newclockfactor = 1.0 / (key + 1);   // speed up factor of 1 to 4
  else
    newclockfactor = key - 3; // slow down factor of 1 to 4
  clockfactorupdate = clockfactor != newclockfactor;
  if (clockfactorupdate && !needclockupdatecheck)
  {
    clockfactor = newclockfactor;
    // internal clock update is immediate, but MIDI clock update is aligned to MIDI clock events
    Timer1.setPeriod(round(60.0f * 1000000 / curState.bpm * clockfactor / SUBTICKS));
    if (curState.clock == CLK_INT)
      showBPM((long)(curState.bpm / clockfactor));
  }
}

void handleEncoderRotation(int d)
{
  prepTFT(0, 2, LEFT_WIDTH);
  block = millis();
  tempMode = (mode)enc1pos;
  if (enc1pos < NUM_MODES)
  {
    tft.print("Set ");
    switch (tempMode)
    {
      case BOUNCE:
      case SHUFFLE:
      case RANDOM:
      case ODDSANDEVENS:
      case REVERSE:
      case NORMAL:
        tft.print(modeStr[(int)tempMode]);
        break;
    }
  }
  else 
  {    
    tft.print(modeStr[(int)tempMode]);
  }
}

void handleEncoderClick() 
{
  if (clockfactorupdate)
  {
    clockfactorupdate = false;
    return;
  }
  if (enc1pos == SET_STEP1)
  {    
    prepTFT(0, 1, LEFT_WIDTH);
    tft.print("Step 1 set");
    curState.activeStep = 0;
    return;
  }
  cvmode = false;
  if (enc1pos < NUM_MODES)
  {
    curState.curMode = tempMode;
    if (curState.curMode == BOUNCE)
    {
      curState.bounceforward = true; 
    }
    else if (curState.curMode == SHUFFLE)
    {
      permute();
      curState.shuffleindex = 0;
    }
  }
  else
  {
    cvmode = enc1pos == CV_IN;
    block = 0;
  }
  
  showCurrentMode(false);
  if (cvmode)
  {
    prepTFT(0, 2, LEFT_WIDTH);
  }
}

float clockfactorkeys[] = {0, 1, 5};
int clockfactoridx = 0;

void handleEncoder() 
{
  int newpos = enc1->read();
  // for the following, enc2 selects the step, enc1 selects the value
  if (newpos != rawenc1pos)
  {
    if (newpos % ENCODER_STEP == 0)
    {
      MANAGE_SLEEP
      int d = newpos - rawenc1pos > 0 ? 1 : -1;
      enc1pos += d;
      while (enc1pos < 0)
        enc1pos += NUM_OPTIONS;
      enc1pos %= NUM_OPTIONS;
      handleEncoderRotation(d);
      rawenc1pos = newpos;
    }
  }

  static bool longpress1done = false;
  static bool longpress2done = false;

  enc1Sw->update();
  enc2Sw->update();
  bool enc1Swrose = enc1Sw->rose();
  bool enc2Swrose = enc2Sw->rose();

  if (enc1Swrose)
  {
    MANAGE_SLEEP    
    if (longpress1done)
    {
      longpress1done = false;      
    }
    clockfactorupdate = false;  // not relevant in the Eurorack case
    handleEncoderClick();
  }

  newpos = enc2->read();  
  if (newpos != rawenc2pos)
  {
    if (newpos % ENCODER_STEP == 0)
    {
      MANAGE_SLEEP
      int d = newpos - rawenc2pos > 0 ? 1 : -1;
      enc2pos += d;
      while (enc2pos < 0)
        enc2pos += STEPS;
      enc2pos %= STEPS;
      prepTFT(132, 3, 25);
      tft.print(enc2pos + 1);
      tft.setTextColor(ST77XX_WHITE);
      rawenc2pos = newpos;
    }
  }
  
  if (curState.clock != CLK_EXT)
  {
    if (!longpress2done && enc2Sw->read() == LOW && enc2Sw->duration() > 500)
    {
      longpress2done = true;
      clockfactoridx++;
      if (clockfactoridx > 2)
        clockfactoridx = 0;
      updateClockFactor(clockfactorkeys[clockfactoridx]);
    }
  }
  if (enc2Swrose)
  {
    MANAGE_SLEEP    
    if (longpress2done)
    {
      longpress2done = false;      
    }
    else
    {
      int n = min(STEPS, max(1, enc2pos + 1));
      if (curState.length != n)
      {
        curState.length = n;
        showLength(curState.length);
      }
    }
  }
}

void handleClockSwitch() 
{
  int x = digitalRead(CLK_SRC);

  clocktype newclock;
  if (x)
    newclock = CLK_EXT;
  else
    newclock = CLK_INT;
  if (newclock == curState.clock)
    return;

  curState.clock = newclock;
  digitalWrite(TEMPO_LED, LOW);
  digitalWrite(ADV, LOW);
  tft.fillRect(60, 4 * LINE_HEIGHT, 120, LINE_HEIGHT, ST77XX_BLACK);
  tft.setCursor(120, 4 * LINE_HEIGHT + 3);
  switch (curState.clock)
  {
    case CLK_INT:
      tft.print("Int.");
      showBPM((long)(curState.bpm / clockfactor), true);
      break;
    case CLK_EXT:
      tft.print("Ext.");
      break;
  }  
  resetBPMMonitor();
  MANAGE_SLEEP
}

#define MIN_BPM 30
#define SWITCH1 384
#define SWITCH1_BPM 122
#define SWITCH2 768
#define SWITCH2_BPM 370
#define SWITCH3 896
#define SWITCH3_BPM 1000
#define MAX_BPM 5000
#define LOWER_THRESHOLD 5
#define UPPER_THRESHOLD 1020
#define MIN_SLOW 25
#define MAX_SLOW 365
#define TRUE_MIN_SLOW 30
#define TRUE_MAX_SLOW 360

#define AVE_TEMPO 1

#if AVE_TEMPO
int avgx = 0;
int16_t movingaverage(int16_t newvalue, int16_t avg, int n)
{
  return (n * avg + newvalue) / (n + 1);
}
#endif

void handleTempo()
{
  long newbpm;
  static int savex = 0;
  static float savefx = 0;
  static unsigned long lastchange = millis();
  
  int rawx = analogRead(TEMPO);
  savex = rawx;
  float x;
  bool extreme = rawx <= LOWER_THRESHOLD || rawx >= UPPER_THRESHOLD;
  if (extreme)
    x = tempoAve.reset(1024 - rawx);
  else
    x = tempoAve.update(1024 - rawx);
    
  int thresh = 3;
  if (!extreme && abs(x - savefx) < thresh)
  {
    // assume jitter
    return;
  }
  savefx = x;

  if (fastmode)
  {
    // finer resolution for more useful values
    long switches[] = { 0, SWITCH1, SWITCH2, SWITCH3, 1024};
    long bpms[] = { MIN_BPM, SWITCH1_BPM, SWITCH2_BPM, SWITCH3_BPM, MAX_BPM};
    float scale_low = 1.0;
    float scale_high = 1.0;
    if (x < LOWER_THRESHOLD)
      newbpm = MIN_BPM;
    else if (x > UPPER_THRESHOLD - 3)
      newbpm = MAX_BPM;    
    else
    {
      for (int i = 0; i < 4; ++i)
      {
        if (x < switches[i + 1])
        {
          newbpm = min(bpms[i + 1], map(x, switches[i], switches[i + 1], scale_low * bpms[i], scale_high * bpms[i + 1]));
          break;
        }
      }
    }
  }
  else
  {
    newbpm = min(TRUE_MAX_SLOW, max(TRUE_MIN_SLOW, round(map(x, LOWER_THRESHOLD, UPPER_THRESHOLD, MIN_SLOW, MAX_SLOW))));
  }
  if (extreme)
    newbpm = floor(intBPMAve.reset(newbpm));
  else
    newbpm = floor(intBPMAve.update(newbpm));
  long d = abs(newbpm - curState.bpm);  
  
  if (d)//((newbpm < MIN_BPM + 4) || (newbpm > MAX_BPM - 10)) && d > 0 || (d > 10))
  {
    curState.bpm = newbpm;
//    Serial.print(curState.bpm);
//    Serial.print(" ");
//    Serial.println(60 * 1000000 / curState.bpm * clockfactor);
    Timer1.setPeriod(round(60.0f * 1000000 / curState.bpm * clockfactor / SUBTICKS));
    if (curState.clock == CLK_INT)
      showBPM((long)(curState.bpm / clockfactor));
  }
  
  MANAGE_SLEEP
}

void showBPM(long bpm, bool force)
{
  if (sleeping || !force && bpm == lastbpm)
    return;
  lastbpm = bpm;
  prepTFT(60, 4, 60);
  if (curState.clock == CLK_INT || bpm <= 1200)
  {
    tft.print(bpm);
    if (clockfactor != 1)
      tft.print("*");
  }
  else
    tft.print("-");
}

void managetimerfired()
{
  timerfired = false;
  if (curState.clock == CLK_INT)
  {
    // how far past the old target are we
    timercount %= timertarget;
    // set the next target
    timertarget = SUBTICKS;
    if (nexttriggerreset)
    {
      nexttriggerreset = false;
      playFirstStep();
    }
    else if (curState.running)
    {
      triggerstate = true;
    }
  }
}

void managetrigger() 
{
  if ((curState.clock == CLK_EXT) && triggerfired)
  {
    if (nexttriggerreset)
    {
      nexttriggerreset = false;
      playFirstStep();
      triggerstate = LOW;
    }
    else
      triggerstate = HIGH;
    // expander.digitalWrite(TEMPO_LED, tempoLEDstate);
//    updateBPMMonitor(curState.clock == CLK_MIDI);
  }
  triggerfired = false;
}

void playFirstStep()
{
  int firststep;
  switch (curState.curMode)
  {
    case REVERSE:
      firststep = curState.length - 1;
      break;
    case BOUNCE:
      curState.bounceforward = true;
      firststep = 0;
      break;
    case SHUFFLE:
      firststep = curState.steps[0]; 
      break;
    case RANDOM:
      firststep = (rand() >> 8) % curState.length;
      break;
    default:
      firststep = 0;
      break;
  }
  curState.shuffleindex = 0;
  playStep(firststep);
}

void doReset()
{
  if (curState.running)
  {
    // Serial.println("next trigger reset");
    nexttriggerreset = true;
  }
  else
    playFirstStep();
}

void doRunStop(bool run, bool alsoreset)
{
  curState.running = run;
  timertarget = SUBTICKS;
  digitalWrite(RUN_LED, curState.running); 
  digitalWrite(RUN, !curState.running);
  if (alsoreset)
    doReset();
}

void checkRun()
{
  static bool done = false;
  static long lastduration;
  if (runSw->read() == LOW)
  {
    lastduration = runSw->duration();
  }
  bool shortpress = lastduration < 200;
  runSw->update();

  if (!done && (runSw->rose() || !shortpress))
  {
    MANAGE_SLEEP
    done = true;
    if (curState.running && shortpress) // rose after a short press
    {
      doReset();
    }
    else
    {
      doRunStop(!curState.running, false);
      if (curState.running)
      {
        // we want immediate start, so fire a step and restart the timer
        tempoLEDstate = LOW;
        digitalWrite(TEMPO_LED, tempoLEDstate);
        if (curState.clock == CLK_INT)
        {
          // we want immediate start, restarting the timer sends a trigger (even though it shouldn't)
          // Timer1.restart();
          Timer1.stop();
          Timer1.start();
        }
        nexttriggerreset = true;
      }
      else
        nexttriggerreset = curState.clock == CLK_EXT; // 1st external clock after running should be step 1
    }
  }
  if (done && runSw->read() == HIGH)
  {
    done = false;
    lastduration = 0;
  }
}

void permute()
{
  for (int i = 7; i >= 0; --i)
  {
    // swap the last element with element at random index
    int j = rand() % (i + 1);
    unsigned char temp = curState.steps[i];
    curState.steps[i] = curState.steps[j];
    curState.steps[j] = temp;
  }
  curState.shuffleindex = curState.length - 1;
}

void playStep(int newstep)
{
  int d = newstep > curState.activeStep ? newstep - curState.activeStep : 8 - curState.activeStep + newstep;
#if SERIAL_DEBUG  
  // Serial.print("#");Serial.print(curState.activeStep);Serial.print("-");Serial.println(newstep);
//  Serial.print("      => Microsteps: ");Serial.println(d - 1);
#endif  
  curState.activeStep = newstep;
  doMicroSteps(d - 1);
  // static unsigned long last = millis();
  // unsigned long now = millis();
  // Serial.println(now - last);
  // last = now;
  showStep(curState.activeStep + 1);
}

void dostep()
{
  int length = curState.length;
  int newstep;
  bool cyclePulse = false;

  switch (curState.curMode)
  {
    case NORMAL:
    default:
      newstep = curState.activeStep + 1;
      if (newstep >= length)
        newstep = 0;
      cyclePulse = newstep == 0;
      break;
    case REVERSE:
      newstep = curState.activeStep - 1;
      if ((newstep < 0) || (newstep >= length))
        newstep = length - 1;      
      cyclePulse = newstep == length - 1;  
      break;
    case BOUNCE:
      if (curState.bounceforward)
        newstep = curState.activeStep + 1;
      else
        newstep = curState.activeStep - 1;   
      if (newstep < 0)
      {
        newstep = 0;
        curState.bounceforward = true;        
      }
      else if (newstep >= length)
      {
        newstep = length - 1;
        curState.bounceforward = false;
      }
      cyclePulse = curState.bounceforward && newstep == 0;
      break;
    case ODDSANDEVENS:
      if (length == 1)
        newstep = 0;
      else
        newstep = curState.activeStep + 2;
      if (newstep >= length)
        newstep = curState.activeStep % 2 == 0 ? 1 : 0;
      cyclePulse = newstep == 0;
      break;
    case SHUFFLE:
      curState.shuffleindex = (curState.shuffleindex + 1) % length;
      newstep = curState.steps[curState.shuffleindex];
      cyclePulse = curState.shuffleindex == 0;
      break;
    case RANDOM:
      newstep = (rand() >> 8) % length;
      break;
  }

#if SERIAL_DEBUG          
//  Serial.print("s ");Serial.println(newstep);
#endif        
  playStep(newstep);
}

unsigned char getEEPROM(unsigned char addr)
{
  unsigned char temp;
  EEPROM.get(addr, temp);
  return temp;
}

int waitForEncPress()
{
  int e1, e2;
  bool loopcond = true;
  while (loopcond)
  {
    enc1Sw->update();
    enc2Sw->update();
    e1 = enc1Sw->read();
    e2 = enc2Sw->read();
    loopcond = e1 == HIGH && e2 == HIGH;
  }
  return e1 == LOW ? 1 : 2;
}

void waitForEncRelease()
{
  while (enc1Sw->read() == LOW || enc2Sw->read() == LOW)
  {
    enc1Sw->update();
    enc2Sw->update();
  }  
}

int getOption(char *msg, char *opts[], int count, int def)
{
  bool done = false;
  if (def < 0 || def >= count)
    def = 0;
  int sel = def - 1;
  int rawpos = -999;
  prepTFT(10, 3, LCD_WIDTH);
  tft.print(msg);
  while (!done)
  {
    int newpos = enc2->read();
    if (newpos % ENCODER_STEP == 0)
    {
      int d = newpos - rawpos > 0 ? 1 : (newpos == rawpos ? 0 : -1);
      if (d)
      {
        sel += d;
        if (sel < 0)
          sel += count;
        else if (sel >= count)
          sel -= count;
        prepTFT(160, 3, 100);
        tft.print(opts[sel]);
      }
    }
    rawpos = newpos;
    enc2Sw->update();
    done = enc2Sw->fell();
  }

  return sel;
}

void handleSettings()
{ 
  int tempC2, tempC4;
  int i;
  
  useScreenSaver = getEEPROM(SCRSAV_ROM);
  fastmode = getEEPROM(FASTMODE_ROM);

  enc1Sw->update();
  enc2Sw->update();
  if (enc2Sw->read() == LOW)
  {
    prepTFT(10, 2, LCD_WIDTH);
    tft.print("Configuration");
    waitForEncRelease();

    int opt;
    char *onoffOptions[] = { "On", "Off" };
    opt = getOption("Screensaver:", onoffOptions, 2, useScreenSaver ? 0 : 1);
    useScreenSaver = opt == 0;
    EEPROM.put(SCRSAV_ROM, useScreenSaver); 
    
    char *colOptions[] = { "Blue", "Red" };
    opt = getOption("Colour:", colOptions, 2, altcol ? 1 : 0);
    altcol = opt == 1;
    EEPROM.put(RED_BLUE_ROM, altcol); 

    opt = getOption("Allow fast:", onoffOptions, 2, fastmode ? 0 : 1);
    fastmode = opt == 0;
    EEPROM.put(FASTMODE_ROM, fastmode); 

    wake(false);
  }
  else if (enc1Sw->read() == LOW)
  {
    prepTFT(0, 1, LCD_WIDTH);
    tft.print("Calibrate");
    while ((enc1Sw->read() == LOW) || (enc2Sw->read() == LOW))
    {
      enc1Sw->update();
      enc2Sw->update();
    }
    tft.setCursor(0, 2 * LINE_HEIGHT + 3);
    tft.print("Play C2");
    delay(2000);    
    tempC2 = 1023 - analogRead(VOCT_IN);  
    tft.setCursor(120, 2 * LINE_HEIGHT + 3);
    tft.print("OK (");
    tft.print(tempC2);
    tft.print(")");
    delay(1000);
    tft.setCursor(0, 3 * LINE_HEIGHT + 3);
    tft.print("Play C4");
    delay(2000);
    tempC4 = 1023 - analogRead(VOCT_IN);
    tft.setCursor(120, 3 * LINE_HEIGHT + 3);
    tft.print(tempC4);
    while (tempC4 < tempC2 + 100)
    {
      tempC4 = 1023 - analogRead(VOCT_IN);
      prepTFT(120, 3, 100);
      tft.print(tempC4);
      delay(100);
    }
    tft.setCursor(120, 4 * LINE_HEIGHT + 3);
    tft.print("OK");
    tft.setCursor(0, 5 * LINE_HEIGHT + 3);
    if ((tempC2 < 900) && (tempC4 < 1000))
    {
      tft.print("Done");
      c2value = tempC2;
      c4value = tempC4;
      EEPROM.put(C2_CALIB_ROM, c2value);
      EEPROM.put(C4_CALIB_ROM, c4value);
    }
    else
    {
      tft.print("Failed");
    }
    delay(3000);
    tft.fillRect(0, LINE_HEIGHT + 1, LCD_WIDTH, 5 * LINE_HEIGHT, ST77XX_BLACK);
  }

  EEPROM.get(C2_CALIB_ROM, tempC2);
  if (tempC2 > 0)
    c2value = tempC2;
  EEPROM.get(C4_CALIB_ROM, tempC4);
  if (tempC4 > 0)
    c4value = tempC4;  
  cvHelper = new CVHelper(VOCT_IN, TRIG_IN, c2value, c4value);
  enc1->write(0);
  enc2->write(0);
  rawenc2pos = 7;

#if SERIAL_DEBUG
  Serial.print("Calibration data: ");Serial.print(c2value);Serial.print(", ");Serial.println(c4value);
  Serial.print("Options: Screensaver=");Serial.print(useScreenSaver);
  Serial.print(", fast mode=");Serial.println(fastmode);
  Serial.print(", invLCD=");Serial.println(invLCD);
  Serial.print(", MIDI channel=");Serial.println(MIDIchannel);
#endif
}

void setcolours(bool readEEPROM)
{  
  if (readEEPROM)
    altcol = getEEPROM(RED_BLUE_ROM) > 0;
  bg = altcol ? ST77XX_RED : ST77XX_BLUE;
  border = altcol ? ST77XX_WHITE : ST77XX_YELLOW;
  dkbg = altcol ? 0xA000 : 0x000A;
}

void wake(bool startUp)
{
  setcolours(true);
  sleeping = false;
  tft.fillScreen(ST77XX_BLACK);
  
  tft.setRotation(invLCD ? 3 : 1);
  
  tft.fillRect(0, 0, LCD_WIDTH, LINE_HEIGHT + 2, bg);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(60, 5);
  tft.setTextSize(2);
  tft.print("DFAM Thing");

  if (startUp)
  {
    tft.setCursor(10, LINE_HEIGHT + 3);
    tft.print("v1.6.1");
    delay(1000);
    handleSettings();
    setcolours(false);
  }
  
  tft.setCursor(0, 3 * LINE_HEIGHT + 3);
  tft.print("Set steps: ");
  tft.setCursor(0, 4 * LINE_HEIGHT + 3);
  tft.print("BPM: ");
  showCurrentMode(false);
  showLength(curState.length);
  tft.setCursor(132, 3 * LINE_HEIGHT + 3);
  tft.print(8);
  curState.clock = -1;  // to ensure update
  handleClockSwitch();
  
  int left = 180;
  int width = 60;
  int height = 2.5 * LINE_HEIGHT;
  tft.fillRect(left, 2 * LINE_HEIGHT, width, height, bg);
  tft.drawRect(left, 2 * LINE_HEIGHT, width, height, border);
  tft.drawRect(left + 1, 2 * LINE_HEIGHT + 1, width - 2, height - 2, border);
}

void setup() 
{ 
#if SERIAL_DEBUG
  Serial.begin(9600);
#endif

  tft.init(LCD_HEIGHT, LCD_WIDTH);
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextSize(2);
  invLCD = getEEPROM(INV_LCD_ROM);
  tft.setRotation(invLCD ? 3 : 1);

  setcolours(true);
  
  pinMode(CLK_SRC, INPUT_PULLUP);
  
  pinMode(ENC1_A, INPUT_PULLUP);
  pinMode(ENC1_B, INPUT_PULLUP);
  enc1 = new Encoder(ENC1_A, ENC1_B);
  
  pinMode(ENC1_SW, INPUT_PULLUP);
  enc1Sw = new Bounce();
  enc1Sw->attach(ENC1_SW);
  enc1Sw->interval(50);
  
  pinMode(ENC2_A, INPUT_PULLUP);
  pinMode(ENC2_B, INPUT_PULLUP);
  enc2 = new Encoder(ENC2_A, ENC2_B);
  
  pinMode(ENC2_SW, INPUT_PULLUP);
  enc2Sw = new Bounce();
  enc2Sw->attach(ENC2_SW);
  enc2Sw->interval(50);

  // uint16_t save = RSTCTRL.RSTFR & 0x0F;
  // if (save != 1)
  // {
    // Wire.end();
    // Wire.begin();
    // Serial.println("non standard start");
  // }
  // Wire.begin();
  // delay(300);

// TODO - wrap this code and make it check at runtime and use the appropriate initialisation
  pinMode(RUN, OUTPUT);
  pinMode(RUN_LED, OUTPUT);
  pinMode(RUN_SW, INPUT_PULLUP);
  pinMode(TEMPO_LED, OUTPUT);
    
  runSw = new Bounce();
  runSw->attach(RUN_SW);
  runSw->interval(50);
  digitalWrite(RUN_LED, curState.running);
  digitalWrite(TEMPO_LED, LOW);
  digitalWrite(RUN, LOW);

  // CV out
  pinMode(ADV, OUTPUT);  
  digitalWrite(ADV, LOW);

  // CV in
  pinMode(TRIG_IN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(TRIG_IN), exttrigger, CHANGE);
  pinMode(RESET, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RESET), doReset, RISING);
  
  Timer1.initialize();         // 1/2 second period
  Timer1.attachInterrupt(timer_callback);
  Timer1.setPeriod(250000);
  
  lastactiontime = millis();
  randomSeed(lastactiontime);
  initscreensaver(); 
  
  wake(true);
}

int corner = 0;
int acc_corner = 0;
int step = 0;
int delta = 2;
int x0, x10, x11, y0, y10, y11;
float p = 1;
int16_t col = ST77XX_WHITE;
unsigned long lastline = 0;

void initscreensaver()
{
#if SCREENSAVER
  if (!useScreenSaver)
    return;
  lastline = millis();
  if (acc_corner % 3 == 0)
  {
    delay(500);
    tft.fillScreen(ST77XX_BLACK);
    delay(500);
    delta = 2 + random(3);
  } 
  step = random(3);

// c1: 0,0 - 0,h to 0,0 - w,0  TL
// c2: w,0 - 0,0 to w,0 - w,h  TR
// c3: w,h - w,0 to w,h - 0,h  BR
// c4: 0,h - w,h to 0,h - 0,0  BL

// left T F F T
// top  T T F F

#define LEFT(i) (i == 0 || i == 3)
#define TOP(i) (i < 2)

  int offset = random(50);
  x0 = LEFT(corner) ? offset : tft.width() - offset;
  y0 = TOP(corner) ? offset : tft.height() - offset;
  x10 = TOP(corner) ? 0 : tft.width();
  y10 = LEFT(corner) ? tft.height() : 0;
  x11 = TOP(corner) ? tft.width() : 0;
  y11 = LEFT(corner) ? 0 : tft.height();
  p = (25 + random(125)) / 50.0;
  col = random(65535);
#endif  
}

void screensaver()
{
#if SCREENSAVER
  if (!useScreenSaver)
    return;
//  tft.drawLine(x0, y0, x1, y1, ST77XX_BLACK);
  float f = 1.0 * step / tft.height();
  float fp = pow(f, p);
  int x1 = x10 + fp * (x11 - x10);
  int y1 = y10 + f * (y11 - y10);
  tft.drawLine(x0, y0, x1, y1, col);
  step += delta;
  if (step > tft.height() + delta)
  {
    ++corner;
    ++acc_corner;
    corner %= 4;
    initscreensaver();
  }
#endif  
}

void loop() 
{
  now = millis();
  
  static bool lastLEDstate = !tempoLEDstate;
  if (/*curState.clock == CLK_INT && */tempoLEDstate != lastLEDstate)
  {
    digitalWrite(TEMPO_LED, tempoLEDstate);
    // TODO does this also work for external and MIDI?
    lastLEDstate = tempoLEDstate;
  }
  // FIXME - this is half speed
  if (timerfired)
  {
    managetimerfired();
    return;
  }
  else if (triggerfired)
  {
    managetrigger();
    updateBPMMonitor();
//    if (lastbeattime)
    {
      long rbpm = round(bpm);
//    if (lastupdatebpm != rbpm)
      if (rbpm > 0 && (lastupdatebpm < 60 || abs(lastupdatebpm - rbpm) > 2))
      {
        showBPM(rbpm);
        lastupdatebpm = rbpm;
      }
    }
//    lastbeattime = micros();
    return;
  }

  static unsigned long start = millis();
  unsigned long step = 1; // pulse width micros

  if (start && now - start > 2000)
  {
    showCurrentMode(false);
    start = 0;
  }
  
  checkRun();
  bool newnote = false;
  loopcount++;
  if (loopcount % 7 == 0)
    handleEncoder();
  if (curState.clock == CLK_INT && loopcount % 13 == 0)
    handleTempo();
  if (loopcount % 187 == 0)
    handleClockSwitch();

//  if (loopcount % 181 == 0)
  {
    if (cvmode)
      newnote = cvHelper->update();
  }

  if (loopcount % 10000 == 0)
  {    
    if (curState.running)
      lastactiontime = now;
    else if (useScreenSaver && !sleeping && millis() - lastactiontime > SLEEP_MILLIS)
    {
      sleeping = true;
      tft.fillScreen(ST77XX_BLACK);
    }
  }

  if (sleeping)
  {
    if (now - lastline > 30)
    {
      lastline += 30;
      screensaver();
    }
  }
  
  static bool lastsame = false;
  static bool lastnokey = false;
  int cvKey = 0;
  if (cvmode)
  {
    bool newcvgate = cvHelper->getCVGate();
    digitalWrite(TEMPO_LED, cvHelper->getCVGate() ? HIGH : LOW);
    if (cvHelper->getCVGate() && newnote)
    {
      cvKey = cvHelper->getStep();
      if (newnote)
      {        
        triggerstate = HIGH;
#if SERIAL_DEBUG
        lastsame  = false;
        Serial.print("Playing key: ");Serial.println(cvKey + 1);
#endif        
      }
      else
      {
#if SERIAL_DEBUG        
        if (!lastsame)
          Serial.println("Same note");
        lastsame  = true;
#endif        
      }
      lastnokey = false;
    }
    else
    {
      showLength(0);
      cvKey = -1;
      if (!lastnokey) {
#if SERIAL_DEBUG        
        Serial.println("No key");
#endif        
        showStep(0);
      }
      lastnokey = true;
    }
  }
  if (nexttriggerreset)
  {
    triggerstate = LOW;
    return;
  }
  if (!triggerfired)
  {
    if (curState.running || cvmode)
    {
      if (triggerstate)
      {
        triggerstate = LOW;
        advstate = HIGH;
        end = now + step;
        if (cvmode)
        {
  #if SERIAL_DEBUG        
    Serial.print("Playing step ");Serial.println(cvKey + 1);        
  #endif  
          playStep(cvKey);
        }
        else
        {
          dostep();
        }
      }
      // 20000 bpm => 3ms per beat
      // 5000 bpm => 12ms per beat
      // int pulselength = curState.bpm / 2 / clockfactor > 5000 ? 600 : 3000;
      int pulselength = curState.bpm / 2 / clockfactor >= 5000 ? 200 : 600;
      if (advstate == HIGH && micros() >= hightime + pulselength)
      {
        advstate = LOW;
        digitalWrite(ADV, LOW);
      }
    }
  }
}
