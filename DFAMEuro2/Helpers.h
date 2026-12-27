#pragma once

#include <elapsedMillis.h>

#define SERIAL_DEBUG 0

#if SERIAL_DEBUG
#define MSG(v) {Serial.println(v);}
#define DBG(v) {Serial.print(#v " = ");Serial.println(v);}
#define DBG2(s,v) {Serial.print(#s " = ");Serial.println(v);}
#define DBG3(s,v) {Serial.print(#s ", " #v " = ");Serial.println(v);}
#define MSGn(v) {Serial.print(v);}
#define DBGn(v) {Serial.print(#v " = ");Serial.print(v);Serial.print(" ");}
#define DBG2n(s,v) {Serial.print(#s " = ");Serial.print(v);Serial.print(" ");}
#define DBG3n(s,v) {Serial.print(#s ", " #v " = ");Serial.print(v);Serial.print(" ");}
#define DBGLINE {Serial.println("----------------");}
#endif

class CVHelper
{
  public:
    CVHelper(int cvpin, int gatepin, int c2val, int c4val);

    bool update();

    int getStep();

    bool getCVGate();

  private:
    int c2value;
    int c4value;

    int gatepin;
    int cvpin;

    int voct;
    bool cvgate;
    int curstep = -1;
    int tempstep = -1;

    unsigned long lastnotetime;
    int laststep = -1;

    const int CV_SETTLING_MS = 8;
};
