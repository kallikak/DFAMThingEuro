#include <elapsedMillis.h>

#include "Helpers.h"

CVHelper::CVHelper(int cvpin, int gatepin, int c2val, int c4val)
{
  c2value = c2val;
  c4value = c4val;
  voct = 0;
  this->gatepin = gatepin;
  this->cvpin = cvpin;
//      pinMode(cvpin, INPUT);
//      pinMode(gatepin, INPUT_PULLUP);
}

bool CVHelper::update()
{
  unsigned long now = millis();
  cvgate = digitalRead(gatepin) == HIGH ? false : true;
  voct = 1023 - analogRead(cvpin);
  if (!cvgate)
  {
    lastnotetime = 0;
    laststep = -1;
    tempstep = -1;
    voct = 0;
  }
  else
  {
    // if (abs(newvoct - voct) > 1)
    {
      if (!lastnotetime)
        lastnotetime = now;
      // voct = newvoct;
      tempstep = curstep;
      curstep = getStep();
    }
    
    if (lastnotetime && now - lastnotetime > CV_SETTLING_MS && (curstep != laststep) && (curstep == tempstep))
    {
#if SERIAL_DEBUG
      DBGn(voct)MSGn(" => ")DBG(curstep)
#endif        
      lastnotetime = 0;
      laststep = curstep;
      tempstep = -1;
      return true;
    }
  }

  return false;
}

int CVHelper::getStep()
{
  const int base = c2value;
  const float scale = 1.0 * (60 - 36) / (c4value - base);
  int note = round((voct - base) * scale);
  while (note < 0)
    note += 12;
  static const int steps[] = {1, -1, 2, -1, 3, 4, -1, 5, -1, 6, 7, 8};
  return steps[note % 12] - 1;
}

bool CVHelper::getCVGate()
{
  return cvgate;
}
