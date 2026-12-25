#include "common.hpp"
#include "tofs.hpp"



void muxselectTOF(uint8_t port)
{
  if (port > 3)
    return;


  Wire.beginTransmission(0x70);
  Wire.write(1 << port);
  int ret = Wire.endTransmission();


  if (ret != 0)
  {
    Serial.print("Mux Error: ");
    Serial.println(ret);
    Serial.println(port);
    while (1)
      delay(10);
  }
}

//TOFS distance function
void tofs() {
  muxselectTOF(TOFLS);
  uint16_t leftRead = tofL.readRangeContinuousMillimeters();


  if (tofL.timeoutOccurred() || leftRead > 2000 || leftRead == 0) {
      TOFblDist = 200;
  } else {
      TOFblDist = leftRead / 10;
  }
  muxselectTOF(TOFRS);
  uint16_t rightRead = tofR.readRangeContinuousMillimeters();


  if (tofR.timeoutOccurred() || rightRead > 2000 || rightRead == 0) {
      TOFbrDist = 200;
  } else {
      TOFbrDist = leftRead / 10;
  }

  uint16_t middleRead = tofM.readRangeContinuousMillimeters();
  if (tofM.timeoutOccurred() || middleRead > 2000 || middleRead == 0) {
      TOFmDist = 200;
  } else {
      TOFmDist = middleRead / 10;
  }
}

float tofsL() {
  muxselectTOF(TOFLS);
  uint16_t leftRead = tofL.readRangeContinuousMillimeters();


  if (tofL.timeoutOccurred() || leftRead > 2000 || leftRead == 0) {
      return(200);
  } else {
      return (leftRead / 10);
  }
}

float tofsR() {
muxselectTOF(TOFRS);
  uint16_t rightRead = tofR.readRangeContinuousMillimeters();


  if (tofR.timeoutOccurred() || rightRead > 2000 || rightRead == 0) {
      return(200);
  } else {
      return (rightRead / 10);
  }
}


float tofsM() {
    muxselectTOF(TOFMS);
    uint16_t middleRead = tofM.readRangeContinuousMillimeters();


  if (tofM.timeoutOccurred() || middleRead > 2000 || middleRead == 0) {
      return(200);
  } else {
      return (middleRead / 10);
  }
}



void muxselectsideTOF(uint8_t port)
{
  if (port > 3)
    return;


  Wire1.beginTransmission(TCAADDR);
  Wire1.write(1 << port);
  int ret = Wire1.endTransmission();


  if (ret != 0)
  {
    Serial.print("Mux Error: ");
    Serial.println(ret);
    Serial.println(port);
    while (1)
      delay(10);
  }
}




void tofsside() {
  muxselectsideTOF(TOFSLS);
  uint16_t leftRead = tofSL.readRangeContinuousMillimeters();


  if (tofSL.timeoutOccurred() || leftRead > 2000 || leftRead == 0) {
      TOFsidelDist = 200;
  } else {
      TOFsidelDist = leftRead / 10;
  }
  muxselectsideTOF(TOFSRS);
  uint16_t rightRead = tofSR.readRangeContinuousMillimeters();


  if (tofSR.timeoutOccurred() || rightRead > 2000 || rightRead == 0) {
      TOFsiderDist = 200;
  } else {
      TOFsiderDist = leftRead / 10;
  }

}

float tofsSR() {
  muxselectsideTOF(TOFSRS);
  uint16_t rightRead = tofSR.readRangeContinuousMillimeters();


  if (tofSR.timeoutOccurred() || rightRead > 2000 || rightRead == 0) {
      return(200);
  } else {
      return (rightRead / 10);
  }
}
float tofsSL() {
  muxselectsideTOF(TOFSLS);
  uint16_t leftRead = tofSL.readRangeContinuousMillimeters();


  if (tofSL.timeoutOccurred() || leftRead > 2000 || leftRead == 0) {
      return(200);
  } else {
      return (leftRead / 10);
  }
}





float tofsSpriority(int port) {
    if(port == TOFSLS){
        muxselectsideTOF(TOFSLS);
        uint16_t leftRead = tofSL.readRangeContinuousMillimeters();


        if (tofSL.timeoutOccurred() || leftRead > 2000 || leftRead == 0) {
        return(200);
        } else {
        return (leftRead / 10);
        }
    }else if(port == TOFSRS){
        muxselectsideTOF(TOFSRS);
        uint16_t rightRead = tofSR.readRangeContinuousMillimeters();


        if (tofSR.timeoutOccurred() || rightRead > 2000 || rightRead == 0) {
            return(200);
        } else {
            return (rightRead / 10);
        }
    }else{
        return 0.0;
    }

}