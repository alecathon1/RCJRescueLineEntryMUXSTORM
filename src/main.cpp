#include <Arduino.h>
#include "common.hpp"

#include "linetracing.hpp"
#include "obstacle.hpp"
#include "autocal.hpp"
#include "imucode.hpp"
#include "tofs.hpp"


const byte trig = 17;
const byte echo = 16;

Motor FRmotor = {11,10};
Motor FLmotor = {9, 8};
Motor BRmotor = {14,15};
Motor BLmotor = {12,13};

char buff[100];

// char buff[100];
void setup() {
  Serial.begin(115200);
  delay(2000);

  Serial.println("Starting up");
  delay(500);
  pinMode(enc_a, INPUT);
  pinMode(enc_b, INPUT);
  attachInterrupt(digitalPinToInterrupt(enc_b), enc_update, RISING);

  pinMode(trig, OUTPUT);
  pinMode(echo, INPUT);

  pinMode(20, INPUT);
  pinMode(21, INPUT);

  initWire(4, 5);
  initWire1(6,7);


  initOLED();
  display.clearDisplay();
  display.setCursor(0,0);

  display.print("OLED GOOD");

  Serial.println("PLEASE BE ALL GOOD");

  delay(500);



  tcaselect(lsensors.mux_channel);
  initColor();
  tcaselect(rsensors.mux_channel);
  initColor();
  muxselectsideTOF(msensors.mux_channel);
  initColorWire1();

   initIMU();

  display.setCursor(0,8);

  display.print("imu GOOD");




  // move(50,50);
  // delay(2000);
  // move (70,-70);
  // delay(500);
  // move(-70,70);
  // delay(500);
  // move(-50,-50);
  // delay(2000);
  // move(0,0);

muxselectTOF(TOFRS);
  tofR.setTimeout(500);

  if(tofR.init()==0){
    display.setCursor(0, 24);
    display.print("TofRS failed");
    display.display();
    while(1) delay(100);
  }
  display.setCursor(0,24);
  display.print("TOFRS ok");
  tofR.startContinuous();
  // display.clearDisplay();
  // display.print("Everything is good");

  muxselectTOF(TOFLS);
  tofL.setTimeout(500);
  if(tofL.init()==0){
    display.setCursor(0, 32);
    display.print("TofLS failed");
    display.display();
    while(1) delay(100);
  }
  display.print("TOFLS ok");
  tofL.startContinuous();

  display.setCursor(0, 32);
    display.print("TofLS GOOD");
  display.display();

    muxselectTOF(TOFMS);
  tofM.setTimeout(500);
  if(tofM.init()==0){
    display.setCursor(0, 40);
    display.print("TofMS failed");
    display.display();
    while(1) delay(100);
  }
  display.setCursor(0, 40);
  display.print("TOFM ok");
  tofM.startContinuous();
display.setCursor(0, 48);
  muxselectsideTOF(TOFSLS);
  tofSL.setBus(&Wire1);
  tofSL.setTimeout(500);
  if(tofSL.init()==0){
    display.setCursor(0, 48);
    display.print("TofSLS failed");
    display.display();
    while(1) delay(100);
  }
  display.print("TOFSLS ok");
  tofSL.startContinuous();


display.setCursor(0, 56);
  muxselectsideTOF(TOFSRS);
  tofSR.setBus(&Wire1);
  tofSR.setTimeout(500);
  if(tofSR.init()==0){
    display.print("TofSRS failed");
    display.display();
    while(1) delay(100);
  }
  display.print("TOFSR ok");
  tofSR.startContinuous();
  delay(2000);
// ||||||||||||||||||||||||| SETTINGS |||||||||||||||||||||||||||||||||

//callibrate to map 
//values 
  if(MABEL && CAL){
    cal_val m_val = autocal();
    LowL = m_val.r_lowL;
    HighL = m_val.r_highL; 
    LowR = m_val.r_lowR;
    HighR = m_val.r_highR;

    kp = 1.2; // was 1.4 average: 0.35;turns 0.8 for going up, 0.4 going down 2 is normal
    kd = 0.8; // slowing down before turn
    ki = 0.8;
    target_val = 0; //drift left = too high, drift right = too low
    lsilv = HighL+700;
    rsilv = HighR+700;

  leftThresh = (HighL + LowL) / 2;
  rightThresh = (HighR + LowR) / 2;
  }

  else if(MABEL){
    LowL = 504;
    HighL = 1009;
    LowR = 489;
    HighR = 749;


    kp = 1.5; // was 1.4 average: 0.35;turns 0.8 for going up, 0.4 going down 2 is normal
    kd = 0.8; // slowing down before turn
    ki = 0.8;
    target_val = 0; //drift left = too high, drift right = too low
    lsilv = HighL+700;
    rsilv = HighR+700;
    leftThresh = (HighL + LowL) / 2;
    rightThresh = (HighR + LowR) / 2;
    middleThresh = (2100+460)/2;
  }

  else if(DIPPER && CAL){
    cal_val d_val = autocal();
    LowL = d_val.r_lowL;
    HighL = d_val.r_highL; 
    LowR = d_val.r_lowR;
    HighR = d_val.r_highR;


    kp = 0.8; // average: 0.35;turns 0.8 for going up, 0.4 going down 2 is normal
    kd = 0.8; // slowing down before turn
    ki = 0.8;
    target_val = 0;
    lsilv = HighL+700;
    rsilv = HighR+700;
 
  leftThresh = (HighL + LowL) / 2;
  rightThresh = (HighR + LowR) / 2;
  }

  else{ //dipper
    LowL = 480;
    HighL = 1300; 
    LowR = 620;
    HighR = 2000;

    
    kp = 1.4; // average: 0.35;turns 0.8 for going up, 0.4 going down 2 is normal
    kd = 0; // slowing down before turn
    ki = 0;
    target_val = 0;
    lsilv = HighL+700;
    rsilv = HighR+700;
 
  leftThresh = (HighL + LowL) / 2;
  rightThresh = (HighR + LowR) / 2;
  
  }
  int updirections = getZOrient();
//||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||||
  while (digitalRead(20))
  {
  display.clearDisplay();

  display.setCursor(0,0);
  if(DIPPER){
    display.print("DIPPER PRESS GP20");
  }else{
    display.print("MABEL PRESS GP20");
  }
  getColor();
  


  // lsensors.c = map(constrain(lsensors.c, LowL, HighL), LowL, HighL, 0, 100);
  // rsensors.c = map(constrain(rsensors.c, LowR, HighR), LowR, HighR, 0, 100);
  int mappedLC = map(constrain(lsensors.c, LowL, HighL),LowL,HighL, 0, 100);
  int mappedRC = map(constrain(rsensors.c, LowR, HighR), LowR, HighR, 0, 100);


  display.setCursor(0,8);
  sprintf(buff, "mlc: %d, lc: %d", mappedLC, lsensors.c);
  display.print(buff);


  display.setCursor(0,16);
  sprintf(buff, "mrc: %d, rc: %d", mappedRC, rsensors.c);
  display.print(buff);
  
  display.setCursor(0,24);
  char buff[100];
  sprintf(buff, "diff: %d", mappedLC-mappedRC);
  display.print(buff);

  // display.setCursor(0,32);
  // display.print("IMU stuff:");

  // display.print(updirections-getZOrient());
  display.setCursor(0,32);
  sprintf(buff, "mc: %d", msensors.c);
  display.print(buff);

  display.setCursor(0,48);
 // sprintf(buff, "TSL: %.1f, TSR: %.1f", tofsSL(), tofsSR());
 sprintf(buff, "horizontal: %f", getYOrient());
  display.print(buff);

  display.setCursor(0,56);
  Serial.println(getZOrient());
  sprintf(buff, "updirect: %f", getZOrient());
  display.print(buff);



  display.display();
  // TOFS testing
  


  // float rratio = rsensors.g/rsensors.r;
  // display.print (rsensors.r);

  // display.setCursor(0,24);
  // display.print("LG:");
  // // float lratio = lsensors.g/lsensors.r;
  // display.print(lsensors.g);

  // display.setCursor(0,32);
  // display.print("LR:");
  // // float lratio = lsensors.g/lsensors.r;
  // display.print(lsensors.r);


 //left g/r = 1.9
 //right g/r = 1.4
  
   
    display.display();
  }

  tone(22, 300, 50);
  delay(500);
 }

void loop() {
  float updir = getZOrient();
  lineTracing();
  if(updir > -5 && updir < 5){
    obstacle();
  }
}



// display.setCursor(0, 8);
// sprintf(buff, "g/r = %f", (float)g / r);
// display.print(buff);
// display.display();

// uint16_t r, g, b, c;
// tcaselect(0);
// apds.getColorData(&r, &g, &b, &c);
// display.clearDisplay();
// display.setCursor(0, 0);
// char buff[100];
// sprintf(buff, "g/r = %f", (float)g / r);
// display.print(buff);
// display.display();

//  obstacle();
//  lineTracing();

// display.clearDisplay();
// display.setCursor(0, 0);
// display.print("l c green");
// display.display();



// display.clearDisplay();
// display.setCursor(0, 0);
// display.print("dist: ");
// display.print(distance);
// display.display();

// tcaselect(rsensors.mux_channel);
// uint16_t r, g, b, c;




// apds.getColorData(&r, &g, &b, &c);


// display.clearDisplay();


// if ((float)g / r > rsensors.gr_ratio) {
//   display.setCursor(0, 0);
//   display.print("GREEN");
//   tone(22, 400, 200);
//   delay(500);
// }




// if (c > rsensors.threshold) {
//   display.setCursor(0, 16);
//   display.print("WHITE");
// } else {
//   display.setCursor(0, 32);
//   display.print("BLACK");
// }


// display.display();