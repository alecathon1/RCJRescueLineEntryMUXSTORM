#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "Adafruit_APDS9960.h"
#include <Adafruit_BNO055.h>
#include <VL53L0X.h>
#include <bits/stdc++.h>

#define TCAADDR 0x70


#define TOFRS 0
#define TOFLS 1
#define TOFMS 3
#define TOFSRS 2
#define TOFSLS 0

enum rcjColor{
  black,white,green,red,silver,unsknown
};


extern bool MABEL;
extern bool DIPPER;
extern bool CAL;

extern bool BATTERY_NEW;

struct color_sensor_values{
 int mux_channel;
 double gr_ratio;
 double threshold;
 uint16_t r,g,b,c;
 rcjColor calcColor(uint16_t r,uint16_t g,uint16_t b,uint16_t c);
};


struct cal_val {
    int r_lowL; 
    int r_lowR;
    int r_highL; 
    int r_highR;
};

extern color_sensor_values lsensors;
extern color_sensor_values rsensors;
extern color_sensor_values msensors;

struct Motor {
 uint8_t fpin;         // forwards pin
 uint8_t rpin;         // reverse pin
 void speed(int val);  // function setting speed
};


// functions for moving
extern Motor FRmotor;
extern Motor FLmotor;
extern Motor BRmotor;
extern Motor BLmotor;
//TOFS
extern VL53L0X tofL, tofR, tofM, tofSL, tofSR;
extern uint16_t TOFblDist;
extern uint16_t TOFbrDist;
extern uint16_t TOFmDist;
extern uint16_t TOFsidelDist;
extern uint16_t TOFsiderDist;

// subsection: encoders
extern float wheeb;
extern float wheed;
extern volatile int64_t encoders;
extern const uint8_t enc_a;
extern const uint8_t enc_b;
void enc_update();
extern float encPerDeg;

// int cmap(int, int, int, int, int);
void move(int, int, float);


void initWire(int, int);


// // distance shenanigans
float getDist();
extern const byte trig;
extern const byte echo;


// oled display death
extern Adafruit_SSD1306 display;
void initWire(int, int);
void initOLED();


// color crazy
void initColor();
void initColorWire1();
extern Adafruit_APDS9960 apds;


extern int Lblack;
extern int Lwhite;


extern int Rblack;
extern int Rwhite;

extern int LowL;
extern int HighL;
extern int LowR;
extern int HighR;

extern int leftThresh;
extern int rightThresh;
extern int middleThresh;

extern bool leftorright;

extern uint16_t r, g, b, c;
extern uint16_t r2, g2, b2, c2;


// multiplexer madness
void tcaselect(uint8_t i);

void move(int, int);


extern Adafruit_BNO055 bno;

//IMU stuff
void initIMU();
float getZOrient();
float getXOrient();
float getYOrient();
void leftNinety();
void uTurn();
void rightNinety();

void leftFortyFive();
void rightFortyFive();
void rightFifteen();
void leftFifteen();
void realign();

void obstacleBack();


void getColor();

void pingUSS();
void leftRight(bool leftorright);

void obstacleRoom2();

void muxselectTOF(uint8_t);
void tofs();
void initTOF();
float tofsL();
float tofsR(); 
float tofsM();
void muxselectsideTOF(uint8_t port);
void tofsside();
void initWire1(int SDA, int SCL);
float tofsSL();
float tofsSR();
float tofsSpriority(int port);