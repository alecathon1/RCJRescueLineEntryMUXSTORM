#include "imucode.hpp"
#include "common.hpp"

#include <Arduino.h>
#include <Adafruit_BNO055.h>
#include <math.h>

sensors_event_t sensorData;
float Xdirection;
float updirection;
float rolldirection;


float getXOrient(){
  bno.getEvent(&sensorData);
  Xdirection = sensorData.orientation.x;
  return Xdirection;
}


float getZOrient(){
  bno.getEvent(&sensorData);
  updirection = sensorData.orientation.z;
  int counter=0;
  while(updirection == -0.0625){
    bno.getEvent(&sensorData);
    updirection = sensorData.orientation.z;
    if(counter == 120) break;
    counter++;
  }
  return updirection;
}

float getYOrient(){
  bno.getEvent(&sensorData);
  rolldirection = sensorData.orientation.y;
  return rolldirection;
}

void leftFortyFive(){
 getXOrient();
  float currXdir = Xdirection;
  float targetXdir;
  if((currXdir -45.0) < 0.0){
      targetXdir = (currXdir -45.0)+360.0;
  }
  else{
    targetXdir = (currXdir -45.0);
  }
 
  while((currXdir-targetXdir) < -1 || (currXdir-targetXdir) > 1){
    currXdir = Xdirection;
    move(-50,50);
 
    getXOrient();
    delay(10);
  }
    move(0,0);
  delay(100);
}


void leftNinety() {
  getXOrient();
  float currXdir = Xdirection;
  float targetXdir;
  if((currXdir -90.0) < 0.0){
      targetXdir = (currXdir -90.0)+360.0;
  }
  else{
    targetXdir = (currXdir -90.0);
  }
 
  while((currXdir-targetXdir) < -1 || (currXdir-targetXdir) > 1){
    currXdir = Xdirection;
    move(-50,50);
 
    getXOrient();
    delay(10);
  }
    move(0,0);
  delay(100);
}

void leftFifteen() {
  getXOrient();
  float currXdir = Xdirection;
  float targetXdir;
  if((currXdir -15.0) < 0.0){
      targetXdir = (currXdir -15.0)+360.0;
  }
  else{
    targetXdir = (currXdir -15.0);
  }
 
  while((currXdir-targetXdir) < -1 || (currXdir-targetXdir) > 1){
    currXdir = Xdirection;
    move(-50,50);
 
    getXOrient();
    delay(10);
  }
    move(0,0);
  delay(100);
}

void obstacleBack(){
   getXOrient();
  float currXdir = Xdirection;
  float targetXdir;
  if((currXdir -90.0) < 0.0){
      targetXdir = (currXdir -90.0) + 360.0;
  }
  else{
    targetXdir = (currXdir -90.0);
  }
 
  while((currXdir-targetXdir) < -1 || (currXdir-targetXdir) > 1){
    currXdir = Xdirection;
    move(-50,100);
 
    getXOrient();
    delay(10);
  }
  move(-30,-30);
  delay(300);
}

void uTurn() {
  getXOrient();
  float currXdir = Xdirection;
  float targetXdir;
  if((currXdir -90.0) < 0.0){
      targetXdir = (currXdir -180.0)+360.0;
  }
  else{
    targetXdir = (currXdir -180.0);
  }
  while((currXdir-targetXdir) < -1 ||  (currXdir-targetXdir) > 1){
    currXdir = Xdirection;
    move(-70,70);
    getXOrient();
    delay(10);
  }
  move(0,0);
  delay(100);
}


void rightNinety() {
  getXOrient();
  float currXdir = Xdirection;
  float targetXdir = fmod((currXdir + 90.0),360.0);
  float error;
 
  getXOrient();

  error = fmod((targetXdir - Xdirection + 540.0),360.0) - 180.0;

  while (error < -1 || error > 1) {
    getXOrient();
    move(50,-50);
    error = fmod((targetXdir - Xdirection + 540.0),360.0) - 180.0;
  }

  move(0,0);
  delay(100);
}
void rightFortyFive() {
  getXOrient();
  float currXdir = Xdirection;
  float targetXdir = fmod((currXdir + 45.0),360.0);
  float error;
 
  getXOrient();

  error = fmod((targetXdir - Xdirection + 540.0),360.0) - 180.0;

  while (error < -1 || error > 1) {
    getXOrient();
    move(50,-50);
    error = fmod((targetXdir - Xdirection + 540.0),360.0) - 180.0;
  }

  move(0,0);
  delay(100);
}


void realign() {
  getXOrient();
  float currXdir = Xdirection;
  float targetXdir = fmod((currXdir + 280.0),360.0);
  float error;
 
  getXOrient();

  error = fmod((targetXdir - Xdirection + 540.0),360.0) - 180.0;

  while (error < -1 || error > 1) {

  getColor();
  lsensors.c = map(constrain(lsensors.c, LowL, HighL), LowL, HighL, 0, 100);
  rsensors.c = map(constrain(rsensors.c, LowR, HighR), LowR, HighR, 0, 100);


    display.clearDisplay();
    display.setCursor(0,0);
    display.print("left sensor: ");
    display.print(lsensors.c);
    

    if(lsensors.c < 25){
      break;
    }

    display.display();

    getXOrient();
    move(60,-60);
    error = fmod((targetXdir - Xdirection + 540.0),360.0) - 180.0;
  }

  move(0,0);
  delay(100);
}