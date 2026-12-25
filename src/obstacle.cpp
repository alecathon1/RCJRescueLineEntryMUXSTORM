#include "obstacle.hpp"
#include "common.hpp"
#include "linetracing.hpp"
const float objDia = 12.0; //usually 8, changed bc object is big 
const float stopDist = 7.0;
const float innerDia = (stopDist*2) + objDia;
const float outerDia = innerDia + (100*2);
const int outerSpeed = 100;
const int innerSpeed  = (innerDia/(outerDia)) * outerSpeed;



void obstacleRoom2() {
  leftRight(leftorright);
  int originX = getXOrient();
  tofs();
  long long starttime = millis();
  while ((TOFblDist > 20 && TOFbrDist > 20) && (getXOrient() != (((originX+180))%360)) && millis()-starttime <5000) {
    tofs();
    if (leftorright) {
      move(outerSpeed,innerSpeed);
      move(innerSpeed, outerSpeed);
    }
    if ((lsensors.g/lsensors.r) > 1.7 || (rsensors.g/rsensors.r) > 1.7){
      victim = true;
      obstacleDetected = false;
      break;
  }
  }
  move(0,0);
  if(!victim) leftRight(leftorright);
}


void obstacle() {

  // lsensors.c = map(constrain(lsensors.c, LowL, HighL), LowL, HighL, 0, 100);
  // rsensors.c = map(constrain(rsensors.c, LowR, HighR), LowR, HighR, 0, 100);

  

 float distance = getDist();
 float tofdistance = std::min({tofsM(),tofsR(),tofsL()});


  // float innerDia = 24;
  // float outerDia = 54;
  // int outerSpeed = 30;
  // float innerSpeed = (innerDia / outerDia) * outerSpeed;

  //float enc_target = (((innerDia * 960)/(outerDia * 360)) * 460);
  //encoders = 0;
  if (distance <= stopDist || tofdistance <= 2) { //object within 7cm???
    display.clearDisplay();
    display.setCursor(0, 0);
    display.print("THIS IS DOING OBSTACLE AVOIDANCEEE!!!!!");
    
    display.setCursor(0, 8);
    display.print(outerDia);

    display.display();
    //turn 90
    move(-30,-30);
    delay(700);
    leftNinety();
    // while (encoders < enc_target){
    //     move(-60,60);
    //     display.clearDisplay();
    //     display.setCursor(0, 8);
    //     display.print(encoders);
    //     display.display();
    // }
    // encoders = 0;
 
    getColor();


      move(outerSpeed,innerSpeed);
      delay(2000);

      while(rsensors.c > rightThresh && lsensors.c > leftThresh){
  
        getColor();

        display.clearDisplay();
        display.setCursor(0, 0);
        display.print(rsensors.c);
        display.setCursor(0, 8);
        display.print(lsensors.c);
        display.display();

      }
    //turn 90
  //  encoders = 0;

encoders = 0;
  while (encoders > ((960 / (wheed * PI)) * -5)){
    display.clearDisplay();
    display.setCursor(0,0);
    display.print("Num i want: ");
    display.print(((960 / (wheed * PI)) * 5));

    display.setCursor(0,8);
    display.print("Num i at: ");
    display.print(encoders);

    move (-30,-30);
  }
  obstacleBack();

    // while (rsensors.c > 15 && lsensors.c > 15){
      
    //   tcaselect(lsensors.mux_channel);
    //   apds.getColorData(&lsensors.r, &lsensors.g, &lsensors.b, &lsensors.c);
    //   tcaselect(rsensors.mux_channel);
    //   apds.getColorData(&rsensors.r, &rsensors.g, &rsensors.b, &rsensors.c);


    //     // display.clearDisplay();
    //     // display.setCursor(0, 8);
    //     // display.print(encoders);
    //     // display.display();
    // }
    // encoders = 0;
      // tone(22, 400, 200);
    }
  }

    // while (rsensors.c > 15 && lsensors.c > 15){
      
    //   tcaselect(lsensors.mux_channel);
    //   apds.getColorData(&lsensors.r, &lsensors.g, &lsensors.b, &lsensors.c);
    //   tcaselect(rsensors.mux_channel);
    //   apds.getColorData(&rsensors.r, &rsensors.g, &rsensors.b, &rsensors.c);


    //     // display.clearDisplay();
    //     // display.setCursor(0, 8);
    //     // display.print(encoders);
    //     // display.display();
    // }
    // encoders = 0;
      // tone(22, 400, 200);
    
 