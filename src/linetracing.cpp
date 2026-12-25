#include "linetracing.hpp"
#include "common.hpp"
#include "imucode.hpp"

#define PID 1
bool ramp = 0;

const int N = 10;
int error_store[N] = {0};
int ix = 0;
int counter = 0;
int spiral;
int storedRight=0;
int storedLeft=0;
bool leftorright = true;
bool obstacleDetected = false;
bool victim = false;
bool wall = false;
bool bottomRamp = false;
bool topRamp = false;
int target_speed = 55;
  
bool blackFlag = 0;
int theCount = 0;


float kp; // average: 0.35;turns 0.8 for going up, 0.4 going down 2 is normal
float kd; // slowing down before turn
float ki;
int target_val;



void IMUfollow(int currDir, int goalDir) {
  int error = goalDir - currDir;
  if (error > 180) error -= 360;
  if (error < -180) error += 360;

  int turnSpeed = 30;
  if (error > 5) {
    move(turnSpeed, -turnSpeed);
    while (getXOrient() != goalDir) {
      // wait until the robot is facing the goal direction
    }
  } else if (error < -5) {
    move(-turnSpeed, turnSpeed);
    while (getXOrient() != goalDir) {
      // wait until the robot is facing the goal direction
    }
  }
  else {
    move(30,30);
  }

}


void normalLineTrace()
{
  getColor();
  display.clearDisplay();
  display.setCursor(0,0);
  display.print("normal linetrace");
  display.display();
  // lsensors.c = map(constrain(lsensors.c, LowL, HighL), LowL, HighL, 0, 100);
  // rsensors.c = map(constrain(rsensors.c, LowR, HighR), LowR, HighR, 0, 100);

  if (lsensors.c > leftThresh && rsensors.c > rightThresh)
  {
    move(50, 50);
  }
  else if (lsensors.c < leftThresh && rsensors.c > rightThresh)
  {
    move(15, 35);
  }
  else if (lsensors.c > leftThresh && rsensors.c < rightThresh)
  {
    move(35, 15);
  }
  else{
    move(35,35);
  }
}

void normalLineTracedown()
{
 
  getColor();
  display.clearDisplay();
  display.setCursor(0,0);
  display.print("normal linetrace");
  display.display();
  // lsensors.c = map(constrain(lsensors.c, LowL, HighL), LowL, HighL, 0, 100);
  // rsensors.c = map(constrain(rsensors.c, LowR, HighR), LowR, HighR, 0, 100);

  float roll = getYOrient();
  

  if(lsensors.c < leftThresh && rsensors.c > rightThresh)
  {
    move(15, 25);
  }
  
  else if(lsensors.c > leftThresh && rsensors.c < rightThresh)
  {
    move(25, 15);
  }
  else if(lsensors.c > leftThresh && rsensors.c > rightThresh && msensors.c < middleThresh)
  {
    move(30, 30);
  }
 else{
    move(30,30);
  }
}


void lineTracing()
{
  // reset (customize values)

  encoders = 0;
  char buff[100];
  // check sensors
  tcaselect(lsensors.mux_channel);
  apds.getColorData(&lsensors.r, &lsensors.g, &lsensors.b, &lsensors.c);
  tcaselect(rsensors.mux_channel);
  apds.getColorData(&rsensors.r, &rsensors.g, &rsensors.b, &rsensors.c);
  // if(lsensors.c > 95 && rsensors.c > 95) {
  //   move(30,30);
  // }

  bool room2 = false;
  if (lsensors.c > lsilv || rsensors.c > rsilv)
  {
    move(0, 0);
    room2 = true;
  }

  lsensors.c = map(constrain(lsensors.c, LowL, HighL), LowL, HighL, 0, 100);
  rsensors.c = map(constrain(rsensors.c, LowR, HighR), LowR, HighR, 0, 100);
  // lsensors.c = map(lsensors.c, LowL, HighL, 0, 100);
  // rsensors.c = map(rsensors.c, LowR, HighR, 0, 100);

  int storedRight = 0;
  int storedLeft = 0;
  float updirect = getZOrient();
  float rolldirection = getYOrient();

  // abs(rolldirection) > 15

  //  if(updirect < -10){
  //    tone(22,200,100);
  //    blackFlag = 0;

  //    getColor();
  //   if (lsensors.c > leftThresh && rsensors.c > rightThresh) {
  //     move(25,25);
  //   }
  //   else if(lsensors.c < leftThresh && rsensors.c > rightThresh){
  //    move(10,30);
  //   }
  //   else if(lsensors.c > leftThresh && rsensors.c < rightThresh){
  //    move(30,10);
  //  }
  //   updirect = getZOrient();
  // }

  if (updirect > 15)
  { // going up a ramp
    // tone(22, 500, 100);
    normalLineTrace();

    updirect = getZOrient();
    rolldirection = getYOrient();
    topRamp=true;
  }
  else if (updirect < -11){
        ramp = 1;
        getColor();
        normalLineTracedown();
        updirect = getZOrient();
        bottomRamp = true;
    }
  else if (ramp == 1 && updirect > -5 && updirect != -0.0625)
      {

        encoders = 0;
        tone(22, 260, 100);
        delay(150);
        tone(22, 296, 100);
        delay(150);
         tone(22, 332, 100);
        delay(150);
         tone(22, 400, 100);
        delay(150);

        while (encoders < ((960 / (wheed * PI)) * 3))
        {
          move(30, 30);
          display.clearDisplay();
          display.setCursor(0, 0);
          display.print("Encoders:");
          display.print(encoders);
          display.display();
        }

        // leftFortyFive();
       // realign();
        bottomRamp = false;
        getColor();
        lsensors.c = map(constrain(lsensors.c, LowL, HighL), LowL, HighL, 0, 100);
        rsensors.c = map(constrain(rsensors.c, LowR, HighR), LowR, HighR, 0, 100);

        while (lsensors.c < 40)
        {
          move(-45, 45);
          getColor();
          lsensors.c = map(constrain(lsensors.c, LowL, HighL), LowL, HighL, 0, 100);
          rsensors.c = map(constrain(rsensors.c, LowR, HighR), LowR, HighR, 0, 100);
        }


        ramp = 0;
      }
      else if(topRamp && updirect < 5){
        topRamp = false;
      }
    

  else
  {
    // PID line trace
    if (PID && !bottomRamp)
    {
      int pastError = 0;
      // target value left - right (after pressing GP20!!!)
      // lower means drifting right, higher means drifting left
       //-5 if it doesn't work
      int current_val = lsensors.c - rsensors.c;
      int error = current_val - target_val;
      int errorChange = error - pastError;
      int totalError = pastError + error;

      if (abs(error) < 15)
      {
        totalError = 0;
      }

      // adjustment knobs
     
      // error check
      float delta = (error * kp) + (errorChange * kd) + (totalError * ki);
      // movement

      // if (error > target_val - 20){
      //   move (30,30);
      // }
      error_store[ix] = error;
      error_store[ix++];
      ix %= N;
      display.clearDisplay();

      display.setCursor(0, 0);
      display.print(counter);

      display.clearDisplay();

      display.setCursor(0, 8);
      display.print("R: ");
      display.print(rsensors.c);

      display.setCursor(0, 16);
      display.print("L: ");
      display.print(lsensors.c);

      display.setCursor(0, 24);
      display.print("Diff: ");
      display.print(lsensors.c - rsensors.c);

      display.setCursor(0, 40);
      display.print("error");
      display.print(error);

      // display.setCursor(0,32);
      display.setCursor(0, 32);
      display.print("RT");
      display.print(rightThresh);

      display.setCursor(0, 48);
      display.print("theCount");
      display.print(theCount);

      display.setCursor(0, 56);
      display.print("imu:");
      display.print(updirect);

      display.display();
      // if(abs(error) > 20){
      //   storedLeft = 30+(delta*2);
      //   storedRight = 30-(delta*2);
      // }

      if (theCount >= 50)
      {
        theCount = 0;
        blackFlag = 1;
        // tone(22, 800, 100);
      }
      else
      {
        theCount++;
      }
      display.clearDisplay();
      display.setCursor(0, 0);
      display.print("done counting");


      

      if (target_speed + delta < target_speed - delta){
        if(abs(target_speed + delta) > target_speed - delta){
          while(1){
            move(0,0);
          }
        }
      }
      // if (error < 10){
      //   move(target_speed, target_speed);
      //   display.clearDisplay();
      //   display.setCursor(0,0);
      //   display.print("GOING STRAIGHTTT");
      //   display.display();
      // }

      if (!(lsensors.c < 15 && rsensors.c < 15))
      {
        move(target_speed + delta, target_speed - delta);

        //  display.clearDisplay();
        //  display.setCursor(0,0);
        //  display.print("normal");
      }
      else if (blackFlag == 1 && abs(updirect) < 5)
      { // double black
        theCount = 0;
        blackFlag = 0;
        tone(22, 330, 1000);
        
        move(0, 0);
        int max = error_store[0];

        for (int i = 1; i < N; i++)
        {
          if (abs(max) < abs(error_store[i]))
          {
            max = error_store[i];
          }
        }
        display.clearDisplay();
        display.setCursor(0, 0);
        display.print(max);
        display.clearDisplay();
        display.setCursor(0, 8);
        display.print("dblack"); 
        display.setCursor(0, 16);
        display.print(delta);
        display.display();
        // delay(6000);
        move(0, 0);
        delay(200);

        if (max > 0){
          move(25 + (max * kp * 15), 25 - (max * kp * 15));
        }
        else{
         move(25 + (max * kp * 15), 25 - (max * kp * 15));
        }

        realign();

        getColor();
        lsensors.c = map(constrain(lsensors.c, LowL, HighL), LowL, HighL, 0, 100);
        rsensors.c = map(constrain(rsensors.c, LowR, HighR), LowR, HighR, 0, 100);

        while (lsensors.c < 40)
        {
          move(-45, 45);
          getColor();
          lsensors.c = map(constrain(lsensors.c, LowL, HighL), LowL, HighL, 0, 100);
          rsensors.c = map(constrain(rsensors.c, LowR, HighR), LowR, HighR, 0, 100);
        }

        ramp = 0;


        //  move(25 + (max * kp * 10), 15 - (max * kp *10));

        // if (max<0){ //double black
        //  move(30 + delta, 30 - delta);
        // } // left

        // else  {
        //   move(30 - (2*max), 30 + (4*max));
        // } //right

        // move(30 + (delta * 2), 30 - (delta * 2)); //speed
        // BRmotor.speed(storedRight - (delta*2));
        // FRmotor.speed(storedRight - (delta*2));
        // BLmotor.speed(storedLeft + (delta*2));
        // FLmotor.speed(storedLeft + (delta*2));
        delay(500);

        // delay(200);
        //   move(15,30);
      }

      else
      { // fake double black!!!
        move(55 + delta, 55 - delta);

        display.clearDisplay();
        display.setCursor(0, 0);
        display.print("double black is outside of the counter");
        display.setCursor(0, 8);
        display.print("I am going to do normal linetracing");

        display.display();
      }
      pastError = error;
      counter++;
    }

    else
    {
      // if else line trace
      display.clearDisplay();
      display.setCursor(0, 8);
      display.print("R ");
      display.print(rsensors.c);
      display.setCursor(0, 16);
      display.print("L ");
      display.print(lsensors.c);
      display.display();
    }
  }
// if (room2){
 
//   for (int i = 0; i < 70; i+= 10)
//   {
//     for (int j =0; j<4; j++) {
//     while(getDist() > (5 + i)){
//       move(50,50);
//     }
//     move(0,0);
//     rightNinety();
//   }
//   }
// }


 if (room2)
  {
    display.clearDisplay();
    display.setCursor(0,8);            
    display.print("room2...");
    display.display();
    move(80,80);
    delay(1500);

    move(0,0);
    delay(200);
    tofs();
    leftNinety();
    tofs();
    if (TOFmDist < 20){
      leftorright = false;
      
    }
    else rightNinety();
    
    // if (leftorright) {
    //   tofs();
    //   while (TOFblDist > 10 || TOFbrDist > 10) {
    //   tofs();
    //   move(-30,30);
    // }
    // }
    // else {
    //   tofs();
    //   while (TOFblDist > 10 || TOFbrDist > 10) {
    //     tofs();
    //   move(30,-30);
    // }
    // }
    // move(0,0);
    // if (leftorright) leftNinety();
    // else rightNinety();
    // int startPos = getXOrient();
    // int goalDir;
    display.clearDisplay();
    display.setCursor(0,8);            
    display.print("obstacle...");
    display.display();
    for (int i = 0; i<2; i++) {
      for (spiral = 0; spiral < 70; spiral+=20)
      {
        for (int j = 0; j < 4; j++){
        // goalDir = (startPos + (j*90))%360;
        victim = false;
        obstacleDetected = false;
        wall = true;
        tofs();
        if(spiral > 40) spiral = 0;
        while(((TOFmDist > 15 + spiral) || (TOFbrDist > 15 + spiral) || (TOFblDist > 15 + spiral)) && !victim)
        {
          tofs();
          getColor();
          //IMUfollow(getXOrient(), goalDir);
          move(80,80);

          int tofdistances[] = {TOFblDist,TOFmDist,TOFbrDist};
          int detectionCount = 0;
          for(int m = 0; m < 3; m++){
              tofs();
              if(tofdistances[m] < 4){
                
                detectionCount++;
              }
          }
          if (detectionCount > 0 && detectionCount < 3 ) {
          //if (TOFblDist > 20 + spiral || TOFbrDist > 20 + spiral) {
            tone(22,700,1000);
            obstacleDetected = true;
            wall = false;
            break;
          }
          
          display.clearDisplay();
          display.setCursor(0,16); 
          sprintf(buff, "TOFl: %.2f", tofsL());           
          display.print(buff);
          display.setCursor(0,24); 
          sprintf(buff, "TOFm: %.2f", tofsM());           
          display.print(buff);
          display.setCursor(0,32); 
          sprintf(buff, "TOFr: %.2f", tofsR());           
          display.print(buff);
          display.display();

          if (((lsensors.g/lsensors.r) > 1.7) || ((rsensors.g/rsensors.r) > 1.7 || (msensors.g/msensors.r) > 1.7)) {
           move(0,0);
           delay(500);
            victim = true;
          }
        }
        // turn sideways to check for obstacles/victims
        move(0,0);
        if (!victim) {
          tofs();
          move (50,-50);
          delay(400);
          move(0,0);
          tofs();
  // if open space it is an obstacle/victim
        int tofdistances[] = {TOFblDist,TOFmDist,TOFbrDist};
          int detectionCount = 0;
          for(int m = 0; m < 3; m++){
              if(tofdistances[m] < 5 || tofdistances[m] > 199){
                detectionCount++;
              }
          }
          if (detectionCount > 0 && detectionCount < 3 || getDist() < 8) {
            obstacleDetected = true;
            wall = false;
            //turn back to align
            if (obstacleDetected) {
              move(-50,50);
              delay(400);
              move(0,0);
            }
        }
      
        //check the other direction
        else {
          move(-50,50);
          delay(800);
          move(0,0);
          tofs();
          //if open space obstacle/victim is there
          int tofdistances[] = {TOFblDist,TOFmDist,TOFbrDist};
          int detectionCount = 0;
          for(int m = 0; m < 3; m++){
              tofs();
              if(tofdistances[m] < 5 || tofdistances[m] > 199){
                
                detectionCount++;
              }
          }
          if (detectionCount > 0 && detectionCount < 3 || getDist() < 8) {
          //if (TOFblDist > 20 + spiral || TOFbrDist > 20 + spiral) {
            obstacleDetected = true;
            wall = false;
          }
          //realign to original direction
          if (obstacleDetected) {
            move(50,-50);
            delay(400);
            move(0,0);
            tofs();
          }
        }
        //realign if wall and turn correctly
        if (wall) {
          display.clearDisplay();
          display.setCursor(0,8);          
          display.print("wall turning...");
          display.display();
          move(50,-50);
          delay(400);
          move(0,0);
          delay(500);
          leftRight(leftorright);
          display.clearDisplay();
            display.setCursor(0,8);
            display.print("finished turnign...");
            display.display();
          wall = true;
        }
          //do code to check for either obstacle or victim
          else if (obstacleDetected) {
            display.clearDisplay();
            display.setCursor(0,8);
            display.print("obstacle...");
            display.display();
            getColor();
            if ((lsensors.g/lsensors.r) > 1.7 || (rsensors.g/rsensors.r) > 1.7 || (msensors.g/msensors.r) > 1.7)
            {
            move(0,0);
           delay(5000);
              victim = true;
              obstacleDetected = false;
            }
            
            //move back a little to give space and do obstacle avoidance
            if (obstacleDetected)
            {
              tone(22, 300, 100);
              move(-100,-100);
              delay(500);
              move(0,0);
              //obstacleRoom2();
              tofs();
              spiral = 0;
              while (TOFbrDist > 15 && TOFblDist > 15) {
                tofs();
                move(50,50);
                getColor();
                if(rsensors.c > 8000 || lsensors.c > 8000){
                  delay(1000);
                  uTurn();

                }
                
                if ((lsensors.g/lsensors.r) > 1.7 || (rsensors.g/rsensors.r) > 1.7 || (msensors.g/msensors.r) > 1.7)
                {
               move(0,0);
               delay(5000);
              
                  victim = true;
                  obstacleDetected = false;
                  break;
                }
              }
            }
          }
      }
          //do this when victim is true  
          if (victim){
            display.clearDisplay();
            display.setCursor(0,0);            
            display.print("victim...");
            display.display();
            tone(22, 100, 500);
            tofs();
            move(-50,-50);
            delay(300);
            move(0,0);
            tofs();
            long long start = millis();
            bool timeout = false;
            while ((TOFblDist > 20 && TOFbrDist > 20)&& (!timeout) && !(TOFmDist < 10 || TOFmDist > 199)){
              if(millis()-start > 30000){
                display.clearDisplay();
                display.setCursor(0,0);
                display.print("I exited because no find victim");
                display.display();
                timeout = true;
                victim = false;
                tone(22, 100, 500);
                tone(22, 200, 500);
                tone(22, 100, 500);
                tone(22, 300, 500);
              }

              tofs();
               display.clearDisplay();
                display.setCursor(0,0);            
                display.print("victim...");
                display.display();
                display.setCursor(0,8);           
                display.print("Searching...");
                display.setCursor(0,16); 
                sprintf(buff, "TOFl: %d", TOFblDist);           
                display.print(buff);
                display.setCursor(0,24); 
                sprintf(buff, "TOFm: %d", TOFmDist);           
                display.print(buff);
                display.setCursor(0,32); 
                sprintf(buff, "TOFr: %d", TOFbrDist);           
                display.print(buff);
                display.display();
              move(50,-50);
            }

            while(!(TOFblDist > TOFmDist+10 && TOFbrDist > TOFmDist+10 && TOFmDist < 30)){
              tofs();
                if(TOFblDist < 15){
                  move(-80,80);
                  delay(100);
                }
                else if(TOFbrDist < 15){
                  move(80,-80);
                  delay(100);
                }
              display.clearDisplay();
               display.setCursor(0,0);            
            display.print("victim...");
            display.display();
              display.setCursor(0,8);           
                display.print("Aligning...");
                display.setCursor(0,16); 
                sprintf(buff, "TOFl: %d", TOFblDist);           
                display.print(buff);
                display.setCursor(0,24); 
                sprintf(buff, "TOFm: %d", TOFmDist);           
                display.print(buff);
                display.setCursor(0,32); 
                sprintf(buff, "TOFr: %d", TOFbrDist);           
                display.print(buff);
                display.display();
               
            }
            //grab
            move(80,-80);
            delay(300);
            
            move(80,80);
            delay(500);
            // while((TOFblDist > 20 ))
            // {
            //   tofs();
            //   move(30,-20);
            // }
            // move(0,0);
            // delay(1000);

            // while((TOFbrDist > 20)){
            //   tofs();
            //   move(-20,30);
            // }

            // move(-30,30);
            // delay(300);
            tofs();

          while((TOFblDist > 15 ||  TOFbrDist > 15) || (TOFblDist == 0 || TOFbrDist == 0))
            {
              tofs();


              display.clearDisplay();
               display.setCursor(0,0);            
              display.print("found victim...");
              display.setCursor(0,8);
                display.setCursor(0,16); 
                sprintf(buff, "TOFl: %d", TOFblDist);           
                display.print(buff);
                display.setCursor(0,24); 
                sprintf(buff, "TOFm: %d", TOFmDist);           
                display.print(buff);
                display.setCursor(0,32); 
                sprintf(buff, "TOFr: %d", TOFbrDist);           
                display.print(buff);
                display.display();
            
    
              move(50,50);
              delay(10);
            }
            move(0,0);
            delay(500);




          int targetTOFsensor;
          if(leftorright){
            targetTOFsensor = TOFSRS;
          }
          else{
            targetTOFsensor = TOFSLS;
          }
          //wall find
          while(tofsSpriority(targetTOFsensor) > 20){
            if(leftorright){
              move(-50,50);
            }
            else{
              move(50,-50);
            }
            delay(10);
          }
          move(0,0);
          delay(500);
          //searching for black       

          while(msensors.c > middleThresh){ //(lsensors.c > leftThresh && rsensors.c > rightThresh &&
          //if(!victim) break; 
            display.clearDisplay();
            display.setCursor(0,0);
            display.print ("lsensor");
            display.print(lsensors.c);

            display.setCursor(0,8);
            display.print("rsensor");
            display.print(rsensors.c);
            display.display();
             display.setCursor(0,16);            
            display.print("victim...");
            display.display();

            tofs();
            while ((TOFblDist > 20) || (TOFbrDist > 20)){
              getColor();
              if(tofsSpriority(targetTOFsensor) > 50){
                move(80,80);
              }
              else if(tofsSpriority(targetTOFsensor) > 5){
                if(leftorright){
                 move(80,50);
                }
                else{
                  move(50,80);
              }
              
              }
              else if(tofsSpriority(targetTOFsensor) < 5){
                if(leftorright){
                 move(50,80);
                }
                else{
                  move(80,50);
              }
              }
               else if(rsensors.c > rsilv || lsensors.c > rsilv){
                delay(1000);
                uTurn();

            }
            else{
                move(50,50);
              }
              tofs();
              
            }


            tone(22,500,500);
            getColor();
            if(rsensors.c > rsilv || lsensors.c > rsilv){
              delay(1000);
              uTurn();

            }
            delay(1000);
            getColor();

            if(rsensors.c > rsilv || lsensors.c > rsilv){
    
              delay(1000);
              uTurn();

            }
            tofs();
            
            getColor();
            //victim drop off
            if(lsensors.c < leftThresh || rsensors.c < rightThresh || msensors.c < middleThresh)
              {

                tone(22, 200, 100);
                delay(150);
                tone(22, 400, 100);
                delay(150);
                tone(22, 600, 100);
                delay(150);
                tone(22, 500, 100);
                delay(150);
                tone(22, 300, 100);
                delay(150);

                display.clearDisplay();
            
                display.setCursor (0,0);
                display.print("mc:");
                display.print(msensors.c);
                
                display.setCursor (0,8);
                display.print("lc:");
                display.print(lsensors.c);

                display.setCursor (0,16);
                display.print("rc:");
                display.print(rsensors.c);
                display.display();

                tone(22,900, 100);
                move(-100,-100);
                delay(2000);
                victim = false;
                tone(22, 100, 500);
                tone(22, 200, 500);
                tone(22, 100, 500);
                tone(22, 300, 500);
                break;
              }

            leftRight(leftorright);
            tofs();
            getColor();
            if(lsensors.c < leftThresh || rsensors.c < rightThresh || msensors.c < middleThresh)
              {

                
                tone(22, 800, 100);
                delay(150);
                tone(22, 600, 100);
                delay(150);
                tone(22, 300, 100);
                delay(150);
                tone(22, 500, 100);
                delay(150);
                tone(22, 900, 100);
                delay(150);

                display.clearDisplay();
            
                display.setCursor (0,0);
                display.print("mc:");
                display.print(msensors.c);
                
                display.setCursor (0,8);
                display.print("lc:");
                display.print(lsensors.c);

                display.setCursor (0,16);
                display.print("rc:");
                display.print(rsensors.c);
                display.display();

                tone(22,900, 100);
                move(-100,-100);
                delay(2000);
                victim = false;
                tone(22, 100, 500);
                tone(22, 200, 500);
                tone(22, 100, 500);
                tone(22, 300, 500);
                break;
              }
            
            }
            move(0,0);
            display.clearDisplay();
            display.setCursor(0,0);
            display.println("done with victim");
            display.display();
            delay(1000);
            rightNinety();
          }
          
      }
      }
    }
  }
}