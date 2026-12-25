#include "common.hpp"
Adafruit_SSD1306 display(128, 64, &Wire, -1);
Adafruit_APDS9960 apds;
Adafruit_APDS9960 apds1;
int bnoID = 55;
int bnoADDR = 0x28;
Adafruit_BNO055 bno(bnoID,bnoADDR);
VL53L0X tofL, tofR, tofM, tofSL, tofSR;
uint16_t TOFbrDist;
uint16_t TOFsiderDist;
uint16_t TOFblDist;
uint16_t TOFsidelDist;
uint16_t TOFmDist;

bool MABEL = true;
bool DIPPER = false;
bool CAL = true;

bool BATTERY_NEW = false;

int LowL, HighL; 
int leftThresh;
int rightThresh;
int middleThresh;
int LowR, HighR;
int lsilv, rsilv;

// const byte trig = 17;
// const byte echo = 16;

// rcjColor color_sensor_values::calcColor(uint16_t r,uint16_t g,uint16_t b,uint16_t c){
//   if(c >= threshold){
//     return white;
//   }
//   if(c <= threshold){
//     return black;
//   }
//   double gr;
//   gr = double (g)/r;

//   if(gr >= gr_ratio){
//     return green;
//   }
//   else if(r >= ){
//     return red;
//   }
//   return unknown;
// };

uint16_t r, g, b, c;

color_sensor_values lsensors = {3, 1.26, 2359}; // left
color_sensor_values rsensors = {2, 1.21, 2913}; // right
color_sensor_values msensors = {1, 1.21, 2913};

int cmap(int val, int olow, int ohigh, int mlow, int mhigh)
{
  return constrain(map(val, olow, ohigh, mlow, mhigh), mlow, mhigh);
}


// speed function for setting motor speed 
void Motor::speed(int val)
{
  int map_speed = cmap(abs(val), 0, 100, 0, 160);
  Serial.println(map_speed);
  // check if its forward or reverse
  if (val > 0)
  {
    analogWrite(fpin, map_speed);
    analogWrite(rpin, 0);
  }
  else
  {
    analogWrite(fpin, 0);
    analogWrite(rpin, map_speed);
  }
}


float wheed = 6.4;
float wheeb = 7.5;
volatile int64_t encoders = 0;
const uint8_t enc_a = 18;
const uint8_t enc_b = 19;
float encPerDeg = (960 * wheeb) / (360 * wheed);
// interrupt function for encoders
void enc_update()
{
  if (digitalRead(enc_a) == HIGH)
    encoders--;
  else
    encoders++;
}


void move(int rightSpeed, int leftSpeed, float seconds)
{
  BRmotor.speed(rightSpeed);
  FRmotor.speed(rightSpeed);
  BLmotor.speed(leftSpeed);
  FLmotor.speed(leftSpeed);
  delay(seconds * 1000);
  return;
}


float distance;
float getDist()
{
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  // wait for it to come back
  float duration = pulseIn(echo, HIGH, 5830);
  // calculate distance
  if (duration == 0) distance = 200;
  else distance = (duration * 0.0343) / 2.0;
  return distance;
}


void initWire(int SDA, int SCL)
{
  Wire.setSDA(SDA);
  Wire.setSCL(SCL);
  Wire.begin();
}

void initWire1(int SDA, int SCL)
{
  Wire1.setSDA(SDA);
  Wire1.setSCL(SCL);
  Wire1.begin();
}


void initOLED()
{
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3D))
  {
    Serial.println("SSD1306 allocation failed");
    for(;;); // don't proceed, loop forever
  }
  // start by clearing the buffer

  display.setTextSize(1); // draw 1x-scale text
  display.setTextColor(SSD1306_WHITE);
  display.clearDisplay();
}


void initColor()
{
  if (apds.begin(20, APDS9960_AGAIN_16X) == 0)
  {
    Serial.println("APDS allocation failed");
    display.clearDisplay();
    display.setCursor(0, 0);
    display.print("COLOR FAILED");
    display.display();
    while (1)
      delay(10);
  }
  // after allocation, enable color sensing
  apds.enableColor(true);
}
void initColorWire1()
{
  if (apds1.begin(20, APDS9960_AGAIN_16X,57U,&Wire1) == 0)
  {
    Serial.println("APDS allocation failed");
    display.clearDisplay();
    display.setCursor(0, 0);
    display.print("COLOR FAILED");
    display.display();
    while (1)
      delay(10);
  }
  // after allocation, enable color sensing
  apds1.enableColor(true);
}

//imu
void initIMU()
{
  if(bno.begin(OPERATION_MODE_IMUPLUS) == 0){
    display.clearDisplay();
    display.setCursor(0, 0);
    display.println("IMU FAILED");
    display.display();
    while(1);
  }

 
  Serial.begin(115200);
  delay(2000);
}


void tcaselect(uint8_t i)
{
  if (i > 7)
    return;
  Wire.beginTransmission(TCAADDR);
  Wire.write(1 << i);

  // check the return value of
  // the message completion
  int ret = Wire.endTransmission();

  if (ret != 0)
  {
    Serial.print("Mux error:");
    Serial.println(ret);
    while (1)
      delay(10);
  }
}


void move(int Lspeed, int Rspeed)
{
  BRmotor.speed(Rspeed);
  FRmotor.speed(Rspeed);
  BLmotor.speed(Lspeed);
  FLmotor.speed(Lspeed);
}


void getColor()
{
  tcaselect(lsensors.mux_channel);
  apds.getColorData(&lsensors.r, &lsensors.g, &lsensors.b, &lsensors.c);
  tcaselect(rsensors.mux_channel);
  apds.getColorData(&rsensors.r, &rsensors.g, &rsensors.b, &rsensors.c);
  muxselectsideTOF(msensors.mux_channel);
  apds1.getColorData(&msensors.r, &msensors.g, &msensors.b, &msensors.c);

}


float USSdistance;

void pingUSS(){
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  float duration = pulseIn(echo, HIGH, 5830);

  if (duration == 0) {
    USSdistance = 200;
  }
  else {
    USSdistance = (duration * 0.0343) / 2.0;
  }
}


void leftRight(bool leftorright) {
  if (leftorright) leftNinety();
  else rightNinety();
}


//TOF stuff
void initTOF()
{
  //TOFR
  muxselectTOF(TOFRS);
  tofR.setTimeout(20);

  if(tofR.init()==0){
    display.clearDisplay();
    display.print("TofRS failed");
    while(1) delay(100);
  }
  display.print("TOFRS ok");
  tofR.startContinuous();
  display.clearDisplay();
  display.print("Everything is good");
  //TOFL
  muxselectTOF(TOFLS);
  tofL.setTimeout(20);
  if(tofL.init()==0){
    display.clearDisplay();
    display.print("TofLS failed");
    while(1) delay(100);
  }
  display.clearDisplay();
  display.print("TOFLS ok");
  tofL.startContinuous();
}