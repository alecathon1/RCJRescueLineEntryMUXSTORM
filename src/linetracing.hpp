void lineTracing();
void normalLineTrace();
void leftRight(bool);
extern bool victim;
extern bool wall;
extern bool obstacleDetected; 
extern float kp; // average: 0.35;turns 0.8 for going up, 0.4 going down 2 is normal
extern float kd; // slowing down before turn
extern float ki;
extern int target_val;
extern int lsilv;
extern int rsilv;