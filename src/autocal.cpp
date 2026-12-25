#include "autocal.hpp"
#include "common.hpp"


cal_val autocal() {
    int f_lowL, f_lowR, f_highL, f_highR;
    char buff[100];

    display.clearDisplay();

    display.setCursor(0,8);
    display.print("put on white");

    display.display();
    
    delay(5000);
    
    getColor();

    f_highL = lsensors.c;
    f_highR = rsensors.c;

    display.clearDisplay();
    display.setCursor(0,8);
    display.print("put on black");
    
    display.display();
    delay(5000);

    getColor();
    f_lowL = lsensors.c;
    f_lowR = rsensors.c;

    display.clearDisplay();
    display.setCursor(0,0);
    sprintf(buff, "LowL:%d,LowR:%d", f_lowL, f_lowR);
    display.print(buff);

    display.setCursor(0,8);
    sprintf(buff, "HighL:%d,HighR:%d", f_highL, f_highR);
    display.print(buff);
    display.display();

    delay(5000);

    return cal_val{f_lowL, f_lowR, f_highL, f_highR};
}