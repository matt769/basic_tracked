#ifndef MOTORS_H
#define MOTORS_H

#include<Arduino.h>

enum class MotorDirection {
  Forward,
  Backward
};

class Motor {
  public:
    Motor(uint8_t pinDir, uint8_t pinPwm, bool reverse = false);
    void setPwmValue(uint8_t newPwm);
    void setDir(MotorDirection newDir);
    void setDirAndPwmValue(MotorDirection newDir, uint8_t newPwm);
    void setDirAndPwmValue(int16_t signedPwm); 

  private:
    const uint8_t pinDir;
    const uint8_t pinPwm;
    MotorDirection direction;
    MotorDirection directionPrev;
    uint8_t pwmValue;
    uint8_t pwmValuePrev;
    bool flipDir = false;
    void init();
    void update();
};


#endif
