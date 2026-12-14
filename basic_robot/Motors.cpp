#include "Motors.h"


Motor::Motor(const uint8_t pinDir, const uint8_t pinPwm, bool reverse): pinDir(pinDir), pinPwm(pinPwm), flipDir(reverse) {
  init();
};


void Motor::init() {
  pwmValue = 0;
  pwmValuePrev = 1; // to force a write in update function()
  direction = MotorDirection::Forward;
  directionPrev = MotorDirection::Backward; // to force a write in update function()
  pinMode(pinDir, OUTPUT);
  pinMode(pinPwm, OUTPUT);
  update();
}

void Motor::setPwmValue(uint8_t newPwm) {
  pwmValue = newPwm;
  update();
}

void Motor::setDir(MotorDirection newDir){
  direction = newDir;
  update();
}

void Motor::setDirAndPwmValue(MotorDirection newDir, uint8_t newPwm) {
  pwmValue = newPwm;
  direction = newDir;
  update();
}

void Motor::setDirAndPwmValue(int16_t signedPwm){
  MotorDirection newDir;
  if(signedPwm >= 0){
    newDir = MotorDirection::Forward;
  }
  else if (signedPwm < 0){
    newDir = MotorDirection::Backward;
  }
  uint8_t newPwm = constrain(abs(signedPwm), 0, 255);
  setDirAndPwmValue(newDir, newPwm);
}

void Motor::update() {
  if (pwmValue != pwmValuePrev) {
    analogWrite(pinPwm, pwmValue);
  }
  
  if (direction != directionPrev) {
    uint8_t directionMod;
    if (flipDir) {
      directionMod = 1 - (uint8_t)direction;
    }
    else {
      directionMod = (uint8_t)direction;
    }
    digitalWriteFast(pinDir, directionMod);
  }
  
  pwmValuePrev = pwmValue;
  directionPrev = direction;
}
