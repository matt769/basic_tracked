#include <Arduino.h>
#include <avr/io.h>
#include <avr/interrupt.h>

 // Expects the transmitter is running the code here: https://github.com/matt769/2017-10_Transmitter_v2
#include "Receiver.h"
// TODO not adding much value - review
#include "Motors.h"
#include "led.h"
// https://github.com/matt769/arduino_pid
#include <PID.h>

enum class TurnDirection {
  None,
  Left,
  Right
};

enum class RobotDirection {
  Forward,
  Backward
};

enum class InputConversionMode {
  DirectToPWM,
  SetTrackSpeeds
};

enum class ActiveInput {
  Radio,
  Serial,
  None
};


// Status LEDs
constexpr uint8_t pinLedNoReceiver = 8; // RED: solid = not receiving anything, blinking = receiving
constexpr uint8_t pinLedArmed = 7; // BLUE: solid = armed, blinking = not armed
constexpr uint8_t pinLedModeDirection = 9; // YELLOW: solid = forward, blinking = backwards

Led ledRedReceiving(pinLedNoReceiver);
Led ledBlueArmed(pinLedArmed);
Led ledYellowModeDirection(pinLedModeDirection);

// State
TurnDirection turnDirection = TurnDirection::None;
RobotDirection robotDirection = RobotDirection::Forward;
InputConversionMode current_input_conversion_mode = InputConversionMode::DirectToPWM;
ActiveInput input_source = ActiveInput::Serial;

// Motors
constexpr uint8_t pinDir1 = 38;
constexpr uint8_t pinPwm1 = 37;
constexpr uint8_t pinDir2 = 36;
constexpr uint8_t pinPwm2 = 35;

Motor motorLeft(pinDir1, pinPwm1);
Motor motorRight(pinDir2, pinPwm2);

MotorDirection requestedMotorDirectionLeft = MotorDirection::Forward;
MotorDirection requestedMotorDirectionRight = MotorDirection::Forward;
uint8_t requestedMotorPWMLeft = 0;
uint8_t requestedMotorPWMRight = 0;

constexpr uint8_t kLowThrottleLimit = 30;
constexpr uint8_t kStickDeadzone = 8; // on either side of centre
constexpr uint8_t kStickCentre = 127;
constexpr uint8_t kThrottleMax = 250;

// Receiver
constexpr uint8_t pinRadioCE = 25;  // RF24 enable
constexpr uint8_t pinRadioCSN = 26; // SPI Chip Select
Receiver receiver(pinRadioCE, pinRadioCSN);
uint32_t receiverLast = 0;
constexpr uint32_t receiverFreq = 50;
bool newRxData;

// Control inputs
uint8_t input_throttle = 0;
uint8_t input_yaw = kStickCentre;
RobotDirection input_direct_direction = RobotDirection::Forward;
InputConversionMode new_input_conversion_mode = InputConversionMode::DirectToPWM;

// Encoders
constexpr uint8_t pinEncoderIntL = 18; // S1 (orange)
constexpr uint8_t pinEncoderOtherL = 17; // S2 (green)
constexpr uint8_t pinEncoderIntR = 16; // S1 (orange)
constexpr uint8_t pinEncoderOtherR = 15; // S2 (green)
volatile int32_t encCountLeft = 0;
volatile int32_t encCountRight = 0;

float trackSpeedLeftAbs, trackSpeedRightAbs;

int32_t encoderTicksIncLeft;
int32_t encoderTicksIncRight;


// PIDs
// Track speeds are in millimetres per second
uint32_t lastCalculateSpeeds = 0;
constexpr uint32_t pidPeriodSpeeds = 50; // milliseconds (e.g. 20ms -> 50Hz)

float leftTrackSpeedSetpoint = 0, leftTrackSpeedOutput;
float rightTrackSpeedSetpoint = 0, rightTrackSpeedOutput;
float leftKp = 0.0, leftKi = 1.0f, leftKd = 0;
float rightKp = 0.0, rightKi = 1.0f, rightKd = 0;

PID pidLeftTrackSpeed(&trackSpeedLeftAbs, &leftTrackSpeedOutput, &leftTrackSpeedSetpoint, leftKp, leftKi, leftKd, DIRECT);
PID pidRightTrackSpeed(&trackSpeedRightAbs, &rightTrackSpeedOutput, &rightTrackSpeedSetpoint, rightKp, rightKi, rightKd, DIRECT);

// Robot measurements
constexpr int32_t driveSprocketRadius = 21; // mm
constexpr float driveSprocketCircumference = 2.0 * PI * (float)driveSprocketRadius; // mm
constexpr int32_t pulsesPerMotorRotation = 2;
constexpr int32_t gearRatio = 75;
constexpr float distancePerPulse = driveSprocketCircumference / (float)(pulsesPerMotorRotation * gearRatio); // mm
constexpr float distanceBetweenTracks = 211.0; // mm
constexpr uint16_t maxSpeedTicksPerSecond = 360; // observation
constexpr float maxVelocity = (float)maxSpeedTicksPerSecond * distancePerPulse;
constexpr uint16_t minSpeedTicksPerSecond = 90; // roughly num ticks at throttle min
constexpr float minVelocity = (float)minSpeedTicksPerSecond * distancePerPulse;
// e.g. 1 pulse within the measurement period (currently pidPeriodSpeeds) = X mm/ms
constexpr float pulsePerPeriodToSpeed = (float)distancePerPulse / (float)pidPeriodSpeeds;
// assume 1 track going at max and one at min
constexpr float maxTurnAngularVelocity = (maxVelocity - minVelocity) / distanceBetweenTracks;
// for pivoting, is it reasonable to calculate like this?
constexpr float maxPivotAngularVelocity = 2.0f*maxVelocity / distanceBetweenTracks;
constexpr float kFF = 255.0f / maxVelocity; // rough conversion from speed to PWM: approx pwm = desired speed * kFF

// Debug
uint32_t debugFreq = 1000;
uint32_t lastDebug;;


// **************************************************************************************
// ************************************  SETUP  *****************************************
// **************************************************************************************

void setup() {
  // TODO add serial to desktop for debugging
  Serial.begin(115200);
  Serial.println(F("Begin setup"));

  ledRedReceiving.setup();
  ledBlueArmed.setup();
  ledYellowModeDirection.setup();

  ledRedReceiving.solid();
  ledBlueArmed.blink(250,250);
  ledYellowModeDirection.blink(900,100);

  ledRedReceiving.update();
  ledBlueArmed.update();
  ledYellowModeDirection.update();

  // Radio alternative SPI pins
  SPI.setSCK(27);

  // IMU alternative SPI pins
  SPI1.setSCK(20);
  SPI1.setMISO(5);
  SPI1.setMOSI(21);

  // Radio setup
  receiver.setup();
  receiver.setAckBattery(7); // report full battery (to stop controller battery light flashing a lot)

  // Encoder setup
  setupEncoders();

  // PIDs
  pidLeftTrackSpeed.SetSampleTime(pidPeriodSpeeds);
  pidRightTrackSpeed.SetSampleTime(pidPeriodSpeeds);
  pidLeftTrackSpeed.SetOutputLimits(0, 30);   // PWM
  pidRightTrackSpeed.SetOutputLimits(0, 30);   // PWM
  // start disabled (consistent with default mode 'DirectToPWM')
  pidLeftTrackSpeed.SetMode(0);
  pidRightTrackSpeed.SetMode(0);

  // initialise all timing variables
  uint32_t timeNow = millis();
  lastCalculateSpeeds = timeNow;
  lastDebug = timeNow;

  Serial.println(F("Setup complete"));
}


// **************************************************************************************
// ************************************  LOOP  ******************************************
// **************************************************************************************

void loop() {

  if (millis() - lastDebug >= debugFreq) {
    // stuff here
    // printTrackInfo()
    // receiver.printPackage(&Serial);
    // Serial.print(receiver.getControlBit(2));Serial.println(receiver.getControlBit(3));
    lastDebug += debugFreq;
  }

  if (millis() - receiverLast >= receiverFreq) {
    receiverLast += receiverFreq;
    newRxData = receiver.checkForNewData(); 
    if (newRxData) {
      if (input_source != ActiveInput::Radio) {
          input_source = ActiveInput::Radio; // override any other input
          shutdownMotors();
          Serial.println(F("Change to radio input"));
          // TODO any required clean up for other inputs
          // We don't provide any way to get out of it currently
      }
      if (!receiver.armed()) {
        receiver.armingProcedure();
        if (receiver.armed()) {
          Serial.println(F("Radio armed"));
          ledBlueArmed.solid();
        }
      }
    }
    newRxData = false;
  }

  if (!receiver.checkHeartbeat()) {
    if (receiver.armed()) {
      receiver.disarm();
      shutdownMotors();
      ledBlueArmed.blink(250,250);
      ledRedReceiving.solid();
      Serial.println(F("Radio disarmed"));
    }

  } else {
    ledRedReceiving.blink(100,100);
  }

  // although this is at 'pid' frequency, we'll do most things here, even if not using the pids
  uint32_t pidLoopDiff = millis() - lastCalculateSpeeds;
  if (pidLoopDiff >= pidPeriodSpeeds) {
    measureTrackSpeeds();
    if (receiver.armed() || input_source == ActiveInput::Serial) {

      if (receiver.armed()) {
        getControlInputRadio(); // throttle, yaw, direction
      } // else input_source == ActiveInput::Serial and we've already processed converted the serial data to the input variables
        
      // Regardless of source, we now process whatever the input variables have been set to
      handleModeChange();
      if (current_input_conversion_mode == InputConversionMode::DirectToPWM) {
        convertInputDirectlyToPWMDir();
      } else if (current_input_conversion_mode == InputConversionMode::SetTrackSpeeds) {
        convertInputToTrackSpeeds();
        calculatePidCorrection();
      } else {
        Serial.println(F("Unknown input mode"));
        shutdownMotors();
      }
      updateMotors();
    }
    lastCalculateSpeeds += pidPeriodSpeeds;
  }

  if (input_source == ActiveInput::Serial && Serial.available()) {
      const uint8_t c = Serial.read();
      getControlInputSerial(c);
  }


  // call each time through, very short
  ledRedReceiving.update();
  ledBlueArmed.update();
  ledYellowModeDirection.update();

} // Loop


// **************************************************************************************
// ******************************  SETUP FUNCTIONS  *************************************
// **************************************************************************************

// INTERRUPTS
// Because the interrupts are set to trigger on CHANGE we need to find out whether it was rising or falling
// So just read the pin again, if it's high, then it was rising
// In one direction, both pins will be the same level, and in the other they'll be the opposite
// And it'll be flipped for the left and right motors given their placement
// Easiest to just run the tracks in both directions and see how it behaves
void incrementCounterL() {
  if (digitalReadFast(pinEncoderIntL) == digitalReadFast(pinEncoderOtherL)) {
    encCountLeft += 1;
  }
  else {
    encCountLeft -= 1;
  }
}

void incrementCounterR() {
  if (digitalReadFast(pinEncoderIntR) != digitalReadFast(pinEncoderOtherR)) {
    encCountRight += 1;
  }
  else {
    encCountRight -= 1;
  }
}

void setupEncoders() {
  pinMode(pinEncoderIntL, INPUT);
  pinMode(pinEncoderOtherL, INPUT);
  pinMode(pinEncoderIntR, INPUT);
  pinMode(pinEncoderOtherR, INPUT);
  attachInterrupt(digitalPinToInterrupt(pinEncoderIntL), incrementCounterL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(pinEncoderIntR), incrementCounterR, CHANGE);
}


// **************************************************************************************
// *******************************  HANDLE INPUT  ***************************************
// **************************************************************************************

void getControlInputRadio() {
  input_throttle =receiver.getThrottle();
  input_yaw = receiver.getYaw();
  new_input_conversion_mode = receiver.getControlBit(2) == 0 ? InputConversionMode::SetTrackSpeeds : InputConversionMode::DirectToPWM;
  input_direct_direction = receiver.getControlBit(3) == 0 ? RobotDirection::Forward : RobotDirection::Backward;
}

void getControlInputSerial(uint8_t c) {
  constexpr uint8_t inc = 10;
  constexpr uint8_t throttleCap = 255 - inc;
  constexpr uint8_t yawLeftCap = inc;
  constexpr uint8_t yawRightCap = 255 - inc;
  if (c == 'w' && input_throttle < throttleCap) {
        input_throttle += inc;
      } else if (c == 's' && input_throttle >= inc) {
        input_throttle -= inc;
      } else if (c == 'a' && input_yaw > yawLeftCap) {
        input_yaw -= inc;
      } else if (c == 'd' && input_yaw < yawRightCap) {
        input_yaw += inc;
      } else if (c == 'f') {
        input_direct_direction = RobotDirection::Forward;
      } else if (c == 'b') {
        input_direct_direction = RobotDirection::Backward;
      } else if (c == 'x') {
        input_throttle = 0;
        input_yaw = kStickCentre;
      } else {
        // ignore
      }

      // TODO parse multi-char messages?

      // Serial.print(c);
      // Serial.print('\t');
      // Serial.print(input_throttle);
      // Serial.print('\t');
      // Serial.print(input_yaw);
      // Serial.print('\n');
}

void handleModeChange() {
  if (new_input_conversion_mode == current_input_conversion_mode) {
    return;
  }

  if (new_input_conversion_mode == InputConversionMode::DirectToPWM) {
    if (input_direct_direction == RobotDirection::Forward) {
      ledYellowModeDirection.blink(900,100);
    } else {
      ledYellowModeDirection.blink(100, 900);
    }
    pidLeftTrackSpeed.SetMode(0);
    pidRightTrackSpeed.SetMode(0);
  } else if (new_input_conversion_mode == InputConversionMode::SetTrackSpeeds) {
    ledYellowModeDirection.solid();
    pidLeftTrackSpeed.SetMode(1);
    pidRightTrackSpeed.SetMode(1);
  }
  current_input_conversion_mode = new_input_conversion_mode;
}


void convertInputDirectlyToPWMDir() {
  robotDirection = input_direct_direction;

  uint8_t throttle = input_throttle;
  if (abs(throttle) <= kLowThrottleLimit) {
    throttle = 0;
  }
  int16_t yawDifferential = (int16_t)input_yaw - kStickCentre;
  if (abs(yawDifferential) <= kStickDeadzone) {
    yawDifferential = 0;
    turnDirection = TurnDirection::None;
  }
  if (yawDifferential < 0) {
    turnDirection = TurnDirection::Left;
  }
  else if (yawDifferential > 0) {
    turnDirection = TurnDirection::Right;
  }
  float yawDifferentialPC = abs((float)yawDifferential) / (float)kStickCentre;

  // TURN
  uint8_t leftPWM = 0;
  uint8_t rightPWM = 0;
  if (throttle > 0) {
    if (robotDirection == RobotDirection::Forward) {
      requestedMotorDirectionLeft = MotorDirection::Forward;
      requestedMotorDirectionRight = MotorDirection::Forward;
    }
    else if (robotDirection == RobotDirection::Backward) {
      requestedMotorDirectionLeft = MotorDirection::Backward;
      requestedMotorDirectionRight = MotorDirection::Backward;
    }

    if (turnDirection == TurnDirection::None) {
      leftPWM = throttle;
      rightPWM = throttle;
    }
    else if (turnDirection == TurnDirection::Left) {
      leftPWM = (uint8_t)(min((float)throttle * (1.0 - yawDifferentialPC), 255.0));
      rightPWM = (uint8_t)(min((float)throttle * (1.0 + yawDifferentialPC), 255.0));
    }
    else if (turnDirection == TurnDirection::Right) {
      leftPWM = (uint8_t)(min((float)throttle * (1.0 + yawDifferentialPC), 255.0));
      rightPWM = (uint8_t)(min((float)throttle * (1.0 - yawDifferentialPC), 255.0));
    }
  }

  // PIVOT
  else if (throttle == 0 && yawDifferential != 0) {
    if (turnDirection == TurnDirection::Left) {
      requestedMotorDirectionLeft = MotorDirection::Backward;
      requestedMotorDirectionRight = MotorDirection::Forward;
    }
    else if (turnDirection == TurnDirection::Right) {
      requestedMotorDirectionLeft = MotorDirection::Forward;
      requestedMotorDirectionRight = MotorDirection::Backward;
    }
    uint8_t pivotPWM = (uint8_t)((float)kThrottleMax * yawDifferentialPC);
    leftPWM = pivotPWM;
    rightPWM = pivotPWM;
  }
  else {
    leftPWM = 0;
    rightPWM = 0;
  }

  if (leftPWM < kLowThrottleLimit) leftPWM = 0;
  if (rightPWM < kLowThrottleLimit) rightPWM = 0;

  requestedMotorPWMLeft = leftPWM;
  requestedMotorPWMRight = rightPWM;
}

void convertInputToTrackSpeeds() {
  // vl/vr - left/right track velocity, w - angular velocity, L - distance between tracks
  // vl = v + w * L * 0.5
  // vr = v - w * L * 0.5

  uint8_t throttle = input_throttle;
  if (abs(throttle) <= kLowThrottleLimit) {
    throttle = 0;
  }
  int16_t yawDifferential = (int16_t)input_yaw - kStickCentre;

  // Negate stick value so that anti-clockwise rotation is positive
  const float yawDifferentialProportion = -(float)yawDifferential / (float)kStickCentre;
  const float desiredAngularVelocity = yawDifferentialProportion * maxTurnAngularVelocity;
  const float throttleProportion = (float)throttle / 255.0f;
  const float desiredVelocity = throttleProportion * maxVelocity;

  // we can't reach max of both
  // option A - modify W to achieve V
  // option B - modify V to achieve W <-- do this one

  // if both were achievable we can calculate directly from W and V
  // but if not, let's do it in 2 parts (which is fine because the contributions are fully separable)

  // and because we'll prioritise W, let's add that term first
  float vr = desiredAngularVelocity * distanceBetweenTracks * 0.5;
  float vl = - desiredAngularVelocity * distanceBetweenTracks * 0.5;
  // with velocity = 0, we naturally get a pivot

  // now let's add as much of V as we can
  vr += desiredVelocity;
  vl += desiredVelocity;

  // if either is over the max, reduce both by that amount
  // which (if we've measured everything right) shouldn't affect the turning speed i.e. W
  const float vr_over = vr - maxVelocity;
  const float vl_over = vl - maxVelocity;
  const float over = max(vl_over, vr_over);
  if (over > 0) {
    vr -= over;
    vl -= over;
  }

  // NOTE we haven't handled the case where the track speed ends up in the stick deadzone
  // and this might be a problem if we have a PID on it too

  // now set motor direction and estimated duty cycle from the track speeds
  // TODO bad name, maybe directionMotorLeft / Right ?
  if (vl >= 0) {
    requestedMotorDirectionLeft = MotorDirection::Forward;
  } else {
    requestedMotorDirectionLeft = MotorDirection::Backward;
  }
  if (vr >= 0) {
    requestedMotorDirectionRight = MotorDirection::Forward;
  } else {
    requestedMotorDirectionRight = MotorDirection::Backward;
  }

  // The sign is capture by the direction now, remove it before converting to PWM
  // kFF gives us roughly the PWM for a desired speed, we'll add a correction later
  // TODO bad name - maybe basePWMLeft/Right' ?
  requestedMotorPWMLeft = (uint8_t)min(abs(vl) * kFF, 255.0f);
  requestedMotorPWMRight = (uint8_t)min(abs(vr) * kFF, 255.0f);

  // also remove sign so that the PID can work on speed alone (maybe we carry over accumulated speed error through direction changes)
  leftTrackSpeedSetpoint = fabs(vl); 
  rightTrackSpeedSetpoint = fabs(vr);

}

void calculatePidCorrection() {
  pidLeftTrackSpeed.Compute(false);
  pidRightTrackSpeed.Compute(false);

  // Don't apply correction below min duty cycle
  float leftTrackSpeedOutputMod = requestedMotorPWMLeft != 0 ? leftTrackSpeedOutput : 0.0f;
  float rightTrackSpeedOutputMod = requestedMotorPWMRight != 0 ? rightTrackSpeedOutput : 0.0f;
  
  // clamp
  // TODO I think there's a 'clamp' function
  requestedMotorPWMLeft = (uint8_t)constrain((float)requestedMotorPWMLeft + leftTrackSpeedOutputMod, 0.0f, 255.0f);
  requestedMotorPWMRight = (uint8_t)constrain((float)requestedMotorPWMRight + rightTrackSpeedOutputMod, 0.0f, 255.0f);
}

void updateMotors() {
  motorLeft.setDir(requestedMotorDirectionLeft);
  motorRight.setDir(requestedMotorDirectionRight);
  motorLeft.setPwmValue(requestedMotorPWMLeft);
  motorRight.setPwmValue(requestedMotorPWMRight);
}

void shutdownMotors() {
  motorLeft.setPwmValue(0);
  motorRight.setPwmValue(0);
  // ensure future updates don't start the motors up again
  requestedMotorPWMLeft = 0;
  requestedMotorPWMRight = 0;
  // and to be safe, reset all the inputs
  input_throttle = 0;
  input_yaw = kStickCentre;
  input_direct_direction = RobotDirection::Forward;
  new_input_conversion_mode = InputConversionMode::DirectToPWM;
}

void measureTrackSpeeds() {
  // Note that we don't measure direction - we always expect the track to be moving (or stationary) in the direction it's set to
  static uint32_t lastRead = 0;
  static int32_t lastCountLeft = 0;
  static int32_t lastCountRight = 0;
  uint32_t timeNow = millis();
  // disable interupts while we take a copy of the encoder counts
  cli();
  int32_t encCountLeftCopy = encCountLeft;
  int32_t encCountRightCopy = encCountRight;
  sei();
  int32_t countDiffLeft = encCountLeftCopy - lastCountLeft;
  int32_t countDiffRight = encCountRightCopy - lastCountRight;
  uint32_t timeDiff = (timeNow - lastRead); // time difference in milliseconds
  const float trackSpeedLeft = (distancePerPulse * 1000 * (float)countDiffLeft) / (float)timeDiff; // speed in millimetres per second
  const float trackSpeedRight = (distancePerPulse * 1000 * (float)countDiffRight) / (float)timeDiff;
  trackSpeedLeftAbs = fabs(trackSpeedLeft);
  trackSpeedRightAbs = fabs(trackSpeedRight);

  lastCountLeft = encCountLeftCopy;
  lastCountRight = encCountRightCopy;
  lastRead = timeNow;

  // for debugging
  encoderTicksIncLeft = countDiffLeft;
  encoderTicksIncRight = countDiffRight;
}

void printTrackInfo() {
  Serial.print(input_throttle);
  Serial.print('\t');
  Serial.print(input_yaw);
  Serial.print('\t');
  Serial.print((uint8_t)new_input_conversion_mode);
  Serial.print('\t');
  Serial.print((uint8_t)current_input_conversion_mode);
  Serial.print('\t');
  Serial.print((uint8_t)input_direct_direction);
  Serial.print('\t');

  Serial.print(encCountLeft);
  Serial.print('\t');
  Serial.print(encCountRight);
  Serial.print('\t');

  Serial.print((uint8_t)requestedMotorDirectionLeft);
  Serial.print('\t');
  Serial.print((uint8_t)requestedMotorDirectionRight);
  Serial.print('\t');

  Serial.print(requestedMotorPWMLeft);
  Serial.print('\t');
  Serial.print(requestedMotorPWMRight);
  Serial.print('\t');

  Serial.print(encoderTicksIncLeft);
  Serial.print('\t');
  Serial.print(encoderTicksIncRight);
  Serial.print('\n');
}
