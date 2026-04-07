#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

//-------BNO055 IMU stuff --------//
Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x29);
float headingOffset = 0.0;

//--------------------PINS-----------------------------//
const int enca[] =  {2, 3};   //left, right
const int encb[] = {4, 5};
const int in1[] = {8, 13};
const int in2[] = {9, 12};
const int pwm[] = {10, 11};
const int button = 6;
const int LED = 7;
#define numMotors 2
const float tpc = 265.0 / 25.132741; //ticks per cm
const float cpt = 1.0 / tpc;

//------------------------other-------------------------//
volatile int position[] = {0, 0}; //in ticks, how much each has rotated
int target[] = {0, 0};
unsigned long prevT = 0;
float coordinates[] = {0.0, 0.0}; //x, y, the actual position of the robot
int prevR = 0;
int prevL = 0;
float prevTheta = 0;
const float distCR = 14; //half of the robot's length for turning purposes

//--------------------PID-----------------//

//for distance
float eprevD = 0;
float Kp_dist = 1;
float Kd_dist = 0;
float Ki_dist = 0;
float integralD = 0;
//for angle. // all zero, just p = 20, just p = 10, add i = .25, add d = 1, 
float eprevA = 0;
float Kp_angle = 10;  //
float Kd_angle = 1;
float Ki_angle = .25;
float integralA = 0;
//for speed
float eprevS = 0;
float Kp_speed = 5;
float Kd_speed = 0;
float Ki_speed = 1;
float integralS = 0;

//---------speed PID stuff------------------//

unsigned long startT = 0;  //in micros
float targetT = 30.0;  // TODO: set at competition
float vPrev = 0;
float vFilt = 0;
float prevDistance = 0;

//------------------MOTOR DEADBAND-------------------//
const int MIN_PWM = 100;  // TODO: tune to your motors

//------------------WAYPOINT DEFINITION-------------------//

struct Waypoint {
  float x;
  float y;
  bool bottle;
  bool speedPID;

  Waypoint(float _x, float _y, bool _bottle = false, bool _speedPID = false)
    : x(_x), y(_y*50), bottle(_bottle), speedPID(_speedPID) {}
};


Waypoint pathList[] = { //add  + distCR to every x

  {100, 0}

 // {100, 100, false, false},
  //{200, 150, false, false},
 //{4*50+ distCR, 50, false, true}
};
const int NUM_WAYPOINTS = sizeof(pathList) / sizeof(pathList[0]);

//------------------ENCODER ISRs-------------------//

template <int i>
void readEncoder() {
  int b = digitalRead(encb[i]);
  if (b > 0) {
    position[i]++;
  } else {
    position[i]--;
  }
}

//------------------PID FUNCTIONS-------------------//

float computePIDGeneric(float error, float &integral, float &eprev, float Kp, float Ki, float Kd, float deltaT) {
  integral += error * deltaT;
  float derivative = (error - eprev) / deltaT;
  eprev = error;
  return Kp * error + Ki * integral + Kd * derivative;
}

void computePID(float targetX, float targetY, float deltaT, bool bottle) {

  float dx = targetX - coordinates[0];
  float dy = targetY - coordinates[1];

  Serial.print("x:");
  Serial.print(coordinates[0]);
  Serial.print("y:");
  Serial.print(coordinates[1]);

  Serial.print("target x:");
  Serial.print(targetX);
  Serial.print("target y:");
  Serial.print(targetY);

  float errorD = sqrt(dx * dx + dy * dy);

  float targetTheta = atan2(dy, dx) * 180.0 / PI;

  float errorA = targetTheta - getYaw();

  while (errorA > 180) {
    errorA -= 360;
  }
  while (errorA < -180) {
    errorA += 360;
  }

  float speedOutput = computePIDGeneric(errorD, integralD, eprevD, Kp_dist, Ki_dist, Kd_dist, deltaT);
  float steerOutput = computePIDGeneric(errorA, integralA, eprevA, Kp_angle, Ki_angle, Kd_angle, deltaT);

  if (bottle) {
    speedOutput = constrain(speedOutput, 0, 255);
  } else {
    speedOutput = constrain(speedOutput, 0,130);//////control speed with this jawn*********************************************************************
  }
  steerOutput = constrain(steerOutput, -200, 200);

  // If heading is way off, stop forward motion and just turn
  if (abs(errorA) > 90) {
    speedOutput = 0;
  }

  // Note: left = speed - steer, right = speed + steer
  // because BNO055 heading is negated to match atan2 convention
  int leftPwr  = constrain((int)(speedOutput - steerOutput), -255, 255);
  int rightPwr = constrain((int)(speedOutput + steerOutput), -255, 255);
 // Serial.print(" leftpwr:");
 // Serial.print(leftPwr);
 // Serial.print("rightpwr:");
 // Serial.print(rightPwr);
 // Serial.print(" anglePwr:");
 // Serial.println(steerOutput);

  setMotor(leftPwr, 0);
  setMotor(rightPwr, 1);

  Serial.println("");
}

void computeSpeedPID(float targetX, float targetY, float vCurr, float vTarget, float deltaT) {

  float errorS = vTarget - vCurr;
  float speedOutput = computePIDGeneric(errorS, integralS, eprevS, Kp_speed, Ki_speed, Kd_speed, deltaT);

  Serial.print(" runtime:");
  Serial.print((micros() - startT) / 1.0e6);
  Serial.print("targetT");
  Serial.print(targetT);

  float dx = targetX - coordinates[0];
  float dy = targetY - coordinates[1];
  float targetTheta = atan2(dy, dx) * 180.0 / PI;
  float errorA = targetTheta - getYaw();
  while (errorA > 180) errorA -= 360;
  while (errorA < -180) errorA += 360;

  Serial.print("x:");
  Serial.print(coordinates[0]);
  Serial.print("y:");
  Serial.print(coordinates[1]);

  Serial.print("target x:");
  Serial.print(targetX);
  Serial.print("target y:");
  Serial.println(targetY);

  float steerOutput = computePIDGeneric(errorA, integralA, eprevA, Kp_angle, Ki_angle, Kd_angle, deltaT);

  steerOutput = constrain(steerOutput, -255, 255);
  speedOutput = constrain(speedOutput, 0, 120);

  int leftPwr  = constrain((int)(speedOutput - steerOutput), -255, 255);
  int rightPwr = constrain((int)(speedOutput + steerOutput), -255, 255);

 // Serial.print(" leftpwr:");
  //Serial.print(leftPwr);
 // Serial.print("rightpwr:");
  //Serial.print(rightPwr);
 // Serial.print(" anglePwr:");
 // Serial.println(steerOutput);

  setMotor(leftPwr, 0);
  setMotor(rightPwr, 1);
}

//------------------MOTOR FUNCTION-------------------//

void setMotor(int pwr, int k) {
  int dir = 1;
  if (pwr < 0) {
    dir = -1;
  }
  pwr = abs(pwr);

  // Motor deadband: bump up small values so motors actually spin
  if (pwr > 0 && pwr < MIN_PWM) {
    pwr = MIN_PWM;
  }

  if (dir == 1) {
    digitalWrite(in1[k], LOW);
    digitalWrite(in2[k], HIGH);
  }
  else if (dir == -1) {
    digitalWrite(in1[k], HIGH);
    digitalWrite(in2[k], LOW);
  }
  else {
    digitalWrite(in1[k], LOW);
    digitalWrite(in2[k], LOW);
  }
  analogWrite(pwm[k], pwr);
}

void stopMotors() {
  setMotor(0, 0);
  setMotor(0, 1);
}

void resetPID() {
  integralD = 0; eprevD = 0;
  integralA = 0; eprevA = 0;
  integralS = 0; eprevS = 0;
  vFilt = 0; vPrev = 0; prevDistance = 0;
}

//------------------IMU FUNCTIONS-------------------//

float getYaw() {
  sensors_event_t event;
  bno.getEvent(&event);
  // BNO055 orientation.x is 0-360 CLOCKWISE
  // Negate to match atan2 convention (counterclockwise positive)
  float heading = -(event.orientation.x - headingOffset);
  while (heading > 180) heading -= 360;
  while (heading < -180) heading += 360;
  return heading;
}

void setupIMU() {
  if (!bno.begin()) {
    Serial.println("BNO055 not detected!");
    while (1);
  }
  delay(1000);
  bno.setExtCrystalUse(true);

  // Record initial heading so starting direction = 0
  sensors_event_t event;
  bno.getEvent(&event);
  headingOffset = event.orientation.x;

  Serial.println(F("BNO055 ready"));
}

//------------------ODOMETRY FUNCTIONS-------------------//

void updateOdometry() {
  float currTheta = getYaw();

  // Atomic read of encoder positions
  noInterrupts();
  int currL = position[0];
  int currR = position[1];
  interrupts();

  int deltaR = currR - prevR;
  int deltaL = currL - prevL;

  float dist = (deltaL + deltaR) / 2.0 * cpt;

  prevR = currR;
  prevL = currL;

  float deltaTheta = (currTheta - prevTheta) * (PI / 180.0);
  float oldThetaRad = prevTheta * (PI / 180.0);
  prevTheta = currTheta;

  float midTheta = oldThetaRad + deltaTheta / 2.0;
  coordinates[0] += dist * cos(midTheta);
  coordinates[1] += dist * sin(midTheta);
}

//------------------SETUP-------------------//

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < numMotors; i++) {
    pinMode(in1[i], OUTPUT);
    pinMode(in2[i], OUTPUT);
    pinMode(pwm[i], OUTPUT);
    pinMode(enca[i], INPUT);
    pinMode(encb[i], INPUT);
  }
  pinMode(button, INPUT);
  pinMode(LED, OUTPUT);

  attachInterrupt(digitalPinToInterrupt(enca[0]), readEncoder<0>, RISING);
  attachInterrupt(digitalPinToInterrupt(enca[1]), readEncoder<1>, RISING);

  setupIMU();

  // Wait for IMU to stabilize
  Serial.println(F("Waiting for IMU to stabilize..."));
  digitalWrite(LED, HIGH);
  delay(3000);
  digitalWrite(LED, LOW);
  Serial.println(F("Ready"));

  int state = digitalRead(button);
  while (state == LOW) {
    state = digitalRead(button);
    Serial.println("no press");
  }
  startT = micros();
  prevT = micros();
}

//------------------MAIN LOOP-------------------//

void loop() {

  for (int i = 0; i < NUM_WAYPOINTS; i++) {

    Waypoint target = pathList[i];
    resetPID();

    if (target.speedPID == false) {
      // ---- NORMAL WAYPOINT NAVIGATION ----
      // Single loop handles both turning and driving.
      // When angle error > 60, speedOutput is zeroed so the robot
      // turns in place. As it aligns, speed ramps up naturally.
      float dx = target.x - coordinates[0];
      float dy = target.y - coordinates[1];
      float distance = sqrt(dx * dx + dy * dy);

      while (distance > 1) {
        updateOdometry();

        dx = target.x - coordinates[0];
        dy = target.y - coordinates[1];
        distance = sqrt(dx * dx + dy * dy);

        unsigned long currT = micros();
        float deltaT = (currT - prevT) / 1.0e6;
        prevT = currT;

        if (deltaT < 0.001) continue;

        computePID(target.x, target.y, deltaT, target.bottle);
      }

      stopMotors();

    } else {
      // ---- FINAL APPROACH: SPEED PID FOR TIME MATCHING ----
      // Same unified loop for initial heading correction —
      // angle PID inside computeSpeedPID handles it while driving.
      float dx = target.x - coordinates[0];
      float dy = target.y - coordinates[1];
      float distance = sqrt(dx * dx + dy * dy);
      prevDistance = distance;

      while (distance > distCR) {
        updateOdometry();

        dx = target.x - coordinates[0];
        dy = target.y - coordinates[1];
        distance = sqrt(dx * dx + dy * dy);

        unsigned long currT = micros();
        float deltaT = (currT - prevT) / 1.0e6;
        prevT = currT;

        if (deltaT < 0.001) continue;

        // Current velocity: rate of distance change (cm/s)
        float vRaw = (prevDistance - distance) / deltaT;
        prevDistance = distance;

        // Low-pass filter
        vFilt = 0.854 * vFilt + 0.0728 * vRaw + 0.0728 * vPrev;
        vPrev = vRaw;

        // Time remaining (biased +0.5s for 2x early penalty)
        float timeRemaining = (targetT + .5) - (micros() - startT) / 1.0e6;

        float vTarget;
        if (timeRemaining > 0.5) {
          vTarget = distance / timeRemaining;
        } else {
          vTarget = 5.0;
        }

        computeSpeedPID(target.x, target.y, vFilt, vTarget, deltaT);
      }

      stopMotors();

      float totalTime = (micros() - startT) / 1.0e6;
      Serial.print("Done! Run time: ");
      Serial.print(totalTime, 2);
      Serial.println("s");
    }
  }

  // All waypoints done - stay stopped
  stopMotors();
  while (1);
}
