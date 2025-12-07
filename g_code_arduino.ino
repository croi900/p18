#include <math.h>
#include <Servo.h>

// --- Motor Pin Assignments ---
const int LEFT_STEP_PIN = 2;
const int LEFT_DIR_PIN = 5;
const int RIGHT_STEP_PIN = 3;
const int RIGHT_DIR_PIN = 6;
const int ENABLE_PIN = 8;
const int HALT_LED_PIN = 13; // on-board LED pin, also exposed on CNC shield header
const int SERVO_PIN = 11;

volatile bool stopRequested = false;
String rxBuffer = "";
bool motionInProgress = false;
Servo dispenser;
bool autoResumePending = false;
unsigned long autoResumeAt = 0;
unsigned long stopLockUntil = 0;

bool stopLocked() {
  return stopLockUntil != 0 && millis() < stopLockUntil;
}

// --- Drivetrain Geometry ---
const float WHEEL_BASE = 43.0; // cm

// --- Calibration ---
// PREVIOUS LOGIC (Theoretical):
// 800 steps / (7.5*PI) = ~33.95 steps per cm.
//
// REALITY CHECK: 
// Command F10 (339 steps) -> Moved 36.5cm.
// New SPU = 339.5 steps / 36.5 cm = 9.301
const float STEPS_PER_UNIT = 9.301; 

// --- Speed and Acceleration Constants ---
// Slower speeds are safer for testing
const float MASTER_ACCELERATION = 100.0;
const float MASTER_MIN_START_SPEED = 50.0;
const float SPEED_SLOW = 100.0;
const float SPEED_FAST = 100.0;

// --- Stepper Class ---
class StepperThread {
 private:
  int stepPin;
  int dirPin;
  long targetPosition;
  long currentPosition;
  unsigned long stepInterval;
  unsigned long lastStepTime;
  bool isRunning;
  int directionFactor; 
  float currentSpeed;
  float targetSpeed;
  float myAcceleration;

 public:
  StepperThread(int sPin, int dPin, int dir) {
   stepPin = sPin;
   dirPin = dPin;
   directionFactor = dir;
   pinMode(stepPin, OUTPUT);
   pinMode(dirPin, OUTPUT);
   currentPosition = 0;
   isRunning = false;
  }

  void zeroPosition() {
    currentPosition = 0;
    targetPosition = 0;
    isRunning = false;
  }

  void setTarget(long target, float maxSpeed, float accel, float startSpeed) {
   targetPosition = target;
   targetSpeed = maxSpeed;
   myAcceleration = accel;

   bool movePositive = (targetPosition > currentPosition);

   if (directionFactor == -1) {
      if (movePositive) digitalWrite(dirPin, LOW);
      else digitalWrite(dirPin, HIGH);
   } 
   else {
      if (movePositive) digitalWrite(dirPin, HIGH);
      else digitalWrite(dirPin, LOW);
   }

   currentSpeed = startSpeed;
   if (currentSpeed > 0.1)
     stepInterval = 1000000.0 / currentSpeed;
   else
     stepInterval = 0;

   isRunning = (currentPosition != targetPosition);
   lastStepTime = micros();
  }

  bool update() {
   if (!isRunning) return false;
   if (currentPosition == targetPosition) {
     isRunning = false;
     return false;
   }

   unsigned long now = micros();

   if (now - lastStepTime >= stepInterval) {
     digitalWrite(stepPin, HIGH);
     delayMicroseconds(2);
     digitalWrite(stepPin, LOW);
     lastStepTime = now;

     if (targetPosition > currentPosition) currentPosition++;
     else currentPosition--;

     if (currentSpeed < targetSpeed) {
       float timeSeconds = stepInterval / 1000000.0;
       currentSpeed += (myAcceleration * timeSeconds);
       if (currentSpeed > targetSpeed) currentSpeed = targetSpeed;
       if (currentSpeed > 0.1) stepInterval = 1000000.0 / currentSpeed;
     }
   }
   return true;
 }

 long getCurrentPosition() { return currentPosition; }

  void stop() {
    // Pause without losing target so we can resume later.
    isRunning = false;
  }

  void resume() {
    if (currentPosition != targetPosition) {
     isRunning = true;
   }
 }
};

// --- Instantiation ---
StepperThread threadLEFT(LEFT_STEP_PIN, LEFT_DIR_PIN, -1);
StepperThread threadRIGHT(RIGHT_STEP_PIN, RIGHT_DIR_PIN, 1);

// --- Movement Logic ---
void executeRelativeMove(float fDist, float rDeg, float moveSpeed) {
  // Ensure drivers are enabled before moving
  digitalWrite(ENABLE_PIN, LOW);
  digitalWrite(HALT_LED_PIN, LOW); // clear halt indicator when moving
  stopRequested = false;
  
  float rotationRadians = rDeg * (PI / 180.0);
  // Calculate arc length for rotation
  float turnComponent = rotationRadians * (WHEEL_BASE / 2.0);

  float distL = fDist + turnComponent;
  float distR = fDist - turnComponent;

  // Convert CM to Steps using the new Calibrated value
  long stepsRelativeL = (long)(distL * STEPS_PER_UNIT);
  long stepsRelativeR = (long)(distR * STEPS_PER_UNIT);

  long targetStepsL = threadLEFT.getCurrentPosition() + stepsRelativeL;
  long targetStepsR = threadRIGHT.getCurrentPosition() + stepsRelativeR;

  long deltaL = abs(targetStepsL - threadLEFT.getCurrentPosition());
  long deltaR = abs(targetStepsR - threadRIGHT.getCurrentPosition());

  float maxDelta = max(deltaL, deltaR);
  if (maxDelta == 0) return; 

  float ratioL = (float)deltaL / maxDelta;
  float ratioR = (float)deltaR / maxDelta;

  float speedL = moveSpeed * ratioL;
  float accelL = MASTER_ACCELERATION * ratioL;
  float startL = MASTER_MIN_START_SPEED * ratioL;

  float speedR = moveSpeed * ratioR;
  float accelR = MASTER_ACCELERATION * ratioR;
  float startR = MASTER_MIN_START_SPEED * ratioR;

  threadLEFT.setTarget(targetStepsL, speedL, accelL, startL);
  threadRIGHT.setTarget(targetStepsR, speedR, accelR, startR);
  motionInProgress = true;
}

void emergencyStop() {
  if (stopLocked()) {
    Serial.println("STOP IGNORED (LOCK)");
    return;
  }
  threadLEFT.stop();
  threadRIGHT.stop();
  digitalWrite(ENABLE_PIN, HIGH); // disable drivers for safety
   digitalWrite(HALT_LED_PIN, HIGH); // indicate halt
  motionInProgress = false;
  Serial.println("STOPPED.");
  autoResumePending = true;
  autoResumeAt = millis() + 5000; // resume after 5s
}

void resumeDrive() {
  digitalWrite(ENABLE_PIN, LOW); // re-enable drivers
  stopRequested = false;
  threadLEFT.resume();
  threadRIGHT.resume();
  digitalWrite(HALT_LED_PIN, LOW); // clear halt indicator
  motionInProgress = true;
  autoResumePending = false;
  stopLockUntil = millis() + 10000; // 10s lockout from stops after resume
  Serial.println("RESUMED.");
}

void triggerServo() {
  dispenser.write(90);
  delay(5000); // hold open for 5 seconds
  dispenser.write(0);
  Serial.println("SERVO_DONE");
}

// --- G-Code Parsing ---
float getValue(String line, char key, float defaultValue) {
 int index = line.indexOf(key);
 if (index == -1) return defaultValue;
 int endIndex = index + 1;
 while(endIndex < line.length() && (isDigit(line.charAt(endIndex)) || line.charAt(endIndex) == '.' || line.charAt(endIndex) == '-')) {
   endIndex++;
 }
 return line.substring(index + 1, endIndex).toFloat();
}

void parseGcode(String line) {
 line.toUpperCase();
 line.trim();
 if (line.length() == 0) return;

if (line.startsWith("STOP") || line.startsWith("S")) {
  if (stopLocked()) {
    Serial.println("STOP IGNORED (LOCK)");
    return;
  }
  emergencyStop();
  return;
}
if (line.startsWith("RESUME") || line.startsWith("R")) {
   resumeDrive();
   return;
}
 if (line.startsWith("SERVO") || line.startsWith("D")) {
    triggerServo();
    return;
 }

 int comm = -1;
 if (line.startsWith("G0")) comm = 0;
 else if (line.startsWith("G1")) comm = 1;
 else {
   Serial.println("Unsupported. Use G0 or G1, STOP to halt, RESUME to re-enable.");
   return;
 }

 float valF = getValue(line, 'F', 0.0);
 float valR = getValue(line, 'R', 0.0);

 Serial.print("Cmd: "); Serial.print(comm);
 Serial.print(" | F: "); Serial.print(valF);
 Serial.print(" | R: "); Serial.println(valR);

 float targetSpeed = (comm == 0) ? SPEED_SLOW : SPEED_FAST;
 executeRelativeMove(valF, valR, targetSpeed);
}

void setup() {
 Serial.begin(9600);
 pinMode(ENABLE_PIN, OUTPUT);
 pinMode(HALT_LED_PIN, OUTPUT);
 digitalWrite(HALT_LED_PIN, LOW);
 digitalWrite(ENABLE_PIN, LOW); 
 dispenser.attach(SERVO_PIN);
 dispenser.write(0);

 Serial.println("6-Wheel Tank Drive Ready (Calibrated).");
 Serial.println("F=Centimeters, R=Degrees");
}

String inputString = "";
boolean stringComplete = false;

void loop() {
 while (Serial.available()) {
   char inChar = (char)Serial.read();
   if (inChar == '\n') {
     stringComplete = true;
   } else {
     inputString += inChar;
   }
 }

 if (stringComplete) {
  parseGcode(inputString);
  inputString = "";
  stringComplete = false;
 }

 // If a motion is active, continue stepping and watch for STOP (unless locked)
 if (motionInProgress) {
   bool running = (threadLEFT.update() | threadRIGHT.update());
   if (!running) {
     motionInProgress = false;
     Serial.println("Done.");
   }

   // Poll for STOP while moving so we halt immediately.
   while (Serial.available()) {
     char inChar = (char)Serial.read();
     if (inChar == '\n') {
       String line = rxBuffer;
       rxBuffer = "";
       line.toUpperCase();
       line.trim();
       if ((line.startsWith("STOP") || line.startsWith("S")) && !stopLocked()) {
         stopRequested = true;
       } else if ((line.startsWith("STOP") || line.startsWith("S")) && stopLocked()) {
         Serial.println("STOP IGNORED (LOCK)");
       }
     } else {
       rxBuffer += inChar;
     }
   }
   if (stopRequested && !stopLocked()) {
     emergencyStop();
   }
 }

 // Auto resume after STOP
 if (autoResumePending && millis() >= autoResumeAt) {
   resumeDrive();
 }
}
