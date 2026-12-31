#include <Servo.h>

// ==========================================
// 1. PIN DEFINITIONS
// ==========================================

// TB6612FNG - Left motors
#define PWMA 3
#define AIN1 2
#define AIN2 4

// TB6612FNG - Right motors
#define PWMB 5
#define BIN1 7
#define BIN2 8

// Motor driver standby
#define STBY 6

// Servo motor
#define SERVO_PIN 9

// HC-SR04 ultrasonic sensor
#define TRIG 10
#define ECHO 11

// Rear IR sensor
#define IR_SENSOR 12

// Active buzzer
#define BUZZER 13

// ==========================================
// 2. SETTINGS
// ==========================================

#define MOTOR_SPEED 150
#define TURN_SPEED 160

#define OBSTACLE_DISTANCE 25

// Most IR obstacle modules detect with LOW.
// Change to HIGH if your module works oppositely.
#define IR_DETECTED LOW

// Servo scanning angles
#define CENTER_ANGLE 90
#define LEFT_ANGLE 60
#define RIGHT_ANGLE 120

Servo scanner;

// Buzzer timing
unsigned long previousBeepTime = 0;
bool buzzerState = false;

const unsigned long beepInterval = 200;

// ==========================================
// 3. MOTOR CONTROL FUNCTIONS
// ==========================================

void setMotors(int leftSpeed, int rightSpeed) {

  digitalWrite(STBY, HIGH);

  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  // Left motors
  if (leftSpeed >= 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  }
  else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  }

  // Right motors
  if (rightSpeed >= 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  }
  else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  }

  analogWrite(PWMA, abs(leftSpeed));
  analogWrite(PWMB, abs(rightSpeed));
}

void stopCar() {

  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
}

void moveForward() {
  setMotors(MOTOR_SPEED, MOTOR_SPEED);
}

void moveBackward() {
  setMotors(-MOTOR_SPEED, -MOTOR_SPEED);
}

void turnLeft() {
  setMotors(-TURN_SPEED, TURN_SPEED);
}

void turnRight() {
  setMotors(TURN_SPEED, -TURN_SPEED);
}

// ==========================================
// 4. REAR IR SENSOR
// ==========================================

bool rearObjectDetected() {

  return digitalRead(IR_SENSOR) == IR_DETECTED;
}

// ==========================================
// 5. BUZZER CONTROL
// ==========================================

void updateRearWarning() {

  if (rearObjectDetected()) {

    stopCar();

    // Repeated buzzer beep
    unsigned long currentTime = millis();

    if (currentTime - previousBeepTime >= beepInterval) {

      previousBeepTime = currentTime;

      buzzerState = !buzzerState;

      digitalWrite(BUZZER, buzzerState);
    }

  }
  else {

    digitalWrite(BUZZER, LOW);
    buzzerState = false;
  }
}

// ==========================================
// 6. SAFETY CHECK DURING MOVEMENT
// ==========================================

bool waitWithRearCheck(unsigned long duration) {

  unsigned long startTime = millis();

  while (millis() - startTime < duration) {

    if (rearObjectDetected()) {

      stopCar();

      Serial.println("REAR OBJECT DETECTED!");

      updateRearWarning();

      return false;
    }

    delay(10);
  }

  return true;
}

// ==========================================
// 7. ULTRASONIC DISTANCE
// ==========================================

float getDistance() {

  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG, LOW);

  long duration = pulseIn(ECHO, HIGH, 30000);

  if (duration == 0) {
    return 400;
  }

  float distance = duration * 0.0343 / 2;

  return distance;
}

// ==========================================
// 8. SERVO SCANNING
// ==========================================

float scanDirection(int angle) {

  scanner.write(angle);

  if (!waitWithRearCheck(400)) {
    return -1;
  }

  float distance = getDistance();

  Serial.print("Scanning angle: ");
  Serial.print(angle);

  Serial.print(" | Distance: ");
  Serial.print(distance);

  Serial.println(" cm");

  return distance;
}

// ==========================================
// 9. OBSTACLE AVOIDANCE
// ==========================================

void avoidObstacle() {

  stopCar();

  Serial.println("FRONT OBSTACLE DETECTED!");

  if (!waitWithRearCheck(300)) {
    return;
  }

  // 1. Turn LEFT
  Serial.println("Scanning LEFT");

  float leftDistance = scanDirection(LEFT_ANGLE);

  if (leftDistance < 0) {
    return;
  }

  // 2. Return to CENTRE
  Serial.println("Returning to CENTRE");

  float centerDistance = scanDirection(CENTER_ANGLE);

  if (centerDistance < 0) {
    return;
  }

  // 3. Turn RIGHT
  Serial.println("Scanning RIGHT");

  float rightDistance = scanDirection(RIGHT_ANGLE);

  if (rightDistance < 0) {
    return;
  }

  // 4. Return to CENTRE
  Serial.println("Returning to CENTRE");

  scanner.write(CENTER_ANGLE);

  if (!waitWithRearCheck(300)) {
    return;
  }

  // Compare left and right distances
  if (leftDistance <= OBSTACLE_DISTANCE &&
      rightDistance <= OBSTACLE_DISTANCE) {

    Serial.println("BOTH SIDES BLOCKED!");

    stopCar();
    return;
  }

  if (leftDistance > rightDistance) {

    Serial.println("TURNING LEFT");

    turnLeft();

    if (!waitWithRearCheck(550)) {
      return;
    }
  }
  else {

    Serial.println("TURNING RIGHT");

    turnRight();

    if (!waitWithRearCheck(550)) {
      return;
    }
  }

  stopCar();
  waitWithRearCheck(200);
}

// ==========================================
// 10. SETUP
// ==========================================

void setup() {

  Serial.begin(9600);

  // Motor driver pins
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(STBY, OUTPUT);

  // Ultrasonic pins
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  // IR sensor
  pinMode(IR_SENSOR, INPUT);

  // Buzzer
  pinMode(BUZZER, OUTPUT);
  digitalWrite(BUZZER, LOW);

  // Servo
  scanner.attach(SERVO_PIN);
  scanner.write(CENTER_ANGLE);

  // Enable motor driver
  digitalWrite(STBY, HIGH);

  stopCar();

  delay(1000);

  Serial.println("==============================");
  Serial.println("OBSTACLE AVOIDING CAR READY");
  Serial.println("REAR IR + BUZZER ENABLED");
  Serial.println("==============================");
}

// ==========================================
// 11. MAIN LOOP
// ==========================================

void loop() {

  // Check rear IR sensor first
  if (rearObjectDetected()) {

    stopCar();

    updateRearWarning();

    Serial.println("WARNING: OBJECT BEHIND CAR!");

    return;
  }

  // Turn sensor towards front
  scanner.write(CENTER_ANGLE);

  // Measure front distance
  float frontDistance = getDistance();

  Serial.print("Front Distance: ");
  Serial.print(frontDistance);
  Serial.println(" cm");

  // Check front obstacle
  if (frontDistance <= OBSTACLE_DISTANCE) {

    avoidObstacle();
  }

  else {

    // Clear path - move forward
    moveForward();
  }

  delay(50);
}
