#include <Arduino.h>
#include <ESP32Servo.h>
#include <FastLED.h>

// ----------------------------
// ---- Pin Definitions -------
#define PWMA        13
#define AIN1        14
#define AIN2        27
#define STBY        26
#define LIMIT_LEFT  18
#define LIMIT_RIGHT 19
#define SERVO_PIN   23
#define LED_PIN     5

// ----------------------------
// ---- Motor Parameters ------
const int MOTOR_CHANNEL = 0;
const int MOTOR_FREQ = 5000;
const int MOTOR_RES = 8;
const int MOTOR_SPEED = 255;

// ----------------------------
// ---- Servo Parameters ------
Servo fishServo;
int currentAngle = 0;       // tracks servo position dynamically
bool movingRight = true;    // travel direction
const int SERVO_MOVE_TIME = 5000; // 5s for 90° turn

// ----------------------------
// ---- LED Parameters --------
#define NUM_LEDS 60
CRGB leds[NUM_LEDS];
const CRGB WHITE_60 = CRGB(153, 153, 153);
const CRGB RED_MAX  = CRGB(255, 0, 0);

// ----------------------------
// ---- Midpoint Timing -------
unsigned long lastEndTime = 0;
const unsigned long MIDPOINT_DELAY = 22UL * 60UL * 1000UL; // 22 min

// ----------------------------
// ---- Helper Functions ------
void motorForward(int speed) {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  ledcWrite(MOTOR_CHANNEL, speed);
}

void motorBackward(int speed) {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  ledcWrite(MOTOR_CHANNEL, speed);
}

void motorStop() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  ledcWrite(MOTOR_CHANNEL, 0);
}

bool leftPressed()  { return digitalRead(LIMIT_LEFT)  == LOW; }
bool rightPressed() { return digitalRead(LIMIT_RIGHT) == LOW; }

// Fade between two colors
void fadeToColor(CRGB fromColor, CRGB toColor, int steps = 100, int delayMs = 20) {
  for (int i = 0; i <= steps; i++) {
    CRGB blended = blend(fromColor, toColor, (i * 255) / steps);
    fill_solid(leds, NUM_LEDS, blended);
    FastLED.show();
    delay(delayMs);
  }
}

// Pulse red light
void pulseRed(int durationMs = 10000) {
  unsigned long start = millis();
  while (millis() - start < (unsigned long)durationMs) {
    for (int b = RED_MAX.r; b > 0; b -= 5) {
      fill_solid(leds, NUM_LEDS, CRGB(b, 0, 0));
      FastLED.show();
      delay(10);
    }
    for (int b = 0; b <= RED_MAX.r; b += 5) {
      fill_solid(leds, NUM_LEDS, CRGB(b, 0, 0));
      FastLED.show();
      delay(10);
    }
  }
}

// Move servo relative to current angle with clamping
void moveServoRelative(int degrees, int totalTime) {
  int target = currentAngle + degrees;
  if (target > 180) target = 180;
  if (target < 0)   target = 0;

  int direction = (target > currentAngle) ? 1 : -1;
  int stepDelay = totalTime / abs(target - currentAngle);

  for (int pos = currentAngle; pos != target; pos += direction) {
    fishServo.write(pos);
    delay(stepDelay);
  }
  fishServo.write(target);
  currentAngle = target;
}

// ----------------------------
// ---- End Sequence ----------
void runEndSequence() {
  motorStop();

  // White → Red fade
  fadeToColor(WHITE_60, CRGB::Black);
  fadeToColor(CRGB::Black, RED_MAX);

  // Servo toward bar (direction-dependent)
  if (movingRight) moveServoRelative(+90, SERVO_MOVE_TIME); // 0 → 90
  else             moveServoRelative(-90, SERVO_MOVE_TIME); // 180 → 90

  // Pulse red 10s
  pulseRed(10000);

  // Hold solid red
  fill_solid(leds, NUM_LEDS, RED_MAX);
  FastLED.show();
  delay(500);

  // Complete 180° turn
  if (movingRight) moveServoRelative(+90, SERVO_MOVE_TIME); // 90 → 180
  else             moveServoRelative(-90, SERVO_MOVE_TIME); // 90 → 0

  // Red → White fade
  fadeToColor(RED_MAX, CRGB::Black);
  fadeToColor(CRGB::Black, WHITE_60);

  // Reverse travel direction
  movingRight = !movingRight;
  lastEndTime = millis();

  // Resume motor
  if (movingRight) motorForward(MOTOR_SPEED);
  else            motorBackward(MOTOR_SPEED);
}

// ----------------------------
// ---- Midpoint Sequence -----
void runMidpointSequence() {
  motorStop();

  fadeToColor(WHITE_60, CRGB::Black);
  fadeToColor(CRGB::Black, RED_MAX);

  // Always move to 90° (bar) from current position
  int delta = 90 - currentAngle;
  moveServoRelative(delta, SERVO_MOVE_TIME);

  pulseRed(10000);

  fill_solid(leds, NUM_LEDS, RED_MAX);
  FastLED.show();
  delay(500);

  // Return to original travel angle
  moveServoRelative(-delta, SERVO_MOVE_TIME);

  fadeToColor(RED_MAX, CRGB::Black);
  fadeToColor(CRGB::Black, WHITE_60);

  lastEndTime = millis();
  if (movingRight) motorForward(MOTOR_SPEED);
  else            motorBackward(MOTOR_SPEED);
}

// ----------------------------
// ---- Setup -----------------
void setup() {
  Serial.begin(115200);
  Serial.println("Starting fish light system...");

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  pinMode(LIMIT_LEFT, INPUT_PULLUP);
  pinMode(LIMIT_RIGHT, INPUT_PULLUP);

  ledcSetup(MOTOR_CHANNEL, MOTOR_FREQ, MOTOR_RES);
  ledcAttachPin(PWMA, MOTOR_CHANNEL);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  fishServo.setPeriodHertz(50);
  fishServo.attach(SERVO_PIN, 500, 2400);
  fishServo.write(currentAngle);

  FastLED.addLeds<WS2812B, LED_PIN, GRB>(leds, NUM_LEDS);
  FastLED.setBrightness(255);
  fill_solid(leds, NUM_LEDS, WHITE_60);
  FastLED.show();

  // Start moving right by default
  motorForward(MOTOR_SPEED);
  lastEndTime = millis();

  Serial.println("Setup complete. Running...");
}

// ----------------------------
// ---- Main Loop -------------
void loop() {
  // Check midpoint
  if (millis() - lastEndTime >= MIDPOINT_DELAY) {
    Serial.println("Midpoint sequence triggered!");
    runMidpointSequence();
  }

  // Check limit switches (direction-aware)
  if (movingRight && rightPressed()) {
    Serial.println("Right limit triggered!");
    runEndSequence();
  }
  if (!movingRight && leftPressed()) {
    Serial.println("Left limit triggered!");
    runEndSequence();
  }

  // Keep LED white during travel
  fill_solid(leds, NUM_LEDS, WHITE_60);
  FastLED.show();

  delay(50);
}
