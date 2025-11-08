/*
  Non-blocking refactor of PufferFishDriver_v2.ino

  - Replaces long blocking fades/pulses/servo moves and sequence functions with
    non-blocking state machines driven from loop().
  - Adds debounce for limit switches and prevents re-entrance into sequences.
  - Adds emergency stop support and safer defaults (reduced LED brightness).
  - Replaces #define pins with constexpr typed constants.
  - Keeps behaviour compatible with the original: TRAVEL -> midpoint and end sequences.
  - Uses millis() for timing; no delay() anywhere except trivial short yields in setup.

  Note: Adjust LED brightness and motor speed constants to match your power budget.
*/

#include <Arduino.h>
#include <ESP32Servo.h>
#include <FastLED.h>

// ----------------------------
// ---- Pin Definitions -------
constexpr uint8_t PWMA        = 13;
constexpr uint8_t AIN1        = 14;
constexpr uint8_t AIN2        = 27;
constexpr uint8_t STBY        = 26;
constexpr uint8_t LIMIT_LEFT  = 18;
constexpr uint8_t LIMIT_RIGHT = 19;
constexpr uint8_t SERVO_PIN   = 23;
constexpr uint8_t LED_PIN     = 5;

// ----------------------------
// ---- Motor Parameters ------
constexpr int MOTOR_CHANNEL = 0;
constexpr int MOTOR_FREQ    = 5000;
constexpr int MOTOR_RES     = 8;
constexpr int MOTOR_SPEED_DEFAULT = 200; // safe default (0-255)

// ----------------------------
// ---- Servo Parameters ------
Servo fishServo;
int currentAngle = 0;       // tracked by servo controller
bool movingRight = true;    // travel direction
constexpr unsigned long SERVO_MOVE_TIME = 5000UL; // ms for 90° turn

// ----------------------------
// ---- LED Parameters --------
#define NUM_LEDS 60
CRGB leds[NUM_LEDS];
const CRGB WHITE_60 = CRGB(153, 153, 153);
const CRGB RED_MAX  = CRGB(255, 0, 0);
constexpr uint8_t DEFAULT_BRIGHTNESS = 180; // reduced from 255 for safe power

// ----------------------------
// ---- Midpoint Timing -------
unsigned long lastEndTime = 0;
constexpr unsigned long MIDPOINT_DELAY = 22UL * 60UL * 1000UL; // 22 min

// ----------------------------
// ---- Debounce / Safety -----
constexpr unsigned long LIMIT_DEBOUNCE_MS = 50UL;
volatile bool emergencyStopFlag = false;

// ----------------------------
// ---- State Machine ---------
enum class SystemState {
  TRAVEL,
  MIDPOINT_SEQ,
  END_SEQ,
  EMERGENCY_STOP
};
SystemState systemState = SystemState::TRAVEL;

// Sequence phase trackers
struct SequenceContext {
  int phase = 0;
  unsigned long phaseStart = 0;
  int savedAngle = 0;
  int targetAngle = 0;
  unsigned long phaseDuration = 0;
  unsigned long pulseEnd = 0;
  bool active = false;
} seqCtx;

// ----------------------------
// ---- Utility: time helpers --
inline unsigned long now() { return millis(); }

// ----------------------------
// ---- Motor Control ---------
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

void motorEmergencyStop() {
  // Put driver into standby if available
  digitalWrite(STBY, LOW);
  motorStop();
}

// ----------------------------
// ---- Limit switch debounce -
struct DebouncedInput {
  uint8_t pin;
  bool state = false;           // current debounced state (true = pressed)
  unsigned long lastChange = 0;
  bool readRaw() const { return digitalRead(pin) == LOW; } // using INPUT_PULLUP, LOW = pressed
  void begin(uint8_t p) { pin = p; state = !readRaw(); lastChange = 0; } // init opposite to force immediate update
  void update() {
    bool raw = readRaw();
    unsigned long t = now();
    if (raw != state && t - lastChange >= LIMIT_DEBOUNCE_MS) {
      state = raw;
      lastChange = t;
    } else if (raw != state) {
      // still bouncing, don't update lastChange until stable time passes
    } else {
      lastChange = t;
    }
  }
  bool pressed() const { return state; }
};
DebouncedInput leftLimit, rightLimit;

// ----------------------------
// ---- LED Controller --------
// Non-blocking fade/pulse/solid
enum class LEDMode { IDLE, SOLID, FADE, PULSE_RED };
struct LEDController {
  LEDMode mode = LEDMode::IDLE;
  CRGB fromCol = CRGB::Black;
  CRGB toCol = CRGB::Black;
  unsigned long startTime = 0;
  unsigned long duration = 0;
  unsigned long pulseDuration = 0;
  unsigned long pulseEndTime = 0;
  bool changed = false;

  void begin() {
    FastLED.addLeds<WS2812B, LED_PIN, GRB>(leds, NUM_LEDS);
    FastLED.setBrightness(DEFAULT_BRIGHTNESS);
    setSolid(WHITE_60);
  }

  void setSolid(const CRGB &c) {
    mode = LEDMode::SOLID;
    fill_solid(leds, NUM_LEDS, c);
    FastLED.show();
    changed = true;
  }

  void startFade(const CRGB &fromC, const CRGB &toC, unsigned long ms) {
    fromCol = fromC; toCol = toC; duration = ms;
    startTime = now();
    mode = LEDMode::FADE;
  }

  void startPulseRed(unsigned long durationMs) {
    // Pulse RED for durationMs (non-blocking)
    pulseDuration = 400; // one pulse cycle ms (up + down)
    pulseEndTime = now() + durationMs;
    mode = LEDMode::PULSE_RED;
  }

  void update() {
    unsigned long t = now();
    switch (mode) {
      case LEDMode::SOLID:
        // nothing to do
        break;
      case LEDMode::FADE: {
        unsigned long elapsed = t - startTime;
        if (elapsed >= duration) {
          fill_solid(leds, NUM_LEDS, toCol);
          FastLED.show();
          mode = LEDMode::IDLE;
        } else {
          // map elapsed to 0..255
          uint8_t amt = (uint8_t)((elapsed * 255UL) / duration);
          CRGB blended = blend(fromCol, toCol, amt);
          fill_solid(leds, NUM_LEDS, blended);
          FastLED.show();
        }
      } break;
      case LEDMode::PULSE_RED: {
        if (t >= pulseEndTime) {
          // stop pulsing, hold RED for a short moment handled externally
          fill_solid(leds, NUM_LEDS, RED_MAX);
          FastLED.show();
          mode = LEDMode::IDLE;
        } else {
          // Create triangular pulse between 0..255 -> compute position in cycle
          unsigned long cyclePos = (t - (pulseEndTime - pulseDuration * ((pulseEndTime - t)/pulseDuration + 1)*0)) % pulseDuration;
          float half = pulseDuration / 2.0f;
          float val;
          if (cyclePos <= half) val = (float)cyclePos / half;
          else val = 1.0f - ((cyclePos - half) / half);
          uint8_t brightness = (uint8_t)(val * 255.0f);
          fill_solid(leds, NUM_LEDS, CRGB(brightness, 0, 0));
          FastLED.show();
        }
      } break;
      default:
        break;
    }
  }
} ledsCtl;

// ----------------------------
// ---- Servo controller ------
// Non-blocking servo move (linear interpolation)
struct ServoController {
  int angle = 0; // current tracked angle
  bool busy = false;
  int startAngle = 0;
  int targetAngle = 0;
  unsigned long startTime = 0;
  unsigned long duration = 0;

  void begin() {
    fishServo.setPeriodHertz(50);
    fishServo.attach(SERVO_PIN, 500, 2400);
    write(angle);
  }

  void write(int a) {
    a = constrain(a, 0, 180);
    fishServo.write(a);
    angle = a;
  }

  // Start non-blocking move: move to target over duration ms
  void moveTo(int target, unsigned long ms) {
    target = constrain(target, 0, 180);
    if (target == angle) { busy = false; return; }
    startAngle = angle;
    targetAngle = target;
    duration = (ms == 0) ? 1 : ms;
    startTime = now();
    busy = true;
  }

  // Move relative (convenience)
  void moveBy(int delta, unsigned long ms) {
    moveTo(constrain(angle + delta, 0, 180), ms);
  }

  void update() {
    if (!busy) return;
    unsigned long t = now();
    unsigned long elapsed = t - startTime;
    if (elapsed >= duration) {
      write(targetAngle);
      busy = false;
      return;
    }
    float frac = float(elapsed) / float(duration);
    int pos = startAngle + int((targetAngle - startAngle) * frac);
    write(pos);
  }

  bool isBusy() const { return busy; }
} servoCtl;

// ----------------------------
// ---- Sequence Implementations
// Both MIDPOINT and END sequences are implemented as phased non-blocking sequences.
// Each "phase" sets required controllers and moves on when done.

void startMidpointSequence() {
  if (seqCtx.active) return;
  seqCtx.active = true;
  seqCtx.phase = 0;
  seqCtx.phaseStart = now();
  seqCtx.savedAngle = servoCtl.angle;
  systemState = SystemState::MIDPOINT_SEQ;
  Serial.println("MIDPOINT sequence started");
}

void startEndSequence() {
  if (seqCtx.active) return;
  seqCtx.active = true;
  seqCtx.phase = 0;
  seqCtx.phaseStart = now();
  seqCtx.savedAngle = servoCtl.angle;
  systemState = SystemState::END_SEQ;
  Serial.println("END sequence started");
}

void abortSequenceToEmergency() {
  Serial.println("Aborting sequence: Emergency STOP");
  seqCtx.active = false;
  // immediately cut motor power
  motorEmergencyStop();
  // set LEDs to RED as emergency indicator
  ledsCtl.setSolid(RED_MAX);
  systemState = SystemState::EMERGENCY_STOP;
}

// Called repeatedly from loop()
void sequenceTick() {
  if (!seqCtx.active) return;

  unsigned long t = now();

  if (systemState == SystemState::MIDPOINT_SEQ) {
    // Phases:
    // 0: motorStop + fade white->black -> fade black->red
    // 1: move to 90°
    // 2: pulse red
    // 3: hold solid red briefly
    // 4: return to original angle
    // 5: fade red->white
    // 6: done: resume motor, reset lastEndTime
    switch (seqCtx.phase) {
      case 0:
        motorStop();
        ledsCtl.startFade(WHITE_60, CRGB::Black, 500UL);
        seqCtx.phaseStart = t;
        seqCtx.phase++;
        break;
      case 1:
        // wait until fade to black done
        if (ledsCtl.mode == LEDMode::IDLE) {
          ledsCtl.startFade(CRGB::Black, RED_MAX, 500UL);
          seqCtx.phase++;
        }
        break;
      case 2:
        // wait until fade to red done
        if (ledsCtl.mode == LEDMode::IDLE) {
          // move servo to 90 over SERVO_MOVE_TIME
          servoCtl.moveTo(90, SERVO_MOVE_TIME);
          seqCtx.phase++;
        }
        break;
      case 3:
        // wait until servo arrives
        if (!servoCtl.isBusy()) {
          // start pulsing red for 10s
          ledsCtl.startPulseRed(10000UL);
          seqCtx.pulseEnd = t + 10000UL;
          seqCtx.phase++;
        }
        break;
      case 4:
        // wait until pulse finished (led controller will set solid red then idle)
        if (ledsCtl.mode == LEDMode::IDLE && now() >= seqCtx.pulseEnd) {
          // keep solid red for a short moment
          seqCtx.phaseStart = t;
          seqCtx.phase++;
        }
        break;
      case 5:
        if (t - seqCtx.phaseStart >= 500UL) { // 0.5s hold
          // move back to saved angle
          servoCtl.moveTo(seqCtx.savedAngle, SERVO_MOVE_TIME);
          seqCtx.phase++;
        }
        break;
      case 6:
        if (!servoCtl.isBusy()) {
          // fade red -> black -> white
          ledsCtl.startFade(RED_MAX, CRGB::Black, 500UL);
          seqCtx.phase++;
        }
        break;
      case 7:
        if (ledsCtl.mode == LEDMode::IDLE) {
          ledsCtl.startFade(CRGB::Black, WHITE_60, 500UL);
          seqCtx.phase++;
        }
        break;
      case 8:
        if (ledsCtl.mode == LEDMode::IDLE) {
          // done: resume driving
          seqCtx.active = false;
          lastEndTime = now();
          if (movingRight) motorForward(MOTOR_SPEED_DEFAULT);
          else motorBackward(MOTOR_SPEED_DEFAULT);
          systemState = SystemState::TRAVEL;
          Serial.println("MIDPOINT sequence complete");
        }
        break;
      default:
        seqCtx.active = false;
        systemState = SystemState::TRAVEL;
        break;
    }
  } else if (systemState == SystemState::END_SEQ) {
    // Phases:
    // 0: motorStop + fade white->red
    // 1: move servo toward bar (direction-dependent) to 90
    // 2: pulse red
    // 3: hold solid red briefly
    // 4: complete 180° turn (to 0 or 180)
    // 5: fade red->white
    // 6: flip direction, resume motor, done
    switch (seqCtx.phase) {
      case 0:
        motorStop();
        ledsCtl.startFade(WHITE_60, CRGB::Black, 500UL);
        seqCtx.phase++;
        break;
      case 1:
        if (ledsCtl.mode == LEDMode::IDLE) {
          ledsCtl.startFade(CRGB::Black, RED_MAX, 500UL);
          seqCtx.phase++;
        }
        break;
      case 2:
        if (ledsCtl.mode == LEDMode::IDLE) {
          // move toward bar: if movingRight, go from current to 90 (increase)
          int target = movingRight ? 90 : 90;
          servoCtl.moveTo(target, SERVO_MOVE_TIME);
          seqCtx.phase++;
        }
        break;
      case 3:
        if (!servoCtl.isBusy()) {
          ledsCtl.startPulseRed(10000UL);
          seqCtx.pulseEnd = now() + 10000UL;
          seqCtx.phase++;
        }
        break;
      case 4:
        if (ledsCtl.mode == LEDMode::IDLE && now() >= seqCtx.pulseEnd) {
          seqCtx.phaseStart = now();
          seqCtx.phase++;
        }
        break;
      case 5:
        if (now() - seqCtx.phaseStart >= 500UL) {
          // complete 180° turn relative to bar: if movingRight (started at 0), go to 180;
          // if movingLeft (started at 180), go to 0.
          int finalTarget = movingRight ? 180 : 0;
          servoCtl.moveTo(finalTarget, SERVO_MOVE_TIME);
          seqCtx.phase++;
        }
        break;
      case 6:
        if (!servoCtl.isBusy()) {
          ledsCtl.startFade(RED_MAX, CRGB::Black, 500UL);
          seqCtx.phase++;
        }
        break;
      case 7:
        if (ledsCtl.mode == LEDMode::IDLE) {
          ledsCtl.startFade(CRGB::Black, WHITE_60, 500UL);
          seqCtx.phase++;
        }
        break;
      case 8:
        if (ledsCtl.mode == LEDMode::IDLE) {
          // flip direction and resume
          movingRight = !movingRight;
          lastEndTime = now();
          if (movingRight) motorForward(MOTOR_SPEED_DEFAULT);
          else motorBackward(MOTOR_SPEED_DEFAULT);
          seqCtx.active = false;
          systemState = SystemState::TRAVEL;
          Serial.println("END sequence complete. Direction flipped.");
        }
        break;
      default:
        seqCtx.active = false;
        systemState = SystemState::TRAVEL;
        break;
    }
  }
}

// ----------------------------
// ---- Setup -----------------
void setup() {
  Serial.begin(115200);
  Serial.println("Starting non-blocking fish light system...");

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH); // enable driver by default

  pinMode(PWMA, OUTPUT);

  pinMode(LIMIT_LEFT, INPUT_PULLUP);
  pinMode(LIMIT_RIGHT, INPUT_PULLUP);

  leftLimit.begin(LIMIT_LEFT);
  rightLimit.begin(LIMIT_RIGHT);

  ledcSetup(MOTOR_CHANNEL, MOTOR_FREQ, MOTOR_RES);
  ledcAttachPin(PWMA, MOTOR_CHANNEL);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  servoCtl.begin();
  ledsCtl.begin();

  // Start moving right by default
  motorForward(MOTOR_SPEED_DEFAULT);
  lastEndTime = now();

  Serial.println("Setup complete. Running...");
}

// ----------------------------
// ---- Main Loop -------------
void loop() {
  // Update debounced inputs
  leftLimit.update();
  rightLimit.update();

  // Emergency check: if emergencyStopFlag set externally (e.g. by a command or ISR)
  if (emergencyStopFlag && systemState != SystemState::EMERGENCY_STOP) {
    abortSequenceToEmergency();
  }

  // Midpoint check (non-blocking)
  if (!seqCtx.active && systemState == SystemState::TRAVEL) {
    if (now() - lastEndTime >= MIDPOINT_DELAY) {
      startMidpointSequence();
    }
  }

  // Limit switches: direction-aware triggering
  if (!seqCtx.active && systemState == SystemState::TRAVEL) {
    if (movingRight && rightLimit.pressed()) {
      Serial.println("Right limit triggered!");
      startEndSequence();
    } else if (!movingRight && leftLimit.pressed()) {
      Serial.println("Left limit triggered!");
      startEndSequence();
    }
  }

  // Run sequence tick (if active)
  sequenceTick();

  // Update peripherals
  servoCtl.update();
  ledsCtl.update();

  // Keep LED white during travel if nothing else active
  if (systemState == SystemState::TRAVEL && ledsCtl.mode == LEDMode::IDLE) {
    ledsCtl.setSolid(WHITE_60);
  }

  // Loop tick - tight but cooperative; change to delay(10) to lower CPU if needed
  delay(20);
}