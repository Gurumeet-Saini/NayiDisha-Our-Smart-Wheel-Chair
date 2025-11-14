/*
  Combined Receiver:
  - Keeps your ESP-NOW gesture receiver behavior (unchanged logic)
  - Adds Bluetooth (BluetoothSerial) to accept app commands:
      "FORWARD" / "BACKWARD" / "LEFT" / "RIGHT" / "STOP"
      "MODE_APP" or "MODE_GESTURE"
      "SPEED_n"  where n is 1..5
  - Speed level (1..5) is mapped to PWM (0..255) and applies in both modes
*/

#include <esp_now.h>
#include <WiFi.h>
#include "BluetoothSerial.h"

BluetoothSerial SerialBT;

// ---------- Movement Definitions ----------
#define FORWARD 1
#define BACKWARD 2
#define LEFT 3
#define RIGHT 4
#define STOP 0

// ---------- Motor Configuration ----------
struct MOTOR_PINS {
  int pinIN1;
  int pinIN2;
  int pinEn;    // this pin is used for PWM (attach/write)
  int pwmChannel; // not used if ledcAttach(pin,freq,res) API is available
};

// Use your pin mapping (same as your working code)
MOTOR_PINS motorPins[4] = {
  {16, 17, 22, 0},  // Back Right
  {18, 19, 23, 1},  // Back Left
  {26, 27, 14, 2},  // Front Right
  {33, 25, 32, 3}   // Front Left
};

#define PWMFreq 1000
#define PWMResolution 8

// speed settings
int speedLevel = 3; // 1..5 (default middle)
const int SPEED_MIN_PWM = 60;   // minimum PWM to actually move motor (tweak if motors stall)
const int SPEED_MAX_PWM = 255;  // max

unsigned long lastRecvTime = 0;
#define SIGNAL_TIMEOUT 1000

// Received packet from ESP-NOW
typedef struct {
  byte xAxisValue;
  byte yAxisValue;
  byte zAxisValue;
} PacketData;
PacketData receiverData;

// Current control mode
// 0 = APP mode (control via bluetooth), 1 = GESTURE mode (control via ESP-NOW)
int currentMode = 1; // default: gesture mode (set to 0 if you prefer app mode default)

// ----------------- Helpers -----------------
int speedLevelToPWM(int lvl) {
  if (lvl < 1) lvl = 1;
  if (lvl > 5) lvl = 5;

  // Adjusted PWM values for realistic slow movement
  // You can tweak these as per your motor response
  int pwmValues[6] = {0, 10, 40, 70, 100, 130};
  return pwmValues[lvl];
}


// low-level motor drive: motorNumber 0..3, dir: +1 forward, -1 backward, 0 stop
void setMotorRaw(int motorNumber, int dir, int pwmVal) {
  if (motorNumber < 0 || motorNumber > 3) return;

  if (dir > 0) {
    digitalWrite(motorPins[motorNumber].pinIN1, HIGH);
    digitalWrite(motorPins[motorNumber].pinIN2, LOW);
  } else if (dir < 0) {
    digitalWrite(motorPins[motorNumber].pinIN1, LOW);
    digitalWrite(motorPins[motorNumber].pinIN2, HIGH);
  } else { // stop
    digitalWrite(motorPins[motorNumber].pinIN1, LOW);
    digitalWrite(motorPins[motorNumber].pinIN2, LOW);
  }

  // Use ledcWrite on the pin (works with several ESP32 core versions where ledcAttach(pin,freq,res) used)
  // If your core expects channels, you may change to ledcWrite(channel, pwmVal).
  ledcWrite(motorPins[motorNumber].pinEn, (dir == 0) ? 0 : abs(pwmVal));
}

void rotateMotor(int motorNumber, int signedSpeed) {
  // signedSpeed positive -> forward, negative -> backward, zero -> stop
  if (signedSpeed > 0) {
    setMotorRaw(motorNumber, +1, signedSpeed);
  } else if (signedSpeed < 0) {
    setMotorRaw(motorNumber, -1, abs(signedSpeed));
  } else {
    setMotorRaw(motorNumber, 0, 0);
  }
}

// High-level movement: uses current speedLevel
void processMovement(int dir) {
  int pwm = speedLevelToPWM(speedLevel);
  switch (dir) {
    case FORWARD:
      rotateMotor(0, -pwm);
      rotateMotor(1, -pwm);
      rotateMotor(2, -pwm);
      rotateMotor(3, -pwm);
      break;
    case BACKWARD:
      rotateMotor(0, pwm);
      rotateMotor(1, pwm);
      rotateMotor(2, pwm);
      rotateMotor(3, pwm);
      break;
    case LEFT:
      rotateMotor(0, -pwm);
      rotateMotor(2, -pwm);
      rotateMotor(1, pwm);
      rotateMotor(3, pwm);
      break;
    case RIGHT:
      rotateMotor(0, pwm);
      rotateMotor(2, pwm);
      rotateMotor(1, -pwm);
      rotateMotor(3, -pwm);
      break;
    case STOP:
    default:
      for (int i = 0; i < 4; i++) rotateMotor(i, 0);
      break;
  }
}

// ----------------- ESP-NOW receive callback (gesture) -----------------
// signature for new core:
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  if (len == sizeof(receiverData)) {
    memcpy(&receiverData, incomingData, sizeof(receiverData));
    Serial.printf("ESP-NOW: X:%d | Y:%d | Z:%d\n", receiverData.xAxisValue, receiverData.yAxisValue, receiverData.zAxisValue);

    // Only act on gesture when in GESTURE mode
    if (currentMode == 1) {
      if (receiverData.yAxisValue < 75)
        processMovement(FORWARD);
      else if (receiverData.yAxisValue > 175)
        processMovement(BACKWARD);
      else if (receiverData.xAxisValue < 75)
        processMovement(LEFT);
      else if (receiverData.xAxisValue > 175)
        processMovement(RIGHT);
      else
        processMovement(STOP);
    }
    lastRecvTime = millis();
  }
}

// ----------------- Bluetooth handling -----------------
String btBuffer = "";

void handleBluetoothInput(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  Serial.print("BT_RX: "); Serial.println(cmd);

  // Mode commands
  if (cmd.equalsIgnoreCase("MODE_GESTURE")) {
    currentMode = 1;
    Serial.println("Mode -> GESTURE");
    SerialBT.println("ACK:MODE_GESTURE");
    return;
  }
  if (cmd.equalsIgnoreCase("MODE_APP")) {
    currentMode = 0;
    Serial.println("Mode -> APP");
    SerialBT.println("ACK:MODE_APP");
    return;
  }

  // Speed command: "SPEED_n" where n is 1..5
  if (cmd.startsWith("SPEED_")) {
    String n = cmd.substring(6);
    int lvl = n.toInt();
    if (lvl >= 1 && lvl <= 5) {
      speedLevel = lvl;
      Serial.printf("Speed set to %d\n", speedLevel);
      SerialBT.print("ACK:SPEED_"); SerialBT.println(speedLevel);
    } else {
      Serial.println("Invalid speed value");
      SerialBT.println("ERR:SPEED");
    }
    return;
  }

  // Short single-letter commands also supported: "F","B","L","R","S"
  if (cmd.equalsIgnoreCase("F") || cmd.equalsIgnoreCase("FORWARD")) {
    // set mode to APP so app control overrides gesture (optional)
    // currentMode = 0;  // uncomment if you want explicit switch
    processMovement(FORWARD);
    SerialBT.println("ACK:FORWARD");
    return;
  }
  if (cmd.equalsIgnoreCase("B") || cmd.equalsIgnoreCase("BACKWARD")) {
    processMovement(BACKWARD);
    SerialBT.println("ACK:BACKWARD");
    return;
  }
  if (cmd.equalsIgnoreCase("L") || cmd.equalsIgnoreCase("LEFT")) {
    processMovement(LEFT);
    SerialBT.println("ACK:LEFT");
    return;
  }
  if (cmd.equalsIgnoreCase("R") || cmd.equalsIgnoreCase("RIGHT")) {
    processMovement(RIGHT);
    SerialBT.println("ACK:RIGHT");
    return;
  }
  if (cmd.equalsIgnoreCase("S") || cmd.equalsIgnoreCase("STOP")) {
    processMovement(STOP);
    SerialBT.println("ACK:STOP");
    return;
  }

  // unrecognized
  SerialBT.println("ERR:UNKNOWN");
}

// ----------------- Setup -----------------
void setupPWM() {
  // Try to use API ledcAttach(pin,freq,resolution) if available in core (works for many users).
  // If your core uses ledcSetup(channel, freq, res) + ledcAttachPin(pin, channel),
  // you can adapt the calls below.
  for (int i = 0; i < 4; i++) {
    pinMode(motorPins[i].pinIN1, OUTPUT);
    pinMode(motorPins[i].pinIN2, OUTPUT);
    // Attach PWM on motorPins[i].pinEn using the newer API
    // ledcAttach(pin, freq, resolution) is available on some cores; if not, change accordingly.
    #if defined(ESP32)
      // Many users have ledcAttach(pin, freq, resolution) available.
      // If your build fails here, replace with:
      // ledcSetup(motorPins[i].pwmChannel, PWMFreq, PWMResolution);
      // ledcAttachPin(motorPins[i].pinEn, motorPins[i].pwmChannel);
      ledcAttach(motorPins[i].pinEn, PWMFreq, PWMResolution);
      ledcWrite(motorPins[i].pinEn, 0);
    #else
      // fallback - should not reach on ESP32
      pinMode(motorPins[i].pinEn, OUTPUT);
    #endif
  }
}

void setup() {
  Serial.begin(115200);
  // Start Bluetooth
  SerialBT.begin("Smart_Wheelchair"); // will show on phone as "Smart_Wheelchair"
  Serial.println("Bluetooth started: Smart_Wheelchair");

  // Setup PWM + motor pins
  setupPWM();

  // Setup WiFi for ESP-NOW (station mode)
  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("❌ ESP-NOW init failed");
    // continue since bluetooth can still work
  } else {
    Serial.println("✅ ESP-NOW Ready");
    esp_now_register_recv_cb(OnDataRecv);
  }

  // Defaults
  currentMode = 1; // start with gesture mode
  speedLevel = 3;
  Serial.println("Receiver setup complete");
}

// ----------------- Main loop -----------------
void loop() {
  // 1) Bluetooth input handling - read lines or single characters robustly
  if (SerialBT.available()) {
    // Read everything available (some sends do not include newline)
    String s = SerialBT.readStringUntil('\n'); // read until newline if present
    if (s.length() == 0) {
      // fallback: read whatever is available without waiting for newline
      int bytes = SerialBT.available();
      if (bytes > 0) {
        char buf[128];
        int r = SerialBT.readBytes(buf, min(bytes, 127));
        buf[r] = 0;
        s = String(buf);
      }
    }
    s.trim();
    if (s.length() > 0) handleBluetoothInput(s);
  }

  // 2) If using APP mode and no BT messages, we still keep last command active (buttons are stateless)
  // 3) Gesture timeout: if no ESP-NOW packet for SIGNAL_TIMEOUT and in GESTURE mode, stop
  if (currentMode == 1) {
    if (millis() - lastRecvTime > SIGNAL_TIMEOUT) {
      processMovement(STOP);
    }
  }
  // Small delay to avoid hogging CPU
  delay(10);
}
