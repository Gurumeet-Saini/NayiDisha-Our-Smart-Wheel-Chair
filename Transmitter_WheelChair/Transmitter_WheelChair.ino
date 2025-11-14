#include <esp_now.h>
#include <WiFi.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
#include "Wire.h"
#endif

// ✅ Replace this with your RECEIVER MAC address
uint8_t receiverMacAddress[] = {};

// ---------- Data structure ----------
struct PacketData {
  byte xAxisValue;
  byte yAxisValue;
  byte zAxisValue;
};
PacketData data;

// ---------- MPU6050 setup ----------
MPU6050 mpu;
bool dmpReady = false;
uint8_t fifoBuffer[64];
Quaternion q;
VectorFloat gravity;
float ypr[3];

// ---------- New ESP-NOW Send Callback (Arduino Core 3.x+) ----------
void OnDataSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  Serial.print("Send Status: ");
  if (status == ESP_NOW_SEND_SUCCESS)
    Serial.println("✅ Delivery Success");
  else
    Serial.println("❌ Delivery Fail");
}

// ---------- MPU Initialization ----------
void setupMPU() {
  Wire.begin();
  Wire.setClock(400000);
  mpu.initialize();

  if (mpu.testConnection())
    Serial.println("✅ MPU6050 connected");
  else
    Serial.println("❌ MPU6050 connection failed");

  uint8_t devStatus = mpu.dmpInitialize();

  if (devStatus == 0) {
    mpu.CalibrateAccel(6);
    mpu.CalibrateGyro(6);
    mpu.setDMPEnabled(true);
    dmpReady = true;
    Serial.println("✅ DMP ready");
  } else {
    Serial.print("❌ DMP init failed (code ");
    Serial.print(devStatus);
    Serial.println(")");
  }
}

// ---------- Setup ----------
void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("❌ ESP-NOW init failed");
    return;
  }
  Serial.println("✅ ESP-NOW initialized");

  // Register send callback (latest format)
  esp_now_register_send_cb(OnDataSent);

  // Add peer (receiver)
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, receiverMacAddress, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("❌ Failed to add peer");
    return;
  }
  Serial.println("✅ Peer added successfully");

  setupMPU();
}

// ---------- Main Loop ----------
void loop() {
  if (!dmpReady) return;

  if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

    // Convert angles to degrees
    int x = constrain(ypr[2] * 180 / M_PI, -90, 90);
    int y = constrain(ypr[1] * 180 / M_PI, -90, 90);
    int z = constrain(ypr[0] * 180 / M_PI, -90, 90);

    // Map to 0–254 range for transmission
    data.xAxisValue = map(x, -90, 90, 0, 254);
    data.yAxisValue = map(y, -90, 90, 0, 254);
    data.zAxisValue = map(z, -90, 90, 0, 254);

    // Send via ESP-NOW
    esp_err_t result = esp_now_send(receiverMacAddress, (uint8_t*)&data, sizeof(data));

    Serial.printf("X: %d | Y: %d | Z: %d | Send Result: %s\n",
                  x, y, z, result == ESP_OK ? "Success ✅" : "Fail ❌");

    delay(100);
  }
}
