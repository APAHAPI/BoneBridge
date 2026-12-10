/*
  BNO085 to ESP32-S3 over SPI (normal wiring)

  Function   ESP32-S3 pin
  3.3V/VIN   3V3 (never use 5V)
  GND        GND
  SDA        GPIO 13
  SCL        GPIO 12
  DI         GPIO 11
  CS         GPIO 10
  INT        GPIO 9
  RST        GPIO 8
  P0         3.3V/VIN
  P1         3.3V/VIN

  The PS0 and PS1 pins must be HIGH to trigger SPI protocol.
  If your board uses different pins, change SDA_PIN and SCL_PIN below.

  Output: roll,pitch,yaw (degrees) at 115200 baud, one line per sample.
*/

#include <Adafruit_BNO08x.h>
#include <SPI.h>
#include <math.h>

#define BNO_CS  10
#define BNO_INT 9
#define BNO_RST 8

Adafruit_BNO08x bno(BNO_RST);
sh2_SensorValue_t sensorValue;

float qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f;

void setup(void) {
  Serial.begin(115200);
  while (!Serial) delay(10);

  Serial.println("Initializing BNO085 via SPI...");

  // Initialize via SPI using CS and INT pins
  if (!bno.begin_SPI(BNO_CS, BNO_INT)) {
    Serial.println("Failed to find BNO085 over SPI!");
    while (1) delay(10);
  }

  Serial.println("BNO085 found over SPI!");
  bno.enableReport(SH2_GAME_ROTATION_VECTOR);
}

void loop(void) {
  if (bno.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
      float raw_w = sensorValue.un.gameRotationVector.real;
      float raw_x = sensorValue.un.gameRotationVector.i;
      float raw_y = sensorValue.un.gameRotationVector.j;
      float raw_z = sensorValue.un.gameRotationVector.k;

      float norm = sqrt(raw_w * raw_w + raw_x * raw_x + raw_y * raw_y + raw_z * raw_z);
      if (norm > 0.0f) {
        qw = raw_w / norm;
        qx = raw_x / norm;
        qy = raw_y / norm;
        qz = raw_z / norm;
      }
    }
  }

  // Roll (x-axis rotation)
  float sinr_cosp = 2.0f * (qw * qx + qy * qz);
  float cosr_cosp = 1.0f - 2.0f * (qx * qx + qy * qy);
  float roll = atan2(sinr_cosp, cosr_cosp);

  // Pitch (y-axis rotation), clamped to avoid asin domain errors near +-1
  float sinp = 2.0f * (qw * qy - qz * qx);
  float pitch;
  if (sinp >= 1.0f) {
    pitch = (float)M_PI / 2.0f;
  } else if (sinp <= -1.0f) {
    pitch = -(float)M_PI / 2.0f;
  } else {
    pitch = asin(sinp);
  }

  // Yaw (z-axis rotation)
  float siny_cosp = 2.0f * (qw * qz + qx * qy);
  float cosy_cosp = 1.0f - 2.0f * (qy * qy + qz * qz);
  float yaw = atan2(siny_cosp, cosy_cosp);

  float rad_to_deg = 180.0f / (float)M_PI;
  Serial.print(roll * rad_to_deg, 3);
  Serial.print(",");
  Serial.print(pitch * rad_to_deg, 3);
  Serial.print(",");
  Serial.println(yaw * rad_to_deg, 3);

  delay(20);
}