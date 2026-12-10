/*
  BNO085 to ESP32-S3 over I2C (Stemma QT cable)

  Stemma QT wire   Function   ESP32-S3 pin
  Red              3.3V       3V3 (never use 5V)
  Black            GND        GND
  Blue             SDA        GPIO 8
  Yellow           SCL        GPIO 9

  Default I2C address: 0x4A. The PS0 and PS1 pins change it.
  If your board uses different pins, change SDA_PIN and SCL_PIN below.

  Output: roll,pitch,yaw (degrees) at 115200 baud, one line per sample.
*/

#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include <math.h>

#define BNO08X_RESET -1
Adafruit_BNO08x bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;

const int SDA_PIN = 8;
const int SCL_PIN = 9;

void setup(void) {
  Serial.begin(115200);
  while (!Serial) delay(10);

  Serial.println("Initializing BNO085 over I2C...");

  Wire.begin(SDA_PIN, SCL_PIN);

  if (!bno08x.begin_I2C()) {
    Serial.println("BNO085 not found - check I2C wiring!");
    while (1) delay(10);
  }

  Serial.println("BNO085 found successfully via I2C!");
  bno08x.enableReport(SH2_GAME_ROTATION_VECTOR);
}

void loop(void) {
  if (bno08x.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
      float qw = sensorValue.un.gameRotationVector.real;
      float qx = sensorValue.un.gameRotationVector.i;
      float qy = sensorValue.un.gameRotationVector.j;
      float qz = sensorValue.un.gameRotationVector.k;

      float norm = sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
      if (norm > 0.0f) {
        qw /= norm;
        qx /= norm;
        qy /= norm;
        qz /= norm;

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
      }
    }
  }
  delay(20);
}