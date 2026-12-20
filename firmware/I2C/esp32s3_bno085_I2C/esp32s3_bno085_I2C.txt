/*
  BNO085 to ESP32-S3 over I2C (Stemma QT cable)

  Stemma QT wire   Function   ESP32-S3 pin
  Red              3.3V       3V3 (never use 5V)
  Black            GND        GND
  Blue             SDA        GPIO 8
  Yellow           SCL        GPIO 9

  Default I2C address: 0x4A. The PS0 and PS1 pins change it.
  If your board uses different pins, change SDA_PIN and SCL_PIN below.

  Output: w,x,y,z (unit quaternion) at 115200 baud, one line per sample.
  Reports run at 50 Hz. The loop polls every 1 ms, so no sample is missed.
  Keep the sensor still for
  the first few seconds after power on, while the gyro calibrates.
*/

#include <Wire.h>
#include <Adafruit_BNO08x.h>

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
  // 20 ms reports, and a 1 ms poll catches every one
  bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 20000);
}

void loop(void) {
  if (bno08x.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
      float qw = sensorValue.un.gameRotationVector.real;
      float qx = sensorValue.un.gameRotationVector.i;
      float qy = sensorValue.un.gameRotationVector.j;
      float qz = sensorValue.un.gameRotationVector.k;

      float norm = sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
      if (norm > 0.0) {
        Serial.print(qw / norm, 5);
        Serial.print(",");
        Serial.print(qx / norm, 5);
        Serial.print(",");
        Serial.print(qy / norm, 5);
        Serial.print(",");
        Serial.println(qz / norm, 5);
      }
    }
  }
  delay(1);
}
