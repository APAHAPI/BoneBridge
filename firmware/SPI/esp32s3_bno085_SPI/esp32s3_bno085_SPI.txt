/*
  BNO085 to ESP32-S3 over SPI (normal wiring)

Function   ESP32-S3 pin
3.3V/VIN   3V3 (never use 5V)
GND        GND
SDA        GPIO 13
SCL        GPIO 12
DI	   GPIO 11
CS	   GPIO 10
INT	   GPIO 9
RST	   GPIO 8
P0	   3.3V/VIN
P1	   3.3V/VIN


  The PS0 and PS1 pins must be HIGH to trigger SPI protocol.
  If your board uses different pins, change BNO_CS, BNO_INT and BNO_RST below.

  Output: w,x,y,z (unit quaternion) at 115200 baud, one line per sample.
  Reports run at 50 Hz. The loop polls every 1 ms, so no sample is missed.
  Keep the sensor still for
  the first few seconds after power on, while the gyro calibrates.
*/

#include <Adafruit_BNO08x.h>
#include <SPI.h>

#define BNO_CS  10
#define BNO_INT 9
#define BNO_RST 8

Adafruit_BNO08x bno(BNO_RST);
sh2_SensorValue_t sensorValue;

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
  // 20 ms reports, and a 1 ms poll catches every one
  bno.enableReport(SH2_GAME_ROTATION_VECTOR, 20000);
}

void loop(void) {
  if (bno.getSensorEvent(&sensorValue)) {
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
