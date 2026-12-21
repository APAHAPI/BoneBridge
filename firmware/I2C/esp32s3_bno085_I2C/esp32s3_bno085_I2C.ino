/*
  BNO085 to ESP32-S3 over I2C

  BNO085 pin   Function   ESP32-S3 pin
  3.3V         3.3V       3V3 (never use 5V)
  GND          GND        GND
  SDA          SDA        GPIO 8
  SCL          SCL        GPIO 9

  Works with any BNO085 board, not only one brand. The sketch tries I2C
  address 0x4A, then 0x4B, so boards with ADD, SA0 or DI tied high work too.
  For I2C mode, PS0 and PS1 must be LOW. Most boards pull them low, but if
  your board does not put them low, wire PS0 and PS1 to GND.
  If your board has a RST pin, wire it to BNO_RST and change the value below.
  If your board uses different pins, change SDA_PIN and SCL_PIN below.

  Output: w,x,y,z (unit quaternion) at 115200 baud, one line per sample.
  Reports run at 50 Hz. The loop polls every 1 ms, so no sample is missed.
  Keep the sensor still for
  the first few seconds after power on, while the gyro calibrates.
*/

#include <Wire.h>
#include <Adafruit_BNO08x.h>

#define BNO_RST -1

Adafruit_BNO08x bno08x(BNO_RST);
sh2_SensorValue_t sensorValue;

const int SDA_PIN = 8;
const int SCL_PIN = 9;

// Try both BNO085 I2C addresses a few times while the sensor boots.
uint8_t startSensor(void) {
  const uint8_t addresses[] = {0x4A, 0x4B};
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    for (uint8_t i = 0; i < 2; i++) {
      if (bno08x.begin_I2C(addresses[i])) return addresses[i];
    }
    delay(100);
  }
  return 0;
}

// Print every I2C address that answers, to help with wiring problems.
void scanBus(void) {
  Serial.println("I2C scan:");
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print("  0x");
      Serial.println(addr, HEX);
      found++;
    }
  }
  if (found == 0) Serial.println("  no I2C device answered");
}

void setup(void) {
  Serial.begin(115200);
  while (!Serial) delay(10);

  Serial.println("Initializing BNO085 over I2C...");

  Wire.begin(SDA_PIN, SCL_PIN);
  delay(50);  // let the sensor finish its power-up boot

  uint8_t addr = startSensor();
  if (addr == 0) {
    Serial.println("BNO085 not found - check I2C wiring, PS0/PS1 to GND and SDA/SCL!");
    scanBus();
    while (1) delay(10);
  }

  Serial.print("BNO085 found via I2C at 0x");
  Serial.println(addr, HEX);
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
