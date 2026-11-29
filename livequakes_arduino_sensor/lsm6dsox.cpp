#include "lsm6dsox.h"
#include <Wire.h>

LSM6DSOX::LSM6DSOX(uint8_t addr) : _addr(addr) {}

void LSM6DSOX::writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(_addr);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

uint8_t LSM6DSOX::readReg(uint8_t reg) {
  uint8_t value = 0;
  readRegs(reg, &value, 1);
  return value;
}

void LSM6DSOX::readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(_addr);
  Wire.write(reg);
  Wire.endTransmission(false);  // repeated start, keep the bus held
  Wire.requestFrom((int)_addr, (int)len);
  for (uint8_t i = 0; i < len && Wire.available(); i++) {
    buf[i] = Wire.read();
  }
}

bool LSM6DSOX::begin() {
  uint8_t who = readReg(WHO_AM_I);
  if (who != CHIP_ID) {
    Serial.print("LSM6DSOX not found (WHO_AM_I=0x");
    Serial.print(who, HEX);
    Serial.println(")");
    return false;
  }

  // Software reset, then wait for the bit to self-clear (same as the
  // MicroPython driver).
  writeReg(CTRL3_C, SW_RESET);
  for (int i = 0; i < 100; i++) {
    if ((readReg(CTRL3_C) & SW_RESET) == 0) break;
    delay(10);
  }

  writeReg(CTRL3_C, BDU_IF_INC);     // block-data-update + register auto-increment
  writeReg(CTRL1_XL, ODR_104HZ_FS_2G);  // 104 Hz output data rate, +/-2g range
  delay(200);  // let the new ODR settle, same as the MicroPython driver

  return true;
}

void LSM6DSOX::acceleration(float &x, float &y, float &z) {
  uint8_t raw[6];
  readRegs(OUTX_L_A, raw, 6);

  int16_t rx = (int16_t)((raw[1] << 8) | raw[0]);
  int16_t ry = (int16_t)((raw[3] << 8) | raw[2]);
  int16_t rz = (int16_t)((raw[5] << 8) | raw[4]);

  const float scale = SENSITIVITY_2G_MG / 1000.0f;  // mg/LSB -> g/LSB
  x = rx * scale;
  y = ry * scale;
  z = rz * scale;
}
