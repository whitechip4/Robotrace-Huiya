#include "lsm6dsv16x_protocol.h"

static int16_t ReadInt16Le(const uint8_t* bytes) {
  const uint16_t bits =
      (uint16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
  // Avoid implementation-defined conversion of unsigned values > INT16_MAX.
  const int32_t value =
      bits < UINT16_C(0x8000) ? (int32_t)bits : (int32_t)bits - 65536;
  return (int16_t)value;
}

bool Lsm6dsv16xMakeRead(uint8_t address, size_t data_size, uint8_t* tx,
                        size_t capacity) {
  if (tx == NULL || address > 0x7fU || data_size == 0U ||
      data_size > 128U - (size_t)address || capacity <= data_size) {
    return false;
  }
  tx[0] = (uint8_t)(address | 0x80U);
  for (size_t i = 1; i <= data_size; ++i) {
    tx[i] = 0;
  }
  return true;
}

bool Lsm6dsv16xDecodeSample(uint8_t status, const uint8_t* rx, size_t size,
                            ImuRawSample* output) {
  if (rx == NULL || output == NULL || size != kLsm6dsv16xFrameSize) {
    return false;
  }
  ImuRawSample decoded = {0};
  // DS13510 STATUS_REG: XLDA bit 0, GDA bit 1. Other bits are unrelated.
  if ((status & 0x01U) != 0U) {
    decoded.ready |= kImuReadyAccel;
    for (size_t i = 0; i < 3; ++i) {
      decoded.accel[i] = ReadInt16Le(&rx[7U + 2U * i]);
    }
  }
  if ((status & 0x02U) != 0U) {
    decoded.ready |= kImuReadyGyro;
    for (size_t i = 0; i < 3; ++i) {
      decoded.gyro[i] = ReadInt16Le(&rx[1U + 2U * i]);
    }
  }
  *output = decoded;
  return true;
}
