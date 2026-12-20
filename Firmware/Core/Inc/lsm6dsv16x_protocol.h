#ifndef HUIYA_CORE_INC_LSM6DSV16X_PROTOCOL_H_
#define HUIYA_CORE_INC_LSM6DSV16X_PROTOCOL_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "imu_types.h"

static const int32_t kLsm6dsv16xWhoAmIReg = 0x0f;
static const int32_t kLsm6dsv16xWhoAmIValue = 0x70;
static const int32_t kLsm6dsv16xStatusReg = 0x1e;
static const int32_t kLsm6dsv16xGyroReg = 0x22;
static const int32_t kLsm6dsv16xFrameSize = 13;

// SPI primary interface, 8-bit words, read command followed by zero dummy
// bytes. Does not start I/O. Requires IF_INC=1 for multi-register reads.
// Invalid arguments leave tx untouched. The runtime owns CS and buffer
// lifetime.
bool Lsm6dsv16xMakeRead(uint8_t address, size_t data_size, uint8_t* tx,
                        size_t capacity);

// Full-duplex RX: discard command-phase byte, then OUTX_L_G..OUTZ_H_A.
// status must belong to this successful acquisition. XLDA/GDA are independent.
// Unknown status bits (e.g. temperature ready) do not mark either sensor
// fresh. Exact frame size required; invalid arguments leave output untouched.
// Runtime must gate use on normal DMA/SPI completion, not call on partial/error
// transfers, and consume each completion once. BDU must have been enabled.
bool Lsm6dsv16xDecodeSample(uint8_t status, const uint8_t* rx, size_t size,
                            ImuRawSample* output);

#endif  // HUIYA_CORE_INC_LSM6DSV16X_PROTOCOL_H_
