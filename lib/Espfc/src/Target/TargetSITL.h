#pragma once

#include <cstdint>
#include "Device/SerialDevice.h"
#include "Device/SerialPty.h"
#include "Device/SerialUdp.h"

// SITL uses synthetic input transport, not hardware receiver pins.
#define ESPFC_INPUT
#define ESPFC_INPUT_PIN -1

#define ESPFC_OUTPUT_COUNT 4 // 4 is minimum
#define ESPFC_OUTPUT_0 1
#define ESPFC_OUTPUT_1 2
#define ESPFC_OUTPUT_2 3
#define ESPFC_OUTPUT_3 4

#define ESPFC_OUTPUT_PROTOCOL ESC_PROTOCOL_DISABLED
#define ESPFC_FEATURE_MASK (0)
#define ESPFC_MAVLINK_HIL_DEFAULT 1
#define ESPFC_DEV_PRESET_MODES

// Serial 0 is MAVLink-over-UDP for Gazebo/HIL bridge.
#define ESPFC_SERIAL_0
#define ESPFC_SERIAL_0_DEV Espfc::Device::sitlSerial0
#define ESPFC_SERIAL_0_DEV_T Espfc::Device::SerialUdp
#define ESPFC_SERIAL_0_TX -1
#define ESPFC_SERIAL_0_RX -1
#define ESPFC_SERIAL_0_FN (SERIAL_FUNCTION_TELEMETRY_MAVLINK)
#define ESPFC_SERIAL_0_BAUD (SERIAL_SPEED_115200)
#define ESPFC_SERIAL_0_BBAUD (SERIAL_SPEED_NONE)

// Expose dedicated MSP endpoint for Betaflight/CLI over a pseudo-terminal.
#define ESPFC_SERIAL_1
#define ESPFC_SERIAL_1_DEV Espfc::Device::sitlSerial1
#define ESPFC_SERIAL_1_DEV_T Espfc::Device::SerialPty
#define ESPFC_SERIAL_1_TX -1
#define ESPFC_SERIAL_1_RX -1
#define ESPFC_SERIAL_1_FN (SERIAL_FUNCTION_MSP)
#define ESPFC_SERIAL_1_BAUD (SERIAL_SPEED_115200)
#define ESPFC_SERIAL_1_BBAUD (SERIAL_SPEED_NONE)

#define ESPFC_SERIAL_DEBUG_PORT SERIAL_UART_0
#define SERIAL_TX_FIFO_SIZE 0xFF

#define ESPFC_GYRO_I2C_RATE_MAX 2000
#define ESPFC_GYRO_SPI_RATE_MAX 8000

#define ESPFC_BUZZER_PIN -1
#define ESPFC_BUTTON_PIN -1
#define ESPFC_LED_PIN -1

inline void targetReset()
{
}

inline uint32_t getBoardId0()
{
  return 0;
}

inline uint32_t getBoardId1()
{
  return 0;
}

inline uint32_t getBoardId2()
{
  return 0;
}

inline uint32_t targetCpuFreq()
{
  return 1;
}

inline uint32_t targetFreeHeap()
{
  return 1;
}

namespace Espfc {

template<typename T>
inline int targetSerialInit(T& dev, const SerialDeviceConfig& conf)
{
  dev.begin(conf);
  return 1;
}

}
