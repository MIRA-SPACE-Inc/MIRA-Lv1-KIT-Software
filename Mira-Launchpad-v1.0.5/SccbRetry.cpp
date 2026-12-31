#include <Arduino.h>
#include <driver/i2c.h>

// Optional CLI link wrapper for the precompiled camera driver. This sample
// owns I2C1 for SCCB; sensor transfers on I2C0 never pass through this routine.
extern "C" int __wrap_SCCB_Write16(uint8_t address, uint16_t reg, uint8_t value) {
  const uint8_t bytes[] = {uint8_t(reg >> 8), uint8_t(reg), value};
  const bool ov3660Address = address == 0x3c;
  const unsigned attempts = ov3660Address ? 6 : 1;
  if (ov3660Address) delay(2);
  for (unsigned attempt = 0; attempt < attempts; ++attempt) {
    const esp_err_t result = i2c_master_write_to_device(I2C_NUM_1, address, bytes, sizeof(bytes), pdMS_TO_TICKS(50));
    if (result == ESP_OK) {
      if (attempt) Serial.printf("CAM SCCB retry recovered reg=0x%04X, attempt=%u\n", unsigned(reg), attempt+1);
      return 0;
    }
    if (attempt + 1 == attempts)
      Serial.printf("CAM SCCB reg=0x%04X attempts=%u error=%s\n", unsigned(reg), attempts, esp_err_to_name(result));
    else delay(6 + 4 * attempt);
  }
  return -1;
}
