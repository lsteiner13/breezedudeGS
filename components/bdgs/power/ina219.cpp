#include "ina219.h"

#include <stdint.h>

#include "bd_board.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "sdkconfig.h"

static const char* TAG = "ina219";

static constexpr uint8_t INA219_ADDR = 0x40;
static constexpr uint32_t I2C_SPEED_HZ = 400000;
static constexpr int I2C_TIMEOUT_MS = 20;

static constexpr uint8_t REG_CONFIG = 0x00;
static constexpr uint8_t REG_SHUNT = 0x01;  // signed, 10 uV per LSB
static constexpr uint8_t REG_BUS = 0x02;    // bits 15..3 = voltage in 4 mV steps, bit 0 = math overflow

// Config register:
//   BRNG    = 1    bus range 32 V
//   PGA     = 11   shunt range +-320 mV  -> +-3.2 A with 0.1 ohm, 100 uV (= 1 mA) per step
//   BADC    = 1111 128 samples averaged (68 ms)
//   SADC    = 1111 128 samples averaged (68 ms)
//   MODE    = 111  shunt + bus, continuous
static constexpr uint16_t INA219_CONFIG = 0x3FFF;
// Same configuration with MODE = 000 (power-down)
static constexpr uint16_t INA219_CONFIG_POWERDOWN = INA219_CONFIG & ~0x0007;

static i2c_master_bus_handle_t s_bus = nullptr;
static i2c_master_dev_handle_t s_dev = nullptr;

static bool writeReg(uint8_t reg, uint16_t value) {
  const uint8_t buf[3] = {reg, (uint8_t)(value >> 8), (uint8_t)(value & 0xFF)};
  return i2c_master_transmit(s_dev, buf, sizeof(buf), I2C_TIMEOUT_MS) == ESP_OK;
}

static bool readReg(uint8_t reg, uint16_t* value) {
  uint8_t rx[2] = {0, 0};
  if (i2c_master_transmit_receive(s_dev, &reg, 1, rx, sizeof(rx), I2C_TIMEOUT_MS) != ESP_OK) {
    return false;
  }
  *value = (uint16_t)((rx[0] << 8) | rx[1]);  // registers are big endian
  return true;
}

// Brings up the I2C bus on the pins and registers the chip as device.
static bool busOpen(int sda, int scl) {
  if (s_bus) return true;

  i2c_master_bus_config_t bus_cfg = {};
  bus_cfg.i2c_port = I2C_NUM_0;
  bus_cfg.sda_io_num = (gpio_num_t)sda;
  bus_cfg.scl_io_num = (gpio_num_t)scl;
  bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
  bus_cfg.glitch_ignore_cnt = 7;
  // The Arduino Wire library the previous firmware used did the same: boards
  // without their own pull-ups still work, boards with them are unaffected.
  bus_cfg.flags.enable_internal_pullup = true;

  esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "I2C bus on SDA=%d SCL=%d failed: %s", sda, scl, esp_err_to_name(err));
    s_bus = nullptr;
    return false;
  }

  i2c_device_config_t dev_cfg = {};
  dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  dev_cfg.device_address = INA219_ADDR;
  dev_cfg.scl_speed_hz = I2C_SPEED_HZ;
  err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "adding the INA219 failed: %s", esp_err_to_name(err));
    i2c_del_master_bus(s_bus);
    s_bus = nullptr;
    s_dev = nullptr;
    return false;
  }
  return true;
}

static bool pinUsable(int pin) {
  if (pin <= 0 || !GPIO_IS_VALID_GPIO(pin)) {
    return false;  // 0 is also what the settings store for "default pin"
  }

  // Everything the board map hands to other functions.
  const int taken[] = {BD_PIN_LORA_SCK,  BD_PIN_LORA_MISO,   BD_PIN_LORA_MOSI, BD_PIN_LORA_CS,
                       BD_PIN_LORA_RESET, BD_PIN_LORA_DIO1,  BD_PIN_LORA_BUSY, BD_PIN_LED,
                       BD_PIN_USER_BUTTON, BD_PIN_VEXT_CTRL, BD_PIN_ADC_CTRL,  BD_PIN_ADC_BATTERY};
  for (int t : taken) {
    if (t == pin) return false;
  }

#if CONFIG_IDF_TARGET_ESP32S3
  // 19/20 USB, 26-32 flash, 43/44 UART0 console
  if (pin == 19 || pin == 20 || (pin >= 26 && pin <= 32) || pin == 43 || pin == 44) return false;
#elif CONFIG_IDF_TARGET_ESP32C6
  // 12/13 USB, 16/17 UART0 console, 24-30 flash
  if (pin == 12 || pin == 13 || pin == 16 || pin == 17 || (pin >= 24 && pin <= 30)) return false;
#endif
  return true;
}

bool ina219ValidPins(int sda, int scl) {
  return sda != scl && pinUsable(sda) && pinUsable(scl);
}

bool ina219Begin(int sda, int scl) {
  ina219End();
  if (!ina219ValidPins(sda, scl)) {
    return false;
  }
  if (!busOpen(sda, scl)) {
    return false;
  }

  uint16_t readback = 0;
  if (!writeReg(REG_CONFIG, INA219_CONFIG) || !readReg(REG_CONFIG, &readback) ||
      readback != INA219_CONFIG) {
    ina219End();
    return false;
  }
  return true;
}

void ina219End() {
  if (s_dev) {
    i2c_master_bus_rm_device(s_dev);
    s_dev = nullptr;
  }
  if (s_bus) {
    i2c_del_master_bus(s_bus);
    s_bus = nullptr;
  }
}

void ina219PowerDown(int sda, int scl) {
  if (!s_bus) {
    if (!ina219ValidPins(sda, scl) || !busOpen(sda, scl)) {
      return;
    }
  }
  writeReg(REG_CONFIG, INA219_CONFIG_POWERDOWN);
  ina219End();
}

bool ina219Read(float* busVolts, float* amps) {
  if (!s_dev) {
    return false;
  }

  uint16_t rawBus = 0;
  uint16_t rawShunt = 0;
  if (!readReg(REG_BUS, &rawBus) || !readReg(REG_SHUNT, &rawShunt)) {
    return false;
  }
  if (rawBus & 0x0001) {  // math overflow flag
    return false;
  }

  const uint16_t busSteps = rawBus >> 3;
  if (busSteps == 0) {  // no conversion finished yet
    return false;
  }

  *busVolts = busSteps * 0.004f;
  *amps = ((int16_t)rawShunt * 0.00001f) / INA219_SHUNT_OHMS;
  return true;
}
