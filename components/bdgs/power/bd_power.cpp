#include "bd_power.h"

#include <time.h>

#include "bd_board.h"
#include "bd_console.h"
#include "bd_net.h"
#include "bd_state.h"
#include "bd_stats.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_pm.h"
#include "esp_sleep.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "helper.h"
#include "ina219.h"
#include "sdkconfig.h"

static const char* TAG = "power";

static constexpr uint8_t BATTERY_ADC_SAMPLES = 12;
static constexpr uint32_t BATTERY_MEASUREMENT_INTERVAL_MS = 15000UL;
static constexpr float BATTERY_LOW_PASS_ALPHA = 0.18f;
static constexpr float BATTERY_DIVIDER_RATIO = CONFIG_BDGS_BATTERY_DIVIDER_RATIO_MILLI / 1000.0f;
static constexpr float BATTERY_UNDERVOLTAGE_THRESHOLD = 3.1f;                 // Volt
static constexpr uint64_t LOW_BATTERY_SLEEP_SECONDS = 12ULL * 60ULL * 60ULL;  // 12 hours

static float s_filtered_voltage = NAN;
static uint32_t s_last_measurement_ms = 0;
static bool s_measurement_settled = false;
static uint32_t s_last_sleep_check_ms = 0;

static esp_pm_lock_handle_t s_no_sleep_lock = nullptr;
static int s_hold_count = 0;
static bool s_boot_hold_active = false;

// --- INA219 power monitor ---------------------------------------------------
// Optional current/voltage sensor on I2C. While it delivers valid readings its
// bus voltage replaces the ADC divider measurement of the battery, and voltage,
// current and power go into the APRS status. It runs whenever it is enabled,
// independent of "battery powered": it is just as useful on USB or solar supply.
//
// Everything below runs in the power task only. The web task asks for a restart
// of the sensor through a flag instead of touching the I2C bus itself.
static constexpr uint32_t INA_SAMPLE_INTERVAL_MS = 5000UL;
static constexpr uint32_t INA_RETRY_INTERVAL_MS = 30000UL;
static constexpr uint32_t INA_FIRST_SAMPLE_DELAY_MS = 300UL;  // first averaged conversion takes ~140 ms
static constexpr uint8_t INA_MAX_FAILURES = 3;
static constexpr float INA_MIN_VOLTAGE = 2.0f;
static constexpr float INA_MAX_VOLTAGE = 26.0f;
static constexpr float INA_VOLTAGE_ALPHA = 0.07f;    // ~70 s time constant at 5 s sampling
static constexpr float INA_CURRENT_ALPHA = 0.2f;     // ~25 s time constant for responsive solar tracking

static bool s_ina_initialised = false;  // chip answered and is configured
static bool s_ina_active = false;       // last reading was valid -> replaces the ADC measurement
static volatile bool s_ina_reconfigure = false;
static uint8_t s_ina_failures = 0;
static uint32_t s_ina_last_init_attempt_ms = 0;
static uint32_t s_ina_next_sample_ms = 0;
static float s_ina_bus_voltage = NAN;  // last raw bus voltage
static float s_ina_voltage_avg = NAN;
static float s_ina_current_avg = NAN;
static float s_ina_power_avg = NAN;

// --- Netto-Energie (RAM only) ---
static float s_net_energy_wh = 0.0f;

int bd_power_ina219_sda() {
  return settings.ina219Sda ? settings.ina219Sda : CONFIG_BDGS_PIN_INA219_SDA;
}

int bd_power_ina219_scl() {
  return settings.ina219Scl ? settings.ina219Scl : CONFIG_BDGS_PIN_INA219_SCL;
}

bool bd_power_ina219_values(float* voltage, float* current, float* power) {
  if (!s_ina_active || isnan(s_ina_voltage_avg) || isnan(s_ina_current_avg) ||
      isnan(s_ina_power_avg)) {
    return false;
  }
  *voltage = s_ina_voltage_avg;
  *current = s_ina_current_avg;
  *power = s_ina_power_avg;
  return true;
}

void bd_power_reconfigure_ina219() { s_ina_reconfigure = true; }

static void clear_ina_values() {
  s_ina_active = false;
  s_ina_failures = 0;
  s_ina_bus_voltage = NAN;
  s_ina_voltage_avg = NAN;
  s_ina_current_avg = NAN;
  s_ina_power_avg = NAN;
  aprs.setIna219Data(NAN, NAN, NAN);
}

static void update_ina219() {
  if (s_ina_reconfigure) {
    // Enable flag or pins changed: drop the old setup, start over right away.
    s_ina_reconfigure = false;
    if (s_ina_initialised) {
      ina219PowerDown(bd_power_ina219_sda(), bd_power_ina219_scl());  // I2C is up, pins unused
      s_ina_initialised = false;
    }
    s_ina_last_init_attempt_ms = 0;
    clear_ina_values();
  }

  if (!settings.ina219Enabled) {
    if (s_ina_initialised) {
      ina219PowerDown(bd_power_ina219_sda(), bd_power_ina219_scl());  // also stops I2C
      s_ina_initialised = false;
    }
    bd_board_vext(false);                     // cut VEXT rail power
    if (s_ina_active || !isnan(s_ina_voltage_avg)) clear_ina_values();
    return;
  }

  const uint32_t now = millis();

  if (!s_ina_initialised) {
    if (s_ina_last_init_attempt_ms != 0 &&
        (now - s_ina_last_init_attempt_ms) < INA_RETRY_INTERVAL_MS) {
      return;
    }
    s_ina_last_init_attempt_ms = now ? now : 1;
    bd_board_vext(true);                    // power the VEXT rail for INA219
    const int sda = bd_power_ina219_sda();
    const int scl = bd_power_ina219_scl();
    if (!ina219Begin(sda, scl)) {
      ESP_LOGW(TAG, "INA219 not found on SDA=%d SCL=%d", sda, scl);
      return;
    }
    ESP_LOGI(TAG, "INA219 ready on SDA=%d SCL=%d", sda, scl);
    s_ina_initialised = true;
    s_ina_failures = 0;
    s_ina_next_sample_ms = now + INA_FIRST_SAMPLE_DELAY_MS;
    return;
  }

  if ((int32_t)(now - s_ina_next_sample_ms) < 0) return;
  s_ina_next_sample_ms = now + INA_SAMPLE_INTERVAL_MS;

  float voltage = NAN;
  float current = NAN;
  if (ina219Read(&voltage, &current) && voltage >= INA_MIN_VOLTAGE && voltage <= INA_MAX_VOLTAGE) {
    const float power = voltage * current;
    s_ina_failures = 0;
    s_ina_bus_voltage = voltage;
    if (isnan(s_ina_voltage_avg) || isnan(s_ina_current_avg) || isnan(s_ina_power_avg)) {
      s_ina_voltage_avg = voltage;
      s_ina_current_avg = current;
      s_ina_power_avg = power;
    } else {
      s_ina_voltage_avg += INA_VOLTAGE_ALPHA * (voltage - s_ina_voltage_avg);
      s_ina_current_avg += INA_CURRENT_ALPHA * (current - s_ina_current_avg);
      s_ina_power_avg += INA_CURRENT_ALPHA * (power - s_ina_power_avg);
    }
    s_ina_active = true;
    aprs.setIna219Data(s_ina_voltage_avg, s_ina_current_avg, s_ina_power_avg);

    // --- Netto-Energie integrieren (alle 5 s) ---
    s_net_energy_wh += s_ina_power_avg * (5.0f / 3600.0f);

    return;
  }

  if (++s_ina_failures >= INA_MAX_FAILURES) {
    ESP_LOGW(TAG, "INA219: no valid readings, falling back to the ADC and retrying later");
    ina219End();
    s_ina_initialised = false;
    s_ina_last_init_attempt_ms = now ? now : 1;
    clear_ina_values();
  }
}

// --- timezone ---------------------------------------------------------------
void configureTimeZoneFromLocation() {
  char tzBuffer[40];
  bool inEurope = settings.latitude >= 35.0f && settings.latitude <= 72.0f &&
                  settings.longitude >= -10.0f && settings.longitude <= 40.0f;

  if (inEurope) {
    int roundedOffset = (int)lroundf(settings.longitude / 15.0f);
    if (roundedOffset < 0) roundedOffset = 0;
    if (roundedOffset > 3) roundedOffset = 3;
    snprintf(tzBuffer, sizeof(tzBuffer), "LOC%+dLOCST,M3.5.0/2,M10.5.0/3", -roundedOffset);
  } else {
    int roundedOffset = (int)lroundf(settings.longitude / 15.0f);
    if (roundedOffset > 12) roundedOffset = 12;
    if (roundedOffset < -12) roundedOffset = -12;
    snprintf(tzBuffer, sizeof(tzBuffer), "UTC%+d", -roundedOffset);
  }

  setenv("TZ", tzBuffer, 1);
  tzset();
}

// --- battery ----------------------------------------------------------------
static float read_battery() {
  const bool inaValid = s_ina_active && !isnan(s_ina_bus_voltage);
  if (!settings.batteryPowered || (BD_PIN_ADC_BATTERY < 0 && !inaValid)) {
    if (BD_PIN_ADC_CTRL >= 0) digitalWrite(BD_PIN_ADC_CTRL, 1);  // divider off (active low)
    s_filtered_voltage = NAN;
    s_measurement_settled = false;
    return NAN;
  }

  float measuredVoltage;
  if (inaValid) {
    // The INA219 replaces the ADC voltage divider while it delivers valid readings.
    measuredVoltage = s_ina_bus_voltage;
  } else {
    if (BD_PIN_ADC_CTRL >= 0) {
      digitalWrite(BD_PIN_ADC_CTRL, 0);  // divider on (active low on Heltec V3 / V3.1)
      delay(4);
    }

    uint32_t millivoltsSum = 0;
    for (uint8_t i = 0; i < BATTERY_ADC_SAMPLES; i++) {
      millivoltsSum += analogReadMilliVolts(BD_PIN_ADC_BATTERY);
      delay(2);
    }

    if (BD_PIN_ADC_CTRL >= 0) digitalWrite(BD_PIN_ADC_CTRL, 1);  // divider off again

    float averageMillivolts = (float)millivoltsSum / (float)BATTERY_ADC_SAMPLES;
    measuredVoltage = (averageMillivolts / 1000.0f) * BATTERY_DIVIDER_RATIO;
    if (measuredVoltage < 2.0f || measuredVoltage > 5.5f) {
      return NAN;
    }
  }

  if (!s_measurement_settled || isnan(s_filtered_voltage)) {
    s_filtered_voltage = measuredVoltage;
    s_measurement_settled = true;
  } else {
    s_filtered_voltage += BATTERY_LOW_PASS_ALPHA * (measuredVoltage - s_filtered_voltage);
  }

  aprs.setBattVoltage(s_filtered_voltage);
  return s_filtered_voltage;
}

float getBatteryVoltage() { return s_filtered_voltage; }

static void update_battery() {
  if (!settings.batteryPowered) {
    if (!isnan(s_filtered_voltage)) {
      s_filtered_voltage = NAN;
      s_measurement_settled = false;
      aprs.setBattVoltage(NAN);
    }
    return;
  }

  if (s_last_measurement_ms != 0 &&
      (millis() - s_last_measurement_ms) < BATTERY_MEASUREMENT_INTERVAL_MS) {
    return;
  }

  s_last_measurement_ms = millis();
  read_battery();
  bd_stats_battery(s_filtered_voltage);
  ESP_LOGD(TAG, "battery %.2f V", s_filtered_voltage);
}

// --- scheduled deep sleep ---------------------------------------------------
static String formatHm(uint16_t totalMinutes) {
  char buffer[6];
  uint16_t normalized = totalMinutes % (24 * 60);
  snprintf(buffer, sizeof(buffer), "%02u:%02u", normalized / 60, normalized % 60);
  return String(buffer);
}

static bool isWithinScheduledSleepWindow(uint16_t nowMinutes, uint16_t offMinutes,
                                         uint16_t onMinutes) {
  if (offMinutes == onMinutes) return false;
  if (offMinutes < onMinutes) return nowMinutes >= offMinutes && nowMinutes < onMinutes;
  return nowMinutes >= offMinutes || nowMinutes < onMinutes;
}

static uint64_t computeSecondsUntilWake(uint16_t wakeMinutes, const struct tm& localTime,
                                        time_t now) {
  struct tm wakeTime = localTime;
  wakeTime.tm_sec = 0;
  wakeTime.tm_min = wakeMinutes % 60;
  wakeTime.tm_hour = wakeMinutes / 60;

  uint16_t nowMinutes = (uint16_t)(localTime.tm_hour * 60 + localTime.tm_min);
  if (wakeMinutes <= nowMinutes) {
    wakeTime.tm_mday += 1;
  }

  time_t wakeEpoch = mktime(&wakeTime);
  if (wakeEpoch <= now) {
    wakeEpoch = now + 60;
  }
  return (uint64_t)(wakeEpoch - now);
}

static void enterDeepSleepForSeconds(uint64_t sleepSeconds, const String& reason) {
  if (sleepSeconds == 0) return;

  if (settings.sendAPRS && aprs.connected()) {
    String note = reason + " " + String((unsigned long)(sleepSeconds / 60ULL)) + "min";
    aprs_lock();
    bool sent = aprs.sendSystemStatus(note);
    aprs_unlock();
    if (!sent) ESP_LOGW(TAG, "APRS sleep status could not be sent");
  }

  webconsole_print("Entering deep sleep: " + reason + " for " +
                   String((unsigned long)(sleepSeconds / 60ULL)) + " min");
  delay(150);

  if (radio_phy != nullptr) {
    radio_phy->sleep();
    radio_phy = nullptr;
  }

  esp_ota_mark_app_valid_cancel_rollback();
  esp_wifi_stop();
  if (settings.ina219Enabled) {
    // The INA219 stays powered during deep sleep: power it down (~6 uA instead
    // of ~0.7 mA). ina219Begin() wakes it again after the restart.
    ina219PowerDown(bd_power_ina219_sda(), bd_power_ina219_scl());
    bd_board_vext(false);                     // also cut VEXT rail
  }
  esp_sleep_enable_timer_wakeup(sleepSeconds * 1000000ULL);
  esp_deep_sleep_start();
}

static void handle_battery_and_sleep() {
  if (otaUploadInProgress) return;

  update_ina219();  // independent of the battery mode: also useful on USB / solar supply

  if (!settings.batteryPowered) return;

  update_battery();
  if (!isnan(s_filtered_voltage) && s_filtered_voltage < BATTERY_UNDERVOLTAGE_THRESHOLD) {
    char reason[24];
    snprintf(reason, sizeof(reason), "LOWBAT:%.2fV", s_filtered_voltage);
    enterDeepSleepForSeconds(LOW_BATTERY_SLEEP_SECONDS, String(reason));
    return;
  }

  if (!settings.sleepScheduleEnabled) return;

  if (s_last_sleep_check_ms != 0 && (millis() - s_last_sleep_check_ms) < 10000UL) return;
  s_last_sleep_check_ms = millis();

  time_t now = time(nullptr);
  if (now < 100000) return;

  struct tm localTime;
  localtime_r(&now, &localTime);
  uint16_t nowMinutes = (uint16_t)(localTime.tm_hour * 60 + localTime.tm_min);
  if (!isWithinScheduledSleepWindow(nowMinutes, settings.sleepOffMinutes,
                                    settings.sleepOnMinutes)) {
    return;
  }

  uint64_t sleepSeconds = computeSecondsUntilWake(settings.sleepOnMinutes, localTime, now);
  String reason = "SLEEP:" + formatHm(settings.sleepOffMinutes) + "-" +
                  formatHm(settings.sleepOnMinutes);
  enterDeepSleepForSeconds(sleepSeconds, reason);
}

void handleLowBatteryAtStartup() {
  if (!settings.batteryPowered) return;

  float startupVoltage = read_battery();
  if (!isnan(startupVoltage)) {
    ESP_LOGI(TAG, "battery at startup: %.2f V", startupVoltage);
  }

  if (!isnan(startupVoltage) && startupVoltage < BATTERY_UNDERVOLTAGE_THRESHOLD) {
    char reason[24];
    snprintf(reason, sizeof(reason), "LOWBAT:%.2fV", startupVoltage);
    ESP_LOGW(TAG, "startup low-battery guard active (%s) -> deep sleep", reason);
    enterDeepSleepForSeconds(LOW_BATTERY_SLEEP_SECONDS, String(reason));
  }
}

// --- light sleep ------------------------------------------------------------
void bd_power_hold_awake(bool hold) {
  if (!s_no_sleep_lock) return;
  if (hold) {
    if (s_hold_count++ == 0) esp_pm_lock_acquire(s_no_sleep_lock);
  } else if (s_hold_count > 0) {
    if (--s_hold_count == 0) esp_pm_lock_release(s_no_sleep_lock);
  }
}

String bd_power_state_text() {
#if CONFIG_BDGS_LIGHT_SLEEP
  if (serial_usb_host_connected()) return "awake (USB console attached)";
  // Checked before the generic hold count: the boot grace period holds the same
  // lock and would otherwise be reported as a transfer.
  if (s_boot_hold_active) return "awake (boot grace period)";
  if (s_hold_count > 0) return "awake (transfer in progress)";
  if (flarm_enabled() || adsl_enabled()) return "light sleep between FSK windows";
  return "light sleep until next packet";
#else
  return "light sleep disabled";
#endif
}

void bd_power_init() {
#if CONFIG_BDGS_LIGHT_SLEEP
  esp_pm_config_t pm = {};
  pm.max_freq_mhz = CONFIG_BDGS_CPU_MAX_FREQ_MHZ;
  pm.min_freq_mhz = CONFIG_BDGS_CPU_MIN_FREQ_MHZ;
  pm.light_sleep_enable = true;
  esp_err_t err = esp_pm_configure(&pm);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "esp_pm_configure failed: %s", esp_err_to_name(err));
  } else {
    ESP_LOGI(TAG, "DFS %d-%d MHz with automatic light sleep", pm.min_freq_mhz, pm.max_freq_mhz);
  }

  if (esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "bdgs_hold", &s_no_sleep_lock) != ESP_OK) {
    s_no_sleep_lock = nullptr;
  }

  // Keep the station awake briefly after boot so the serial provisioning
  // handshake and the first update check are not slowed down by wake latency.
  if (CONFIG_BDGS_SLEEP_HOLD_AFTER_BOOT_S > 0) {
    s_boot_hold_active = true;
    bd_power_hold_awake(true);
  }
#else
  esp_pm_config_t pm = {};
  pm.max_freq_mhz = CONFIG_BDGS_CPU_MAX_FREQ_MHZ;
  pm.min_freq_mhz = CONFIG_BDGS_CPU_MAX_FREQ_MHZ;
  pm.light_sleep_enable = false;
  esp_pm_configure(&pm);
#endif
}

// Smallest free stack each task has seen so far, in bytes. Logged after the
// boot phase (first update check done) and then hourly, so stack sizes can be
// set from measurements instead of guesses.
static void log_stack_headroom() {
  static const char* const kTasks[] = {"radio", "net",    "httpd", "aprs",
                                       "power", "serial", "dns",   "button"};
  char line[160];
  int len = snprintf(line, sizeof(line), "stack headroom:");
  for (const char* name : kTasks) {
    TaskHandle_t task = xTaskGetHandle(name);
    if (!task || len >= (int)sizeof(line)) continue;
    len += snprintf(line + len, sizeof(line) - len, " %s=%u", name,
                    (unsigned)uxTaskGetStackHighWaterMark(task));
  }
  ESP_LOGI(TAG, "%s", line);
}

static void power_task(void*) {
  const uint32_t boot_hold_ms = (uint32_t)CONFIG_BDGS_SLEEP_HOLD_AFTER_BOOT_S * 1000UL;
  uint32_t last_stack_log_ms = 0;
  bool confirmed = false;

  for (;;) {
    if (s_boot_hold_active && millis() > boot_hold_ms) {
      s_boot_hold_active = false;
      bd_power_hold_awake(false);
      ESP_LOGI(TAG, "boot grace period over, light sleep active");
      log_stack_headroom();
      last_stack_log_ms = millis();
    } else if (last_stack_log_ms != 0 && millis() - last_stack_log_ms > 3600UL * 1000UL) {
      log_stack_headroom();
      last_stack_log_ms = millis();
    }

    // The upload paths flip otaUploadInProgress; mirror it onto the PM lock so a
    // firmware transfer never competes with sleep latency.
    static bool uploadHeld = false;
    if (otaUploadInProgress && !uploadHeld) {
      uploadHeld = true;
      bd_power_hold_awake(true);
    } else if (!otaUploadInProgress && uploadHeld) {
      uploadHeld = false;
      bd_power_hold_awake(false);
    }

    // Rollback protection: only an image that has run this long without a
    // reset is confirmed. Until then the bootloader falls back on a crash.
    if (!confirmed && millis() > (uint32_t)CONFIG_BDGS_MARK_VALID_AFTER_S * 1000UL) {
      confirmed = true;
      esp_ota_img_states_t state;
      const esp_partition_t* running = esp_ota_get_running_partition();
      if (esp_ota_get_state_partition(running, &state) == ESP_OK &&
          state == ESP_OTA_IMG_PENDING_VERIFY) {
        esp_ota_mark_app_valid_cancel_rollback();
        webconsole_print("Firmware " + fw_version + " confirmed after a stable start");
        // The web UI update waited for this; check right away.
        force_update_check = true;
        bd_net_reevaluate();
      }
    }

#if CONFIG_BDGS_TEST_CRASH_AFTER_S > 0
    if (millis() > (uint32_t)CONFIG_BDGS_TEST_CRASH_AFTER_S * 1000UL) {
      ESP_LOGE(TAG, "TEST BUILD: deliberate crash to exercise the rollback path");
      abort();
    }
#endif

    // WiFi signal for the 24 h history; RSSI is cached by the driver, so this
    // costs no radio activity.
    static uint32_t lastWifiSampleMs = 0;
    if (bd_net_sta_connected() && millis() - lastWifiSampleMs >= 30000UL) {
      lastWifiSampleMs = millis();
      bd_stats_wifi(bd_net_sta_rssi());
    }

    handle_battery_and_sleep();
    vTaskDelay(pdMS_TO_TICKS(5000));
  }
}

void bd_power_start() { xTaskCreate(power_task, "power", 5120, nullptr, 2, nullptr); }

float bd_power_get_net_energy_wh() {
  return s_net_energy_wh;
}

void bd_power_reset_net_energy_wh() {
  s_net_energy_wh = 0.0f;
}
