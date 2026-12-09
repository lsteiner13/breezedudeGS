// Captive portal login. See bd_captive.h.
//
// The KitzSki login was recorded from a browser (HAR):
//   GET https://hotspot.hotainment.one/login?username=KitzSki&dst=/?nc=0
// The terms checkbox is only checked by JavaScript in the page; the request
// itself carries no checkbox value.

#include "bd_captive.h"

#include "sdkconfig.h"

#if CONFIG_BDGS_CAPTIVE_PORTAL

#include <HTTPClient.h>

#include "bd_console.h"
#include "bd_net.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "captive";

static constexpr uint32_t kCheckIntervalMs = (uint32_t)CONFIG_BDGS_CAPTIVE_CHECK_INTERVAL_MIN * 60UL * 1000UL;
static constexpr uint32_t kRetryIntervalMs = (uint32_t)CONFIG_BDGS_CAPTIVE_RETRY_S * 1000UL;
// Same budget as the other HTTP calls: a short timeout would read a sleeping
// WiFi modem as "no portal".
static constexpr uint16_t kTimeoutMs = 5000;
static constexpr uint32_t kAfterLoginDelayMs = 2000;
// A TLS handshake needs a 16 kB receive buffer in one piece (see bd_diag.cpp).
static constexpr uint32_t kTlsMinBlock = 18 * 1024;
static constexpr uint32_t kTlsMinFree = 32 * 1024;

static const char kUserAgent[] = "Mozilla/5.0 (ESP32; KitzSki captive portal)";

static uint32_t s_last_check_ms = 0;
static uint32_t s_last_retry_ms = 0;  // 0: no failure pending
static bool s_internet_ready = false;
static bool s_first_check = true;

// Real internet answers the Microsoft test file verbatim. A portal answers
// with a redirect or its own page; redirects are not followed.
static bool check_internet() {
  HTTPClient http;
  http.setTimeout(kTimeoutMs);
  if (!http.begin(CONFIG_BDGS_CAPTIVE_CHECK_URL)) {
    webconsole_print("[Portal] Internet test: begin failed");
    return false;
  }
  http.addHeader("User-Agent", kUserAgent);
  int code = http.GET();
  String body;
  if (code > 0) body = http.getString();
  http.end();

  if (code == HTTP_CODE_OK && body.indexOf(CONFIG_BDGS_CAPTIVE_CHECK_MARKER) >= 0) {
    webconsole_print("[Portal] Real internet detected");
    return true;
  }
  if (code > 0) {
    webconsole_print(String("[Portal] No real internet access, HTTP ") + String(code));
  } else {
    webconsole_print(String("[Portal] Internet test failed (") + String(code) + ")");
  }
  return false;
}

static bool portal_login() {
  const uint32_t heapFree = heap_caps_get_free_size(MALLOC_CAP_8BIT);
  const uint32_t heapBlock = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
  if (heapBlock < kTlsMinBlock || heapFree < kTlsMinFree) {
    webconsole_print(String("[Portal] Login skipped, not enough memory for TLS: ") + String(heapFree / 1024) +
                     " kB free, " + String(heapBlock / 1024) + " kB in one piece");
    return false;
  }

  webconsole_print("[Portal] Captive portal detected, logging in...");

  HTTPClient http;
  http.setTimeout(kTimeoutMs);
  // The portal certificate is not known in advance, so it is not verified.
  // Only this one request is made that way.
  http.setInsecure();
  if (!http.begin(CONFIG_BDGS_CAPTIVE_LOGIN_URL)) {
    webconsole_print("[Portal] Login: begin failed");
    return false;
  }
  http.addHeader("User-Agent", kUserAgent);
  http.addHeader("Accept", "text/html,application/xhtml+xml,application/xml;q=0.9,*/*;q=0.8");
  int code = http.GET();
  String body;
  if (code > 0) body = http.getString();
  http.end();

  webconsole_print(String("[Portal] Login HTTP response: ") + String(code));
  if (code != HTTP_CODE_OK) {
    webconsole_print("[Portal] Login failed");
    return false;
  }
  if (body.indexOf(CONFIG_BDGS_CAPTIVE_LOGIN_MARKER) >= 0) {
    webconsole_print("[Portal] Login successful");
    return true;
  }
  webconsole_print("[Portal] HTTP 200, but the success text was not found");
  return false;
}

void bd_captive_link_lost() {
  s_internet_ready = false;
  s_first_check = true;
  s_last_retry_ms = 0;
}

void bd_captive_tick() {
  if (!bd_net_sta_connected()) {
    bd_captive_link_lost();
    return;
  }

  const uint32_t now = millis();
  bool due = s_first_check || (now - s_last_check_ms >= kCheckIntervalMs);
  // After a failure sooner than the regular interval.
  if (!s_internet_ready && s_last_retry_ms != 0 && (now - s_last_retry_ms >= kRetryIntervalMs)) due = true;
  if (!due) return;

  s_first_check = false;
  s_last_check_ms = now;

  if (check_internet()) {
    s_internet_ready = true;
    s_last_retry_ms = 0;
    return;
  }

  s_internet_ready = false;
  s_last_retry_ms = now ? now : 1;

  if (!portal_login()) {
    webconsole_print("[Portal] Login failed - trying again later");
    return;
  }

  vTaskDelay(pdMS_TO_TICKS(kAfterLoginDelayMs));
  if (check_internet()) {
    webconsole_print("[Portal] WiFi is now unlocked");
    s_internet_ready = true;
    s_last_retry_ms = 0;
  } else {
    webconsole_print("[Portal] Login accepted, but internet is not available yet");
  }
  ESP_LOGI(TAG, "internet %s", s_internet_ready ? "ready" : "not ready");
}

bool bd_captive_internet_ready() { return s_internet_ready; }

#else  // !CONFIG_BDGS_CAPTIVE_PORTAL

void bd_captive_tick() {}
void bd_captive_link_lost() {}
bool bd_captive_internet_ready() { return true; }

#endif
