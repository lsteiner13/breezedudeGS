// Automatic login to a WiFi captive portal (e.g. the KitzSki lift WiFi).
//
// Ported from the Arduino build's captive_portal.cpp. Runs in the net task:
// HTTP and TLS belong there (see bd_net.h). Enabled with
// CONFIG_BDGS_CAPTIVE_PORTAL; the URLs and marker texts are Kconfig options.
#pragma once

#include <stdbool.h>

// From the net task while WiFi has an address. Checks for real internet right
// after the connect and then every CONFIG_BDGS_CAPTIVE_CHECK_INTERVAL_MIN
// minutes (sooner after a failure); if a portal answers instead, requests the
// login URL.
void bd_captive_tick();

// From the net task while WiFi has no address: the next connect is checked at
// once, whatever network it is.
void bd_captive_link_lost();

// True when the last check found real internet. Always true when the feature
// is disabled, so callers can gate on it unconditionally.
bool bd_captive_internet_ready();
