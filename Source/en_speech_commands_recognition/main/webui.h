#pragma once

// Brings up a WiFi access point called "PetDog" that your phone can join.
// Call this once from app_main(). Safe to call after the speech tasks start.
// NOTE: do not call this "wifi_softap_start" — ESP-IDF's internal WiFi library
// already defines that symbol, which causes a duplicate-symbol link error.
void petdog_wifi_start(void);

// Add one line to the log shown on the phone. Same style as printf:
//     webui_log("cmd %d  prob %.2f", id, prob);
// Safe to call from any task. Lines longer than ~110 chars are truncated,
// and only the most recent 40 lines are kept.
void webui_log(const char *fmt, ...);
