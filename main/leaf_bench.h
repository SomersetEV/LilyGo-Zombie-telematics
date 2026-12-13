#pragma once
// Nissan Leaf (AZE0, 2013-2017) bench tester: inverter + PDM on the bench
// with only 12 V and EV-CAN wired up, viewed from a browser over WiFi.
//
// Selected at build time by CONFIG_LEAF_BENCH_MODE (main/Kconfig.projbuild).
// When enabled, app_main() starts this instead of the logging pipeline:
//
//   * WiFi access point LEAF_BENCH_AP_SSID / LEAF_BENCH_AP_PASS,
//     dashboard at http://192.168.4.1/ (or http://leafbench.local/)
//   * TWAI at 500 kbit/s in normal mode, accepting every ID. Normal mode
//     means the LilyGo ACKs frames, so a lone inverter on the bench is not
//     left retransmitting unacknowledged frames forever.
//   * Per-ID live table + decoded inverter (0x1DA, 0x55A) and PDM (0x390,
//     0x393, 0x679) values, with plug (PP) and pilot (CP) status.
//   * Optional VCM/LBC emulation (OFF at every boot) so the inverter and PDM
//     have someone to talk to. It never requests torque or charge power.
//   * Rolling capture of recent frames, downloadable as SavvyCAN CSV.
#include "esp_err.h"

#define LEAF_BENCH_AP_SSID  "LeafBench"
#define LEAF_BENCH_AP_PASS  "leafbench"   // WPA2 needs >= 8 characters
#define LEAF_BENCH_MDNS     "leafbench"

esp_err_t leaf_bench_start(void);
