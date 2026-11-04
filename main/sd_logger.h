#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include <stdbool.h>
#include <stdint.h>

void sd_logger_task(void *pvParameters);

// Set wall-clock time: "at vs_now_ms() == tick_ms it was unix_ms". Validates the
// value, sets the system clock, and switches the raw CAN log to unix-ms
// timestamps. Safe to call from any task. Returns false if the time is
// implausible (rejected).
bool sd_logger_set_wall_clock(uint32_t tick_ms, uint64_t unix_ms);
bool sd_logger_trip_active(void);
bool sd_logger_wait_rotate(uint32_t timeout_ms);
