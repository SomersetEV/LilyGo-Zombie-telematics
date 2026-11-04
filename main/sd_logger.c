#include "sd_logger.h"
#include "vehicle_state.h"
#include "can_handler.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <sys/time.h>

static const char *TAG    = "SD";
#define MOUNT_POINT       "/sdcard"
#define NVS_NAMESPACE     "telematics"
#define NVS_KEY_SESSION   "session_id"

#define CAN_ID_ISA_CURRENT  0x521

// ── LILYGO T-CAN485 SD SPI pins ──────────────────────────────────────────────
#define SD_MOSI  GPIO_NUM_15
#define SD_MISO  GPIO_NUM_2
#define SD_CLK   GPIO_NUM_14
#define SD_CS    GPIO_NUM_13

static bool     s_spi_bus_ok       = false;
static uint32_t current_session_id = 0;

// ── Raw CAN file — buffered, sector-aligned writes ───────────────────────────
// Previously every frame was fprintf'd into a FILE* with newlib's default
// 128-byte stdio buffer, so FATFS saw a stream of tiny writes and pushed them
// to the card one 512-byte sector at a time (CMD24 + busy-wait each). That
// tops out around the bus rate, the log queue backed up, and frames dropped.
//
// Now lines are formatted into a DMA-capable RAM buffer and written in large
// chunks that are always a whole number of sectors, starting at a
// sector-aligned file offset. FATFS then passes the buffer straight to the SD
// driver as one multi-block write (CMD25) with no intermediate copy.
#define SD_SECTOR          512
#define RAW_WRITE_CHUNK    (16 * 1024)              // write when this much is buffered
#define RAW_BUF_SIZE       (RAW_WRITE_CHUNK + 1024) // + headroom for a partial line
#define RAW_LINE_MAX       96                       // longest line ever appended
#define SYNC_INTERVAL_MS   1000                     // fsync cadence = max loss on power cut
#define STATS_INTERVAL_MS  10000

static int      raw_fd             = -1;
// Static (not heap) so it can't fail to allocate; .bss is internal DRAM, which
// is DMA-capable on the ESP32, so the SD driver can use it directly.
static uint8_t  raw_buf[RAW_BUF_SIZE] __attribute__((aligned(4)));
static size_t   raw_fill           = 0;     // bytes buffered, not yet written
static uint32_t raw_file_pos       = 0;     // bytes written to the file so far
static bool     raw_write_err      = false; // latched so the failure is logged once

// ── Wall-clock time for the raw log ──────────────────────────────────────────
// Until the phone sends TIME, the Time Stamp column is ms since boot. Once it
// does, it becomes unix epoch ms (13 digits), and a TIME_SYNC row
//   TIME_SYNC,<unix_ms>,<boot_ms>,,,,,,,,,,
// records the mapping so earlier rows in the file can be converted too.
//
// The BLE task hands a new reference over via s_clock_* under a spinlock (no
// queue, so it can't be dropped when the log queue is full); the logger task
// picks it up on its next loop. s_off_s / s_off_ms are the logger's own copy,
// split into seconds + ms so per-frame maths stays 32-bit.
#define WALL_CLOCK_MIN_MS      1700000000000ULL  // Nov 2023 — anything earlier is unset
#define WALL_CLOCK_MAX_MS      4102444800000ULL  // 2100 — keeps unix_s within 32 bits
#define CLOCK_RESYNC_MIN_MS    1500              // ignore re-syncs smaller than this

static portMUX_TYPE   s_clock_mux     = portMUX_INITIALIZER_UNLOCKED;
static int64_t        s_clock_off_ms  = 0;      // accepted: unix ms at vs_now_ms()==0
static bool           s_clock_set     = false;  // s_clock_off_ms is valid
static volatile bool  s_clock_pending = false;  // logger hasn't applied it yet

static bool     s_time_valid  = false;
static uint32_t s_off_s       = 0;   // unix time at boot (vs_now_ms()==0), seconds
static uint16_t s_off_ms      = 0;   //   ... and the 0–999 ms remainder

// ── Throughput stats (logged every STATS_INTERVAL_MS) ────────────────────────
static uint32_t    stat_frames       = 0;
static uint32_t    stat_bytes        = 0;
static uint32_t    stat_max_write_ms = 0;
static UBaseType_t stat_queue_peak   = 0;

// ── 1 Hz snapshot file ────────────────────────────────────────────────────────
static FILE    *snap_file          = NULL;
static uint32_t last_snapshot_tick = 0;

// ── Session rotation semaphore ────────────────────────────────────────────────
// Signalled by sd_logger_task after TRIP_END file-close + NVS rotate so that
// ble_nus can delay its OK response until the session is available in LIST.
static SemaphoreHandle_t rotate_sem = NULL;

// ── Trip tracking ─────────────────────────────────────────────────────────────
static volatile bool trip_active   = false;    // read from Core 0, written from Core 1
static int32_t  trip_start_ah      = 0;
static int32_t  trip_start_kwh     = 0;
static uint8_t  trip_start_soc     = 0;
static uint32_t trip_start_tick    = 0;
static int32_t  trip_peak_current  = 0;   // peak absolute mA seen during trip
static int16_t  trip_peak_rpm      = 0;   // peak motor RPM
static int16_t  trip_peak_motor_c  = 0;   // peak motor temp, °C x10
static int16_t  trip_peak_inv_c    = 0;   // peak inverter temp, °C x10
static int16_t  trip_peak_bms_c    = 0;   // peak BMS temp, °C x10

static uint32_t load_and_increment_session(void)
{
    nvs_handle_t nvs;
    uint32_t id = 0;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs) == ESP_OK) {
        nvs_get_u32(nvs, NVS_KEY_SESSION, &id);
        if (id == 0) id = 1;  // sessions start at 1; 0 is reserved as "nothing synced yet"
        nvs_set_u32(nvs, NVS_KEY_SESSION, id + 1);
        nvs_commit(nvs);
        nvs_close(nvs);
    }
    return id;
}

static bool sd_init(void)
{
    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,
        .max_files              = 5,
        .allocation_unit_size   = 16 * 1024
    };

    sdmmc_card_t *card;
    sdmmc_host_t host             = SDSPI_HOST_DEFAULT();
    sdspi_device_config_t slot_cfg = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_cfg.gpio_cs = SD_CS;

    if (!s_spi_bus_ok) {
        spi_bus_config_t bus_cfg = {
            .mosi_io_num     = SD_MOSI,
            .miso_io_num     = SD_MISO,
            .sclk_io_num     = SD_CLK,
            .quadwp_io_num   = -1,
            .quadhd_io_num   = -1,
        };
        esp_err_t r = spi_bus_initialize(host.slot, &bus_cfg, SPI_DMA_CH_AUTO);
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "SPI bus init failed: %s", esp_err_to_name(r));
            return false;
        }
        s_spi_bus_ok = true;
    }

    esp_err_t ret = esp_vfs_fat_sdspi_mount(MOUNT_POINT, &host, &slot_cfg, &mount_cfg, &card);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SD mount failed: %s", esp_err_to_name(ret));
        return false;
    }

    ESP_LOGI(TAG, "SD mounted. Card: %s %lluMB @ %d kHz",
             card->cid.name,
             ((uint64_t)card->csd.capacity * card->csd.sector_size) >> 20,
             card->real_freq_khz);
    return true;
}

static bool open_snap_file(uint32_t session_id)
{
    char path[64];
    snprintf(path, sizeof(path), MOUNT_POINT "/snap_%04lu.csv", session_id);
    snap_file = fopen(path, "w");
    if (!snap_file) {
        ESP_LOGE(TAG, "Failed to open %s", path);
        return false;
    }
    fprintf(snap_file,
        "SNAP1,tick_ms,soc_pct,pack_v_bms_mv,pack_i_ma,"
        "isa_kw_w,isa_as,motor_rpm,motor_temp_c10,inv_temp_c10,"
        "bms_tmax_c10,bms_tmin_c10,cell_v_max_mv,cell_v_min_mv\n");
    fflush(snap_file);
    ESP_LOGI(TAG, "Opened snap file: %s", path);
    return true;
}

// Write `len` bytes from the front of raw_buf and shift any remainder down.
static void raw_write_front(size_t len)
{
    if (raw_fd < 0 || len == 0) return;

    uint32_t t0   = vs_now_ms();
    size_t   done = 0;
    while (done < len) {
        ssize_t w = write(raw_fd, raw_buf + done, len - done);
        if (w <= 0) {
            if (!raw_write_err) {
                ESP_LOGE(TAG, "SD write failed (errno %d) — dropping buffered data", errno);
                raw_write_err = true;
            }
            break;   // drop what couldn't be written rather than stall the pipeline
        }
        done         += (size_t)w;
        raw_file_pos += (uint32_t)w;
    }
    uint32_t dt = vs_now_ms() - t0;
    if (dt > stat_max_write_ms) stat_max_write_ms = dt;

    raw_fill -= len;
    if (raw_fill) memmove(raw_buf, raw_buf + len, raw_fill);
}

// Write out as much as possible while leaving the file offset sector-aligned.
// If the offset is misaligned (after a periodic sync wrote a partial tail),
// first write just enough to realign it, then the whole sectors after that.
// Leaves a < 512 byte tail in RAM.
static void raw_flush_aligned(void)
{
    size_t misalign = raw_file_pos % SD_SECTOR;
    if (misalign) {
        size_t n = SD_SECTOR - misalign;
        if (n > raw_fill) return;
        raw_write_front(n);
    }
    raw_write_front(raw_fill & ~(size_t)(SD_SECTOR - 1));
}

static void raw_append(const char *src, size_t len)
{
    if (raw_fd < 0) return;
    // After a flush raw_fill < 512 (or 0 after a write error), so with
    // RAW_BUF_SIZE = 16K + 1K and len <= RAW_LINE_MAX this always fits.
    if (raw_fill + len > RAW_BUF_SIZE) raw_flush_aligned();
    if (raw_fill + len > RAW_BUF_SIZE) return;
    memcpy(raw_buf + raw_fill, src, len);
    raw_fill += len;
    if (raw_fill >= RAW_WRITE_CHUNK) raw_flush_aligned();
}

// Periodic sync: write everything, including the partial-sector tail, so a
// power cut loses at most SYNC_INTERVAL_MS. This leaves the file offset
// misaligned; the next raw_flush_aligned() realigns it with one small write.
static void raw_sync(void)
{
    if (raw_fd < 0) return;
    raw_flush_aligned();
    raw_write_front(raw_fill);
    fsync(raw_fd);
}

static void raw_close(void)
{
    if (raw_fd < 0) return;
    raw_write_front(raw_fill);     // final, possibly unaligned, tail
    fsync(raw_fd);
    close(raw_fd);
    raw_fd = -1;
}

// Append decimal `v` to p, zero-padded to at least `min_digits`.
static char *put_u32(char *p, uint32_t v, int min_digits)
{
    char tmp[10];
    int  n = 0;
    do { tmp[n++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (n < min_digits) tmp[n++] = '0';
    while (n) *p++ = tmp[--n];
    return p;
}

// Write the timestamp for boot-relative `tick_ms`: unix ms if synced, else tick_ms.
static char *put_timestamp(char *p, uint32_t tick_ms)
{
    if (!s_time_valid) return put_u32(p, tick_ms, 1);
    uint32_t ms  = tick_ms % 1000 + s_off_ms;
    uint32_t sec = tick_ms / 1000 + s_off_s + (ms >= 1000 ? 1 : 0);
    if (ms >= 1000) ms -= 1000;
    p = put_u32(p, sec, 1);
    return put_u32(p, ms, 3);
}

static void raw_append_time_sync_row(uint32_t tick_ms)
{
    char  line[RAW_LINE_MAX];
    char *p = line;
    memcpy(p, "TIME_SYNC,", 10); p += 10;
    p = put_timestamp(p, tick_ms);
    *p++ = ',';
    p = put_u32(p, tick_ms, 1);
    memcpy(p, ",,,,,,,,,,\n", 11); p += 11;   // pad to the 13-column layout
    raw_append(line, (size_t)(p - line));
}

// Shared by the BLE TIME command and the boot-time system-clock check, so both
// use the same plausibility window and offset maths.
static bool apply_wall_clock(uint32_t tick_ms, uint64_t unix_ms, bool set_system_clock)
{
    if (unix_ms < WALL_CLOCK_MIN_MS || unix_ms >= WALL_CLOCK_MAX_MS) return false;

    int64_t off = (int64_t)unix_ms - tick_ms;      // unix ms at vs_now_ms() == 0

    taskENTER_CRITICAL(&s_clock_mux);
    int64_t delta = off - s_clock_off_ms;
    bool    small = s_clock_set && delta > -CLOCK_RESYNC_MIN_MS && delta < CLOCK_RESYNC_MIN_MS;
    bool    first = !s_clock_set;
    if (!small) {
        s_clock_off_ms  = off;
        s_clock_set     = true;
        s_clock_pending = true;
    }
    taskEXIT_CRITICAL(&s_clock_mux);

    // Re-syncs within CLOCK_RESYNC_MIN_MS are ignored: the phone sends whole
    // seconds, so accepting them would jitter (and sometimes reverse) the
    // timestamps by up to a second on every reconnect. Crystal drift needs
    // many hours to reach the threshold.
    if (small) {
        ESP_LOGI(TAG, "Clock re-sync %+lld ms — within tolerance, kept", (long long)delta);
        return true;
    }
    if (first) ESP_LOGI(TAG, "Clock synced — raw log now in unix ms");
    else       ESP_LOGI(TAG, "Clock re-synced, adjusted %+lld ms", (long long)delta);

    if (set_system_clock) {
        struct timeval tv = {
            .tv_sec  = (time_t)(unix_ms / 1000),
            .tv_usec = (suseconds_t)((unix_ms % 1000) * 1000),
        };
        settimeofday(&tv, NULL);
    }
    // Legacy 1 s offset — used for the TRIP_END start_unix field
    vehicle_state_get()->latest.unix_offset =
        (int32_t)(unix_ms / 1000) - (int32_t)(tick_ms / 1000);
    return true;
}

bool sd_logger_set_wall_clock(uint32_t tick_ms, uint64_t unix_ms)
{
    return apply_wall_clock(tick_ms, unix_ms, true);
}

// Called from the logger loop: adopt a newly accepted clock reference and mark
// the switch in the raw log.
static void poll_wall_clock(void)
{
    if (!s_clock_pending) return;
    taskENTER_CRITICAL(&s_clock_mux);
    int64_t off     = s_clock_off_ms;
    s_clock_pending = false;
    taskEXIT_CRITICAL(&s_clock_mux);

    s_off_s      = (uint32_t)(off / 1000);
    s_off_ms     = (uint16_t)(off % 1000);
    s_time_valid = true;
    raw_append_time_sync_row(vs_now_ms());
}

// A soft reboot (esp_restart, e.g. after WIFI_MODE) keeps the RTC-backed system
// clock, so if it already holds a plausible date, use it from the first frame.
static void time_from_system_clock(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    uint32_t tick_ms = vs_now_ms();
    if (tv.tv_sec <= 0) return;
    apply_wall_clock(tick_ms, (uint64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000, false);
}

static bool open_raw_file(uint32_t session_id)
{
    char path[64];
    snprintf(path, sizeof(path), MOUNT_POINT "/session_%04lu.csv", session_id);

    raw_fd = open(path, O_WRONLY | O_CREAT | O_TRUNC);
    if (raw_fd < 0) {
        ESP_LOGE(TAG, "Failed to open %s (errno %d)", path, errno);
        return false;
    }
    raw_fill      = 0;
    raw_file_pos  = 0;
    raw_write_err = false;

    // Header goes through the buffer too, so the file offset stays
    // sector-aligned for every chunk write that follows.
    static const char hdr[] = "Time Stamp,ID,Extended,Bus,LEN,D1,D2,D3,D4,D5,D6,D7,D8\n";
    raw_append(hdr, sizeof(hdr) - 1);
    if (s_time_valid) raw_append_time_sync_row(vs_now_ms());

    ESP_LOGI(TAG, "Opened raw CAN file: %s", path);
    return true;
}

// Hand-rolled formatter — far cheaper than fprintf and produces output
// identical to the previous "%lu,0x%03lX,false,0,%u,%02X,...,%02X\n".
static size_t format_raw_frame(char *p, const raw_can_log_t *f)
{
    static const char HEX[] = "0123456789ABCDEF";
    char *start = p;

    p = put_timestamp(p, f->tick_ms);

    *p++ = ','; *p++ = '0'; *p++ = 'x';
    uint32_t id     = f->id;
    int      digits = 3;
    while (digits < 8 && (id >> (digits * 4))) digits++;
    for (int i = digits - 1; i >= 0; i--) *p++ = HEX[(id >> (i * 4)) & 0xF];

    memcpy(p, ",false,0,", 9); p += 9;
    *p++ = (char)('0' + (f->dlc > 8 ? 8 : f->dlc));
    for (int i = 0; i < 8; i++) {
        *p++ = ',';
        *p++ = HEX[f->data[i] >> 4];
        *p++ = HEX[f->data[i] & 0xF];
    }
    *p++ = '\n';
    return (size_t)(p - start);
}

static void write_snapshot(uint32_t tick_ms)
{
    if (!snap_file) return;
    const log_record_t *r = &vehicle_state_get()->latest;

    if (trip_active) {
        if (r->motor_rpm        > trip_peak_rpm)     trip_peak_rpm     = r->motor_rpm;
        if (r->motor_temp       > trip_peak_motor_c) trip_peak_motor_c = r->motor_temp;
        if (r->inverter_temp    > trip_peak_inv_c)   trip_peak_inv_c   = r->inverter_temp;
        if (r->bms_temp_max     > trip_peak_bms_c)   trip_peak_bms_c   = r->bms_temp_max;
    }

    // Buffered by stdio; flushed + fsync'd by the periodic sync in the task loop.
    fprintf(snap_file,
        "SNAP1,%lu,%u,%u,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u\n",
        (unsigned long)tick_ms,
        (unsigned)r->soc,
        (unsigned)(r->pack_voltage_bms * 10u),  // 0.01V units → mV
        (int)r->pack_current_ma,
        (int)r->isa_kw,
        (int)r->isa_ah,
        (int)r->motor_rpm,
        (int)r->motor_temp,
        (int)r->inverter_temp,
        (int)r->bms_temp_max,
        (int)r->bms_temp_min,
        (unsigned)r->cell_voltage_max,
        (unsigned)r->cell_voltage_min);
}

static void write_raw_frame(const raw_can_log_t *f)
{
    if (raw_fd < 0) return;

    // Write 1 Hz snapshot whenever a new second boundary passes
    if (f->tick_ms - last_snapshot_tick >= 1000) {
        last_snapshot_tick = f->tick_ms;
        write_snapshot(f->tick_ms);
    }

    char   line[RAW_LINE_MAX];
    size_t len = format_raw_frame(line, f);
    raw_append(line, len);
    stat_frames++;
    stat_bytes += len;

    // Track peak current during a trip
    if (trip_active && f->id == CAN_ID_ISA_CURRENT && f->dlc >= 6) {
        int32_t current_ma = (int32_t)(
            ((uint32_t)f->data[5] << 24) |
            ((uint32_t)f->data[4] << 16) |
            ((uint32_t)f->data[3] <<  8) |
             (uint32_t)f->data[2]);
        int32_t abs_ma = current_ma < 0 ? -current_ma : current_ma;
        if (abs_ma > trip_peak_current) trip_peak_current = abs_ma;
    }
}

static void handle_trip_start(void)
{
    // After a TRIP_END rotation both files are closed — open the next session files.
    if (raw_fd < 0) {
        if (!open_raw_file(current_session_id)) return;
    }
    if (!snap_file) {
        open_snap_file(current_session_id);
    }

    vehicle_state_t *state = vehicle_state_get();

    trip_start_ah      = state->latest.isa_ah;
    trip_start_kwh     = state->latest.isa_kwh;
    trip_start_soc     = state->latest.soc;
    trip_start_tick    = vs_now_ms();
    trip_peak_current  = 0;
    trip_peak_rpm      = 0;
    trip_peak_motor_c  = 0;
    trip_peak_inv_c    = 0;
    trip_peak_bms_c    = 0;
    trip_active        = true;
    last_snapshot_tick = 0;  // force a snapshot on the next frame

    static const char marker[] = "TRIP_START,,,,,,,,,,,,\n";
    raw_append(marker, sizeof(marker) - 1);
    if (snap_file) {
        fprintf(snap_file, "TRIP_START,,,,,,,,,,,,,\n");
        fflush(snap_file);
    }
    ESP_LOGI(TAG, "Trip started — soc=%u%%", trip_start_soc);
}

static void handle_trip_end(void)
{
    if (!trip_active) {
        ESP_LOGW(TAG, "TRIP_END received with no active trip — ignored");
        if (rotate_sem) xSemaphoreGive(rotate_sem);
        return;
    }
    trip_active = false;

    vehicle_state_t *state   = vehicle_state_get();
    uint32_t end_tick        = vs_now_ms();
    uint32_t duration_s      = (end_tick - trip_start_tick) / 1000;
    float    ah_used         = (state->latest.isa_ah  - trip_start_ah)  / 3600.0f;
    float    kwh_used        = (state->latest.isa_kwh - trip_start_kwh) / 1000.0f;
    uint8_t  soc_end         = state->latest.soc;
    float    peak_current_a  = trip_peak_current / 1000.0f;

    // Compute absolute start timestamp if the phone has synced time this session
    int32_t  unix_offset = state->latest.unix_offset;
    uint32_t start_unix  = (unix_offset != 0)
        ? (uint32_t)((int32_t)(trip_start_tick / 1000) + unix_offset)
        : 0;

    if (snap_file) {
        // Columns 7-11 carry the new summary fields; 12-13 kept empty for the
        // 14-column alignment expected by the phone CSV parser.
        fprintf(snap_file,
            "TRIP_END,%lu,%.2f,%.3f,%u,%u,%.1f,%lu,%d,%d,%d,%d,,\n",
            (unsigned long)duration_s, ah_used, kwh_used,
            trip_start_soc, soc_end, peak_current_a,
            (unsigned long)start_unix,
            (int)trip_peak_rpm, (int)trip_peak_motor_c,
            (int)trip_peak_inv_c, (int)trip_peak_bms_c);
        fflush(snap_file);
        fsync(fileno(snap_file));
        fclose(snap_file);
        snap_file = NULL;
    }

    if (raw_fd >= 0) {
        // Summary row — columns: label, duration_s, ah, kwh, soc_start, soc_end, peak_a
        char line[RAW_LINE_MAX];
        int  len = snprintf(line, sizeof(line),
            "TRIP_END,%lu,%.2f,%.3f,%u,%u,%.1f,,,,,,\n",
            (unsigned long)duration_s, ah_used, kwh_used,
            trip_start_soc, soc_end, peak_current_a);
        if (len > 0) {
            if (len >= (int)sizeof(line)) len = sizeof(line) - 1;
            raw_append(line, (size_t)len);
        }
        raw_close();

        // Rotate to a new session so the just-closed session appears in LIST.
        // The next trip start will open the new session files lazily.
        current_session_id = load_and_increment_session();
    }

    // Signal ble_nus that the rotate is complete so it can reply OK and
    // the phone can immediately sync the session.
    if (rotate_sem) xSemaphoreGive(rotate_sem);

    ESP_LOGI(TAG, "Trip ended — %lus, %.2fAh, %.3fkWh, SoC %u%%→%u%%, peak %.1fA",
             duration_s, ah_used, kwh_used, trip_start_soc, soc_end, peak_current_a);
}

// Push buffered data to the card and update the FAT directory entry, so a
// power cut (key-off) loses at most ~SYNC_INTERVAL_MS of data rather than the
// whole file's recorded length.
static void sync_all(void)
{
    raw_sync();
    if (snap_file) {
        fflush(snap_file);
        fsync(fileno(snap_file));
    }
}

static void log_stats(QueueHandle_t q, uint32_t elapsed_ms)
{
    uint32_t isr_drops = 0, log_drops = 0;
    can_handler_drop_counts(&isr_drops, &log_drops);
    ESP_LOGI(TAG, "%lu fr/s, %lu B/s, max write %lums, queue peak %u/%u, drops isr=%lu log=%lu",
             (unsigned long)((uint64_t)stat_frames * 1000u / elapsed_ms),
             (unsigned long)((uint64_t)stat_bytes  * 1000u / elapsed_ms),
             (unsigned long)stat_max_write_ms,
             (unsigned)stat_queue_peak,
             (unsigned)(uxQueueSpacesAvailable(q) + uxQueueMessagesWaiting(q)),
             (unsigned long)isr_drops, (unsigned long)log_drops);
}

void sd_logger_task(void *pvParameters)
{
    QueueHandle_t log_queue = (QueueHandle_t)pvParameters;

    rotate_sem = xSemaphoreCreateBinary();

    while (!sd_init()) {
        ESP_LOGW(TAG, "SD init failed — retrying in 5s");
        vTaskDelay(pdMS_TO_TICKS(5000));
    }

    time_from_system_clock();
    poll_wall_clock();            // adopt it now so the first file's rows use it
    current_session_id = load_and_increment_session();
    open_raw_file(current_session_id);
    open_snap_file(current_session_id);

    uint32_t last_sync  = vs_now_ms();
    uint32_t last_stats = last_sync;

    log_msg_t msg;
    while (1) {
        // Bounded wait so the periodic fsync still runs when the bus is quiet.
        if (xQueueReceive(log_queue, &msg, pdMS_TO_TICKS(200)) == pdTRUE) {
            UBaseType_t depth = uxQueueMessagesWaiting(log_queue) + 1;
            if (depth > stat_queue_peak) stat_queue_peak = depth;

            switch (msg.type) {
                case LOG_MSG_RAW_FRAME:
                    write_raw_frame(&msg.frame);
                    break;
                case LOG_MSG_TRIP_START:
                    handle_trip_start();
                    break;
                case LOG_MSG_TRIP_END:
                    handle_trip_end();
                    break;
            }
        }

        poll_wall_clock();

        uint32_t now = vs_now_ms();
        if (now - last_sync >= SYNC_INTERVAL_MS) {
            sync_all();
            last_sync = now;
        }
        if (now - last_stats >= STATS_INTERVAL_MS) {
            if (stat_frames) log_stats(log_queue, now - last_stats);
            stat_frames = stat_bytes = stat_max_write_ms = 0;
            stat_queue_peak = 0;
            last_stats = now;
        }
    }
}

bool sd_logger_trip_active(void) {
    return trip_active;
}

bool sd_logger_wait_rotate(uint32_t timeout_ms) {
    if (!rotate_sem) return false;
    return xSemaphoreTake(rotate_sem, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}
