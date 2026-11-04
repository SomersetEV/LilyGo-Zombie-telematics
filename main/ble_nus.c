/*
 * ble_nus.c — Full NimBLE NUS implementation
 * SomersetEV Tractor Telematics
 *
 * Architecture:
 *   - nimble_port_freertos_init() creates the NimBLE host task internally
 *   - ble_nus_task() does setup, then becomes the command processor loop
 *   - GATT RX callback posts commands to cmd_queue (non-blocking, runs in NimBLE context)
 *   - Command processor handles LIST/GET/DONE/TIME, does SD I/O, sends notifications
 *
 * Android notes:
 *   - Android auto-requests MTU 517 on connect — we honour whatever is negotiated
 *   - Chunk size is set dynamically from negotiated MTU
 *   - A 20ms delay between notification chunks prevents Android BLE stack overflow
 *   - Android requires CCCD subscription before notifications work — standard behaviour,
 *     handled automatically by most Android BLE libraries
 */

#include "ble_nus.h"
#include "vehicle_state.h"
#include "sd_logger.h"
#include "can_handler.h"
#include "web_interface.h"

#include "esp_log.h"
#include "esp_system.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_att.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <dirent.h>
#include <sys/stat.h>

static const char *TAG        = "BLE";
#define DEVICE_NAME             "SomersetEV-Tractor"
#define MOUNT_POINT             "/sdcard"
#define NVS_NAMESPACE           "telematics"
#define NVS_KEY_LAST_SYNCED     "last_synced"
// Deep enough to absorb a burst of phone traffic while a multi-second GET holds
// the command processor. Anything that reaches the queue must survive — a dropped
// DONE strands the session and it re-syncs forever.
#define CMD_QUEUE_DEPTH         16
#define CMD_ENQUEUE_WAIT_MS     10
#define CMD_MAX_LEN             32

// ── BLE chunk sizing ─────────────────────────────────────────────────────────
// Default 20 bytes (MTU 23) until Android negotiates MTU up on connect
#define DEFAULT_CHUNK_SIZE      20
#define MAX_CHUNK_SIZE          509     // MTU 512 - 3 bytes ATT overhead

// ── NUS Service and Characteristic UUIDs ────────────────────────────────────
// 128-bit UUIDs stored little-endian as required by NimBLE
// Service: 6E400001-B5A3-F393-E0A9-E50E24DCCA9E
static const ble_uuid128_t nus_svc_uuid = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x01, 0x00, 0x40, 0x6e
);
// RX: 6E400002-B5A3-F393-E0A9-E50E24DCCA9E  (phone writes commands here)
static const ble_uuid128_t nus_rx_uuid = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x02, 0x00, 0x40, 0x6e
);
// TX: 6E400003-B5A3-F393-E0A9-E50E24DCCA9E  (ESP32 notifies phone)
static const ble_uuid128_t nus_tx_uuid = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x03, 0x00, 0x40, 0x6e
);

static int gap_event_handler(struct ble_gap_event *event, void *arg);

// ── State ────────────────────────────────────────────────────────────────────
static uint16_t      nus_tx_handle  = 0;
static uint16_t      conn_handle    = BLE_HS_CONN_HANDLE_NONE;
static volatile uint16_t negotiated_mtu = DEFAULT_CHUNK_SIZE + 3;
// Written from the NimBLE host task, read from the command processor — diagnostic only
static volatile uint32_t s_spd_frames = 0;
static QueueHandle_t cmd_queue      = NULL;
static QueueHandle_t log_queue      = NULL;  // shared with CAN and SD tasks

QueueHandle_t       g_ble_live_queue            = NULL;
volatile app_mode_t g_app_mode                  = APP_MODE_DETECTING;
static volatile uint32_t s_connect_time_ms      = 0;

typedef struct {
    char     text[CMD_MAX_LEN];
    uint16_t len;
    uint32_t rx_tick_ms;   // vs_now_ms() when the write arrived (for TIME accuracy)
} ble_cmd_t;

// ── Notification helper ──────────────────────────────────────────────────────

// Usable notification payload for the current connection (ATT_MTU minus 3 bytes
// of ATT opcode + handle). Anything longer is silently truncated by NimBLE.
static uint16_t nus_payload_size(void)
{
    uint16_t mtu = negotiated_mtu;
    uint16_t sz  = (mtu > 3) ? (uint16_t)(mtu - 3) : DEFAULT_CHUNK_SIZE;
    return (sz > MAX_CHUNK_SIZE) ? MAX_CHUNK_SIZE : sz;
}

static int nus_notify_one(const void *data, uint16_t len)
{
    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
    if (!om) {
        ESP_LOGE(TAG, "mbuf alloc failed");
        return -1;
    }
    int rc = ble_gatts_notify_custom(conn_handle, nus_tx_handle, om);
    if (rc != 0) {
        ESP_LOGW(TAG, "notify failed: %d", rc);
    }
    return rc;
}

/*
 * Send `len` bytes, splitting across as many notifications as the negotiated MTU
 * requires. Without this, anything longer than ATT_MTU-3 is truncated with no
 * error — which silently mangles LIST (up to 512B) and every JOB line whenever
 * MTU negotiation hasn't landed, leaving negotiated_mtu at its 23-byte default.
 *
 * Splitting is safe because the phone reassembles the notification stream and
 * splits on '\n' rather than assuming one notification per message.
 */
static int nus_notify(const void *data, uint16_t len)
{
    if (conn_handle == BLE_HS_CONN_HANDLE_NONE) return -1;

    const uint8_t *p        = (const uint8_t *)data;
    uint16_t       chunk_sz = nus_payload_size();
    uint16_t       sent     = 0;

    while (sent < len) {
        uint16_t n = len - sent;
        if (n > chunk_sz) n = chunk_sz;

        int rc = nus_notify_one(p + sent, n);
        if (rc != 0) return rc;
        sent += n;

        // Only pace when we actually had to split — a single-chunk send (the
        // common case, and every chunk of a GET) pays no extra latency.
        if (sent < len) vTaskDelay(pdMS_TO_TICKS(20));
    }
    return 0;
}

static int nus_notify_str(const char *str)
{
    return nus_notify(str, (uint16_t)strlen(str));
}

// ── Command handlers ─────────────────────────────────────────────────────────

static void handle_list_command(void)
{
    /*
     * Enumerate completed session files on SD card.
     * The currently-open session (still being written) is excluded.
     * Its ID = (NVS "session_id" - 1) since sd_logger increments on boot.
     *
     * Response: "LIST 0001,3600;0002,1800;\n"
     * Record count is approximate (file_size / 100 bytes per CSV row).
     */
    uint32_t current_session = 0;
    uint32_t last_synced     = 0;
    nvs_handle_t nvs;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs) == ESP_OK) {
        nvs_get_u32(nvs, "session_id",       &current_session);
        nvs_get_u32(nvs, NVS_KEY_LAST_SYNCED, &last_synced);
        nvs_close(nvs);
    }
    uint32_t active_session = current_session > 0 ? current_session - 1 : 0;

    DIR *dir = opendir(MOUNT_POINT);
    if (!dir) {
        nus_notify_str("ERR no_sd\n");
        return;
    }

    char response[512] = "LIST ";
    struct dirent *entry;
    while ((entry = readdir(dir)) != NULL) {
        uint32_t sid;
        if (sscanf(entry->d_name, "snap_%04lu.csv", &sid) != 1) continue;
        if (sid == active_session) continue;    // skip currently-open session
        if (sid <= last_synced)    continue;    // skip already-synced sessions

        char path[280];
        snprintf(path, sizeof(path), MOUNT_POINT "/%s", entry->d_name);
        struct stat st;
        if (stat(path, &st) != 0 || st.st_size == 0) continue;  // skip empty/unreadable files
        uint32_t records = (uint32_t)(st.st_size / 100);

        char entry_str[32];
        int entry_len = snprintf(entry_str, sizeof(entry_str), "%04lu,%lu;", sid, records);
        if (entry_len <= 0) continue;
        // Reserve 2 bytes for the trailing "\n\0"; skip entry if it won't fit whole
        if (strlen(response) + (size_t)entry_len + 2 > sizeof(response)) break;
        strncat(response, entry_str, entry_len);
    }
    closedir(dir);
    strncat(response, "\n", sizeof(response) - strlen(response) - 1);
    nus_notify_str(response);
    ESP_LOGI(TAG, "LIST sent: %s", response);
}

static void handle_get_command(uint32_t session_id)
{
    /*
     * Stream a completed session CSV to the phone.
     *
     * Protocol:
     *   1. "DATA <id> <filesize>\n"   — header, phone allocates buffer
     *   2. Raw CSV bytes in chunks    — chunk size = negotiated_mtu - 3
     *   3. "END <id>\n"               — transfer complete
     *
     * 20ms inter-chunk delay prevents Android BLE stack dropping packets.
     * At MTU 512 (509 byte chunks) this gives ~25KB/s — fine for our data rates.
     * A 1-hour session at 1Hz / ~100 bytes/row = ~360KB ≈ 15 seconds transfer time.
     */
    char path[64];
    snprintf(path, sizeof(path), MOUNT_POINT "/snap_%04lu.csv", session_id);

    struct stat st;
    if (stat(path, &st) != 0) {
        char err[32];
        snprintf(err, sizeof(err), "ERR not_found %04lu\n", session_id);
        nus_notify_str(err);
        return;
    }

    FILE *f = fopen(path, "r");
    if (!f) {
        nus_notify_str("ERR open_failed\n");
        return;
    }

    // Send header — give Android 50ms to process before streaming begins
    char header[64];
    snprintf(header, sizeof(header), "DATA %04lu %ld\n", session_id, (long)st.st_size);
    if (nus_notify_str(header) != 0) {
        ESP_LOGW(TAG, "GET %04lu: DATA header send failed, aborting", session_id);
        fclose(f);
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(50));

    uint16_t chunk_size = nus_payload_size();

    uint8_t  buf[MAX_CHUNK_SIZE];
    size_t   bytes_read;
    uint32_t total_sent = 0;

    while ((bytes_read = fread(buf, 1, chunk_size, f)) > 0) {
        if (conn_handle == BLE_HS_CONN_HANDLE_NONE) {
            ESP_LOGW(TAG, "Disconnected mid-transfer, aborting GET %04lu", session_id);
            fclose(f);
            return;     // Phone discards incomplete session and re-requests on reconnect
        }
        if (nus_notify(buf, (uint16_t)bytes_read) != 0) {
            ESP_LOGW(TAG, "GET %04lu: notify failed mid-transfer, aborting", session_id);
            fclose(f);
            return;
        }
        total_sent += bytes_read;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    fclose(f);

    char end_marker[32];
    snprintf(end_marker, sizeof(end_marker), "END %04lu\n", session_id);
    nus_notify_str(end_marker);

    ESP_LOGI(TAG, "GET %04lu complete — %lu bytes sent", session_id, total_sent);
}

static void handle_done_command(uint32_t session_id)
{
    /*
     * Phone confirms successful receipt and local storage of session.
     * Update NVS last_synced. Never delete from SD — SD is the master archive.
     */
    nvs_handle_t nvs;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs) == ESP_OK) {
        uint32_t last = 0;
        nvs_get_u32(nvs, NVS_KEY_LAST_SYNCED, &last);
        if (session_id > last) {
            nvs_set_u32(nvs, NVS_KEY_LAST_SYNCED, session_id);
            nvs_commit(nvs);
        }
        nvs_close(nvs);
    }
    nus_notify_str("OK\n");
    ESP_LOGI(TAG, "DONE %04lu acknowledged", session_id);
}

static void handle_time_command(const char *arg, uint32_t rx_tick_ms)
{
    /*
     * Phone sends the current Unix time on connect. Accepted forms:
     *   TIME 1793812345        seconds      (current Telematics app)
     *   TIME 1793812345.678    seconds.fraction
     *   TIME 1793812345678     milliseconds (anything > 1e11)
     *
     * sd_logger_set_wall_clock() validates it, sets the ESP32 system clock (so
     * FAT file dates are right and the time survives a soft reboot) and
     * switches the raw CAN log to unix-millisecond timestamps.
     *
     * rx_tick_ms is when the BLE write arrived, not when it was dequeued, so
     * time spent waiting behind a slow GET doesn't become clock error.
     */
    if (*arg < '0' || *arg > '9') {               // rejects '-', '+', spaces, empty
        nus_notify_str("ERR bad_time\n");
        return;
    }
    char *end = NULL;
    unsigned long long whole = strtoull(arg, &end, 10);
    uint64_t unix_ms;
    if (whole > 100000000000ULL) {
        unix_ms = whole;                          // already milliseconds
    } else if (*end == '.') {                     // fractional seconds
        unix_ms = (uint64_t)whole * 1000u;
        uint32_t scale = 100;
        for (const char *p = end + 1; *p >= '0' && *p <= '9' && scale; p++) {
            unix_ms += (uint64_t)(*p - '0') * scale;
            scale /= 10;
        }
    } else {
        // Whole seconds, truncated by the phone: the real time is somewhere in
        // [s, s+1), so centre it to halve the worst-case error (±0.5 s).
        unix_ms = (uint64_t)whole * 1000u + 500u;
    }

    if (!sd_logger_set_wall_clock(rx_tick_ms, unix_ms)) {
        nus_notify_str("ERR bad_time\n");
        ESP_LOGW(TAG, "TIME rejected: %s", arg);
        return;
    }
    nus_notify_str("OK\n");
    ESP_LOGI(TAG, "TIME synced: unix_ms=%llu tick=%lu",
             (unsigned long long)unix_ms, (unsigned long)rx_tick_ms);
}

static void handle_trip_marker(log_msg_type_t type)
{
    /*
     * Post a marker message directly onto the log queue so the SD logger
     * task writes it to the CSV in the correct sequence relative to data records.
     * Respond OK immediately — the actual file write is async but near-instant.
     */
    if (!log_queue) {
        nus_notify_str("ERR no_logger\n");
        return;
    }
    // Clear any rotate signal left over from an earlier TRIP_END whose wait
    // timed out, so this wait pairs with *this* rotation and not a stale one.
    if (type == LOG_MSG_TRIP_END) sd_logger_wait_rotate(0);

    log_msg_t msg = { .type = type };
    if (xQueueSend(log_queue, &msg, pdMS_TO_TICKS(200)) != pdTRUE) {
        ESP_LOGW(TAG, "Log queue full — trip marker dropped");
        nus_notify_str("ERR queue_full\n");
        return;
    }
    // Wait for sd_logger to finish closing the file and rotating the session
    // before responding OK. The phone then immediately syncs the new session.
    if (type == LOG_MSG_TRIP_END && !sd_logger_wait_rotate(5000)) {
        ESP_LOGW(TAG, "TRIP_END: session rotate not confirmed within 5s");
    }
    nus_notify_str("OK\n");
    ESP_LOGI(TAG, "Trip marker queued: %s",
             type == LOG_MSG_TRIP_START ? "TRIP_START" : "TRIP_END");
}

static void handle_status_command(void)
{
    char buf[32];
    snprintf(buf, sizeof(buf), "STATUS trip=%d\n",
             sd_logger_trip_active() ? 1 : 0);
    nus_notify_str(buf);
}

static void handle_wifi_mode_command(void)
{
    /*
     * Switch the device into web-interface (bench/service) mode.
     * We can't safely bring up WiFi/HTTP and a transmit-capable TWAI node
     * in the same session as the listen-only logging pipeline, so we
     * persist the choice to NVS and reboot — app_main() reads it back on
     * the next boot and starts the web-interface task set instead.
     */
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        nus_notify_str("ERR nvs\n");
        return;
    }
    nvs_set_u8(nvs, NVS_KEY_BOOT_MODE, BOOT_MODE_WEB_INTERFACE);
    nvs_commit(nvs);
    nvs_close(nvs);

    char reply[96];
    snprintf(reply, sizeof(reply), "WIFI_MODE ssid=%s pass=%s\n",
             WEB_INTERFACE_AP_SSID, WEB_INTERFACE_AP_PASS);
    nus_notify_str(reply);
    ESP_LOGI(TAG, "Entering web-interface mode, rebooting...");

    vTaskDelay(pdMS_TO_TICKS(200));  // give the notification time to go out
    esp_restart();
}

static void handle_summary_command(uint32_t session_id)
{
    /*
     * Read the snap_XXXX.csv file and find the TRIP_END summary row.
     * Parse its fields and emit a single compact JOB line to the phone.
     *
     * TRIP_END row format (written by sd_logger):
     *   TRIP_END,<duration_s>,<ah>,<kwh>,<soc_start>,<soc_end>,<peak_a>,
     *            <start_unix>,<peak_rpm>,<peak_motor_c10>,<peak_inv_c10>,<peak_bms_c10>,,
     *
     * JOB response format:
     *   JOB <id>,<start_unix>,<duration_s>,<ah>,<kwh>,<soc_start>,<soc_end>,
     *       <peak_a>,<peak_rpm>,<peak_motor_c>,<peak_inv_c>,<peak_bms_c>\n
     */
    char path[64];
    snprintf(path, sizeof(path), MOUNT_POINT "/snap_%04lu.csv", session_id);

    FILE *f = fopen(path, "r");
    if (!f) {
        char err[40];
        snprintf(err, sizeof(err), "ERR not_found %04lu\n", session_id);
        nus_notify_str(err);
        return;
    }

    // Scan the whole file — keep the last TRIP_END line found
    char line[256];
    char trip_end_line[256] = {0};
    while (fgets(line, sizeof(line), f)) {
        if (strncmp(line, "TRIP_END", 8) == 0) {
            strncpy(trip_end_line, line, sizeof(trip_end_line) - 1);
        }
    }
    fclose(f);

    if (trip_end_line[0] == '\0') {
        char err[40];
        snprintf(err, sizeof(err), "ERR no_trip %04lu\n", session_id);
        nus_notify_str(err);
        return;
    }

    // Parse TRIP_END fields (gracefully handle older files missing the new columns)
    unsigned long duration_s = 0, start_unix = 0;
    float   ah = 0.0f, kwh = 0.0f, peak_a = 0.0f;
    unsigned soc_start = 0, soc_end = 0;
    int peak_rpm = 0, peak_motor_c10 = 0, peak_inv_c10 = 0, peak_bms_c10 = 0;

    int n = sscanf(trip_end_line,
        "TRIP_END,%lu,%f,%f,%u,%u,%f,%lu,%d,%d,%d,%d",
        &duration_s, &ah, &kwh, &soc_start, &soc_end, &peak_a,
        &start_unix, &peak_rpm, &peak_motor_c10, &peak_inv_c10, &peak_bms_c10);
    (void)n;  // fields 8-11 silently default to 0 if absent (old firmware files)

    char job_line[192];
    snprintf(job_line, sizeof(job_line),
        "JOB %lu,%lu,%lu,%.2f,%.3f,%u,%u,%.1f,%d,%.1f,%.1f,%.1f\n",
        (unsigned long)session_id, start_unix, duration_s,
        ah, kwh, soc_start, soc_end, peak_a,
        peak_rpm,
        peak_motor_c10 / 10.0f,
        peak_inv_c10   / 10.0f,
        peak_bms_c10   / 10.0f);
    nus_notify_str(job_line);
    ESP_LOGI(TAG, "SUMMARY %04lu: %s", session_id, job_line);
}

static void dispatch_command(const char *cmd, uint16_t len, uint32_t rx_tick_ms)
{
    if (g_app_mode != APP_MODE_WEB_INTERFACE) {
        g_app_mode = APP_MODE_TELEMATICS;
    }
    uint32_t arg;
    if      (strncmp(cmd, "LIST", 4) == 0)              { handle_list_command();                    }
    else if (sscanf(cmd, "SUMMARY %lu", &arg) == 1)    { handle_summary_command(arg);              }
    else if (sscanf(cmd, "GET %lu",     &arg) == 1)    { handle_get_command(arg);                  }
    else if (sscanf(cmd, "DONE %lu",    &arg) == 1)    { handle_done_command(arg);                 }
    else if (strncmp(cmd, "TIME ",      5) == 0)       { handle_time_command(cmd + 5, rx_tick_ms); }
    else if (strncmp(cmd, "TRIP_START", 10) == 0)      { handle_trip_marker(LOG_MSG_TRIP_START);   }
    else if (strncmp(cmd, "TRIP_END",   8) == 0)       { handle_trip_marker(LOG_MSG_TRIP_END);     }
    else if (strncmp(cmd, "STATUS",     6) == 0)       { handle_status_command();                  }
    else if (strncmp(cmd, "WIFI_MODE",  9) == 0)       { handle_wifi_mode_command();                }
    else {
        ESP_LOGW(TAG, "Unknown cmd: %.*s", len, cmd);
        nus_notify_str("ERR unknown_cmd\n");
    }
}

// ── GATT RX callback ─────────────────────────────────────────────────────────

static int nus_rx_access_cb(uint16_t conn_hdl, uint16_t attr_handle,
                             struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_hdl; (void)attr_handle; (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return 0;

    // This runs in NimBLE host task context — just copy data and post to queue
    ble_cmd_t cmd = { .rx_tick_ms = vs_now_ms() };
    uint16_t om_len = OS_MBUF_PKTLEN(ctxt->om);
    if (om_len >= CMD_MAX_LEN) om_len = CMD_MAX_LEN - 1;
    ble_hs_mbuf_to_flat(ctxt->om, cmd.text, om_len, &cmd.len);
    cmd.text[cmd.len] = '\0';

    // Strip trailing CR/LF
    while (cmd.len > 0 &&
           (cmd.text[cmd.len-1] == '\n' || cmd.text[cmd.len-1] == '\r')) {
        cmd.text[--cmd.len] = '\0';
    }

    /*
     * SPD is consumed here and never reaches cmd_queue.
     *
     * The phone streams `SPD <centi_mph> <fix>` at 5Hz for the whole connection.
     * Queueing those would fill CMD_QUEUE_DEPTH within ~2s of a GET (which blocks
     * the command processor for the length of the transfer) and drop the DONE that
     * follows it — leaving last_synced unadvanced and the session re-downloading
     * forever. It would also emit one ERR unknown_cmd per frame once the queue
     * drained, which the phone mistakes for a command reply.
     *
     * Handling it in the GATT callback also deliberately leaves g_app_mode alone,
     * so a speed stream on its own never claims Telematics mode.
     */
    if (strncmp(cmd.text, "SPD", 3) == 0 &&
        (cmd.text[3] == ' ' || cmd.text[3] == '\0')) {
        s_spd_frames++;
        return 0;
    }

    if (xQueueSend(cmd_queue, &cmd, pdMS_TO_TICKS(CMD_ENQUEUE_WAIT_MS)) != pdTRUE) {
        ESP_LOGW(TAG, "Command queue full — dropped: %s", cmd.text);
    }
    return 0;
}

static int nus_tx_access_cb(uint16_t conn_hdl, uint16_t attr_handle,
                             struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_hdl; (void)attr_handle; (void)ctxt; (void)arg;
    return 0;
}

// ── GATT service table ───────────────────────────────────────────────────────

static const struct ble_gatt_svc_def nus_gatt_svcs[] = {
    {
        .type            = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid            = &nus_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid      = &nus_rx_uuid.u,
                .access_cb = nus_rx_access_cb,
                .flags     = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid       = &nus_tx_uuid.u,
                .access_cb  = nus_tx_access_cb,
                .val_handle = &nus_tx_handle,
                .flags      = BLE_GATT_CHR_F_NOTIFY,
            },
            { 0 }
        }
    },
    { 0 }
};

// ── GAP event handler ────────────────────────────────────────────────────────

static void restart_advertising(void)
{
    struct ble_gap_adv_params adv_params = {
        .conn_mode = BLE_GAP_CONN_MODE_UND,
        .disc_mode = BLE_GAP_DISC_MODE_GEN,
    };
    ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER,
                      &adv_params, gap_event_handler, NULL);
}

static int gap_event_handler(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {

    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            conn_handle       = event->connect.conn_handle;
            negotiated_mtu    = DEFAULT_CHUNK_SIZE + 3;
            // In web-interface mode there's no Telematics/Speedo detection —
            // stay in APP_MODE_WEB_INTERFACE so command dispatch keeps working.
            if (g_app_mode != APP_MODE_WEB_INTERFACE) {
                g_app_mode = APP_MODE_DETECTING;
            }
            s_connect_time_ms = (uint32_t)pdTICKS_TO_MS(xTaskGetTickCount());
            ESP_LOGI(TAG, "Phone connected — handle=%d", conn_handle);
        } else {
            conn_handle = BLE_HS_CONN_HANDLE_NONE;
            restart_advertising();
        }
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        conn_handle       = BLE_HS_CONN_HANDLE_NONE;
        // Web-interface mode persists across BLE disconnect — the user may now
        // be driving the web UI from a browser instead of the phone app.
        if (g_app_mode != APP_MODE_WEB_INTERFACE) {
            g_app_mode = APP_MODE_DETECTING;
        }
        s_connect_time_ms = 0;
        if (g_ble_live_queue) {
            raw_can_log_t tmp;
            while (xQueueReceive(g_ble_live_queue, &tmp, 0) == pdTRUE) {}
        }
        ESP_LOGI(TAG, "Disconnected — reason=%d", event->disconnect.reason);
        restart_advertising();
        break;

    case BLE_GAP_EVENT_MTU:
        /*
         * Android requests MTU 517 on connect. ESP32 NimBLE default max is 512.
         * Actual agreed value ends up here. Usable payload = mtu - 3.
         */
        negotiated_mtu = event->mtu.value;
        ESP_LOGI(TAG, "MTU=%d, chunk size=%d bytes", negotiated_mtu, negotiated_mtu - 3);
        break;

    case BLE_GAP_EVENT_SUBSCRIBE:
        ESP_LOGI(TAG, "TX notifications %s",
                 event->subscribe.cur_notify ? "enabled" : "disabled");
        break;

    default:
        break;
    }
    return 0;
}

// ── NimBLE host task ─────────────────────────────────────────────────────────

static void ble_host_task(void *param)
{
    (void)param;
    nimble_port_run();          // blocks until nimble_port_stop()
    nimble_port_freertos_deinit();
}

static void on_ble_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "No BT address");
        return;
    }

    // Advertising data: flags + name only (23 bytes — fits in 31-byte limit)
    // UUID128 goes in the scan response so it doesn't push us over the limit
    struct ble_hs_adv_fields adv_fields = {0};
    adv_fields.flags            = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    adv_fields.name             = (uint8_t *)DEVICE_NAME;
    adv_fields.name_len         = strlen(DEVICE_NAME);
    adv_fields.name_is_complete = 1;
    int rc2 = ble_gap_adv_set_fields(&adv_fields);
    if (rc2 != 0) {
        ESP_LOGE(TAG, "adv_set_fields failed: %d", rc2);
        return;
    }

    // Scan response: NUS UUID128 (visible on active scan)
    struct ble_hs_adv_fields rsp_fields = {0};
    rsp_fields.uuids128             = &nus_svc_uuid;
    rsp_fields.num_uuids128         = 1;
    rsp_fields.uuids128_is_complete = 1;
    rc2 = ble_gap_adv_rsp_set_fields(&rsp_fields);
    if (rc2 != 0) {
        ESP_LOGE(TAG, "adv_rsp_set_fields failed: %d", rc2);
        return;
    }

    struct ble_gap_adv_params adv_params = {
        .conn_mode = BLE_GAP_CONN_MODE_UND,
        .disc_mode = BLE_GAP_DISC_MODE_GEN,
    };
    ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER,
                      &adv_params, gap_event_handler, NULL);

    ESP_LOGI(TAG, "Advertising as \"%s\"", DEVICE_NAME);
}

static void on_ble_reset(int reason)
{
    ESP_LOGW(TAG, "BLE host reset — reason=%d", reason);
}

// ── Public entry point ───────────────────────────────────────────────────────

void ble_nus_task(void *pvParameters)
{
    log_queue = (QueueHandle_t)pvParameters;   // shared log queue from main
    ESP_LOGI(TAG, "BLE NUS task starting");

    cmd_queue = xQueueCreate(CMD_QUEUE_DEPTH, sizeof(ble_cmd_t));
    configASSERT(cmd_queue);
    g_ble_live_queue = xQueueCreate(128, sizeof(raw_can_log_t));
    configASSERT(g_ble_live_queue);

    nimble_port_init();

    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_svc_gap_device_name_set(DEVICE_NAME);

    // Advertise the largest MTU we can serve, so a client that offers 517 settles
    // on 512 rather than us capping it low. negotiated_mtu still governs sizing —
    // this only raises the ceiling for the exchange.
    ble_att_set_preferred_mtu(MAX_CHUNK_SIZE + 3);

    int rc = ble_gatts_count_cfg(nus_gatt_svcs);
    assert(rc == 0);
    rc = ble_gatts_add_svcs(nus_gatt_svcs);
    assert(rc == 0);

    ble_hs_cfg.sync_cb  = on_ble_sync;
    ble_hs_cfg.reset_cb = on_ble_reset;

    // NimBLE host runs in its own task — this task becomes the command processor
    nimble_port_freertos_init(ble_host_task);

    ESP_LOGI(TAG, "Command processor running");
    ble_cmd_t cmd;
    while (1) {
        TickType_t timeout = (g_app_mode == APP_MODE_SPEEDO)
                             ? pdMS_TO_TICKS(100)
                             : pdMS_TO_TICKS(1000);
        if (xQueueReceive(cmd_queue, &cmd, timeout) == pdTRUE) {
            ESP_LOGI(TAG, "RX: [%s]", cmd.text);
            dispatch_command(cmd.text, cmd.len, cmd.rx_tick_ms);
        } else if (conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            if (g_app_mode == APP_MODE_DETECTING) {
                uint32_t now_ms = (uint32_t)pdTICKS_TO_MS(xTaskGetTickCount());
                if (s_connect_time_ms > 0 && (now_ms - s_connect_time_ms) >= 3000) {
                    g_app_mode = APP_MODE_SPEEDO;
                    ESP_LOGI(TAG, "No command received — entering Speedo mode");
                }
            } else if (g_app_mode == APP_MODE_SPEEDO) {
                // Drain live queue and stream CAN frames as GVRET CSV to Speedo app
                raw_can_log_t frame;
                char buf[512];
                int buf_len = 0;
                bool disconnected = false;
                while (!disconnected &&
                       xQueueReceive(g_ble_live_queue, &frame, 0) == pdTRUE) {
                    char line[64];
                    int line_len = snprintf(line, sizeof(line),
                        "%lu,%lu,0,0,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
                        (unsigned long)frame.tick_ms,
                        (unsigned long)frame.id,
                        frame.dlc,
                        frame.data[0], frame.data[1], frame.data[2], frame.data[3],
                        frame.data[4], frame.data[5], frame.data[6], frame.data[7]);
                    if (line_len <= 0 || line_len >= (int)sizeof(line)) continue;
                    if (buf_len + line_len > (int)sizeof(buf)) {
                        if (nus_notify(buf, (uint16_t)buf_len) != 0) {
                            disconnected = true;
                            break;
                        }
                        vTaskDelay(pdMS_TO_TICKS(20));
                        buf_len = 0;
                    }
                    memcpy(buf + buf_len, line, line_len);
                    buf_len += line_len;
                }
                if (!disconnected && buf_len > 0) nus_notify(buf, (uint16_t)buf_len);
            } else if (g_app_mode == APP_MODE_TELEMATICS) {
                // Telematics mode: periodic CAN activity heartbeat
                char buf[32];
                snprintf(buf, sizeof(buf), "CAN %lu\n", can_handler_frame_count());
                nus_notify_str(buf);

                // Report consumed speed frames every ~30s so it's visible on the
                // monitor that SPD is arriving and being dropped before the queue.
                static uint8_t spd_log_ctr = 0;
                if (++spd_log_ctr >= 30) {
                    ESP_LOGI(TAG, "SPD frames consumed: %lu (mtu=%u)",
                             (unsigned long)s_spd_frames, negotiated_mtu);
                    spd_log_ctr = 0;
                }
            }
            // APP_MODE_WEB_INTERFACE: no periodic heartbeat — command/reply only
        }
    }
}
