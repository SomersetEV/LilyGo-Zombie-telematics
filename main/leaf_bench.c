// Nissan Leaf (AZE0, 2013-2017) inverter + PDM bench tester. See leaf_bench.h.
//
// Message layouts and the VCM/LBC emulation are taken from the ZombieVerter
// VCU firmware (damienmaguire/Stm32-vcu: leafinv.cpp, NissanPDM.cpp,
// NissLeafMng.cpp), which drives exactly this hardware in conversions:
//
//   Inverter -> 0x1DA (10 ms)  DC volts, motor RPM, status/error byte
//            -> 0x55A (100 ms) motor and inverter temperature, deg F
//   PDM      -> 0x390 (100 ms) OBC status: AC volts present, plug (PP),
//                              available power from the pilot (CP), actual power
//            -> 0x393 (100 ms) OBC status (not decoded here, raw only)
//            -> 0x679          sent once when an EVSE plug is inserted (wake)
//   VCM      -> 0x11A, 0x1D4, 0x1F2 (10 ms), 0x50B (100 ms)
//   LBC      -> 0x1DB, 0x1DC (10 ms), 0x55B, 0x59E, 0x5BC (100 ms)
//
// Anything else on the bus still shows up in the per-ID table with its raw
// bytes, so a message this file doesn't know about is never hidden.
#include "leaf_bench.h"
#include "can_handler.h"   // CAN_TX_PIN / CAN_RX_PIN / CAN_5V_EN_PIN / CAN_SE_PIN

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_mac.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "driver/gpio.h"
#include "mdns.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>

static const char *TAG = "LEAFBENCH";

// ── dashboard page, embedded by main/CMakeLists.txt (EMBED_TXTFILES) ─────────
extern const char leaf_bench_html_start[] asm("_binary_leaf_bench_html_start");
extern const char leaf_bench_html_end[]   asm("_binary_leaf_bench_html_end");

// ── VCM emulation modes ──────────────────────────────────────────────────────
typedef enum {
    VCM_OFF = 0,      // listen (and ACK) only — nothing transmitted
    VCM_IDLE,         // key on, Park, HV off, 0 Nm, 0 kW charge
    VCM_CHARGE,       // charge handshake: Park, car off, charge mode, 0 kW
    VCM_MODE_COUNT,
} vcm_mode_t;

static volatile vcm_mode_t s_vcm_mode = VCM_OFF;   // never persisted: OFF at every boot

// ── per-ID statistics ────────────────────────────────────────────────────────
#define MAX_IDS        96
#define CHANGE_HOLD_US 2000000   // a byte counts as "changing" for 2 s after it changes

typedef struct {
    uint32_t id;
    bool     ext;
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t count;
    uint32_t count_prev_sec;
    uint16_t hz;
    int64_t  last_us;
    int64_t  chg_us[8];          // when each byte last changed
} id_stat_t;

// ── decoded inverter / PDM state ─────────────────────────────────────────────
typedef struct {
    int64_t  last_1da_us, last_55a_us;
    float    volts;
    int16_t  rpm;
    bool     rpm_valid;
    uint8_t  status;             // 0x1DA byte 6
    int16_t  motor_c, inv_c;
} inv_state_t;

typedef struct {
    int64_t  last_390_us, last_393_us, last_679_us;
    uint32_t wake_count;
    uint8_t  ac_stat;            // 0x390 byte 3 bits 3-4: 0 none, 1 ~110 V, 2 ~230 V
    uint8_t  plug;               // 0x390 byte 5 low nibble: 0x4 16 A, 0x8 32 A plug
    uint8_t  act_pwr;            // 0x390 byte 1, 0.1 kW
    uint8_t  avail_pwr;          // 0x390 byte 6, 0.1 kW (follows the pilot duty)
} pdm_state_t;

static SemaphoreHandle_t s_lock;
static id_stat_t   s_ids[MAX_IDS];
static int         s_n_ids;
static uint32_t    s_ids_overflow;      // frames whose ID didn't fit in the table
static inv_state_t s_inv;
static pdm_state_t s_pdm;

// ── bus counters (ISR / tasks; plain 32-bit words) ───────────────────────────
static twai_node_handle_t s_node;
static QueueHandle_t      s_rx_queue;
static volatile uint32_t  s_rx_total, s_rx_isr_drops, s_rx_fps, s_rx_prev_sec;
static volatile uint32_t  s_tx_ok, s_tx_fail, s_tx_queue_full;
static volatile uint32_t  s_bus_recoveries;
static int64_t            s_start_us;

typedef struct {
    int64_t  ts_us;
    uint32_t id;
    uint8_t  dlc;
    uint8_t  flags;              // bit0 extended, bit1 transmitted by us
    uint8_t  data[8];
} frame_rec_t;

#define FR_EXT 0x01
#define FR_TX  0x02

// ── rolling capture for /api/trace.csv ───────────────────────────────────────
static frame_rec_t     *s_trace;
static size_t           s_trace_cap, s_trace_head, s_trace_len;
static volatile bool    s_trace_paused;
static portMUX_TYPE     s_trace_mux = portMUX_INITIALIZER_UNLOCKED;

static void trace_add(const frame_rec_t *r)
{
    if (!s_trace || s_trace_paused) return;
    portENTER_CRITICAL(&s_trace_mux);
    s_trace[s_trace_head] = *r;
    s_trace_head = (s_trace_head + 1) % s_trace_cap;
    if (s_trace_len < s_trace_cap) s_trace_len++;
    portEXIT_CRITICAL(&s_trace_mux);
}

// ── Nissan CRC-8 (poly 0x85) over bytes 0-6, result in byte 7 ────────────────
// Bit-for-bit the same as NissLeafMng::nissan_crc in ZombieVerter.
static void nissan_crc(uint8_t *data)
{
    data[7] = 0;
    uint8_t crc = 0;
    for (int b = 0; b < 8; b++) {
        for (int i = 7; i >= 0; i--) {
            uint8_t bit = (data[b] >> i) & 1;
            if (crc >= 0x80) crc = (uint8_t)(((crc << 1) + bit) ^ 0x85);
            else             crc = (uint8_t)((crc << 1) + bit);
        }
    }
    data[7] = crc;
}

static int16_t f_to_c(uint8_t f) { return (int16_t)(((int)f - 32) * 5 / 9); }

// ── CAN RX ───────────────────────────────────────────────────────────────────

static bool IRAM_ATTR rx_done_cb(twai_node_handle_t handle,
                                 const twai_rx_done_event_data_t *edata, void *ctx)
{
    (void)edata; (void)ctx;
    uint8_t buf[8] = {0};
    twai_frame_t rx = { .buffer = buf, .buffer_len = sizeof(buf) };
    if (twai_node_receive_from_isr(handle, &rx) != ESP_OK) return false;

    frame_rec_t r = {
        .ts_us = esp_timer_get_time(),
        .id    = rx.header.id,
        .dlc   = (uint8_t)(rx.header.dlc < 8 ? rx.header.dlc : 8),
        .flags = rx.header.ide ? FR_EXT : 0,
    };
    memcpy(r.data, buf, 8);

    BaseType_t woken = pdFALSE;
    if (xQueueSendFromISR(s_rx_queue, &r, &woken) != pdTRUE) s_rx_isr_drops++;
    return woken == pdTRUE;
}

static bool IRAM_ATTR tx_done_cb(twai_node_handle_t handle,
                                 const twai_tx_done_event_data_t *edata, void *ctx)
{
    (void)handle; (void)ctx;
    if (edata && edata->is_tx_success) s_tx_ok++;
    else                               s_tx_fail++;
    return false;
}

static void decode_known(const frame_rec_t *r)
{
    const uint8_t *b = r->data;
    if (r->flags & FR_EXT) return;

    switch (r->id) {
    case 0x1DA:   // inverter: voltage, RPM, status
        if (r->dlc < 7) return;
        s_inv.last_1da_us = r->ts_us;
        s_inv.volts  = (float)(((uint16_t)b[0] << 2) | (b[1] >> 6)) * 0.5f;
        {
            int32_t raw = ((int32_t)b[4] << 7) | (b[5] >> 1);   // 15-bit signed
            s_inv.rpm_valid = raw != 0x7fff;
            if (raw > 0x3fff) raw -= 0x8000;
            s_inv.rpm = s_inv.rpm_valid ? (int16_t)raw : 0;
        }
        s_inv.status = b[6];
        break;
    case 0x55A:   // inverter: temperatures (deg F)
        if (r->dlc < 3) return;
        s_inv.last_55a_us = r->ts_us;
        s_inv.motor_c = f_to_c(b[1]);
        s_inv.inv_c   = f_to_c(b[2]);
        break;
    case 0x390:   // PDM / OBC status
        if (r->dlc < 7) return;
        s_pdm.last_390_us = r->ts_us;
        s_pdm.ac_stat   = (b[3] >> 3) & 0x03;
        s_pdm.plug      = b[5] & 0x0F;
        s_pdm.act_pwr   = b[1];
        s_pdm.avail_pwr = b[6];
        break;
    case 0x393:
        s_pdm.last_393_us = r->ts_us;
        break;
    case 0x679:   // PDM wake-up on EVSE plug insertion
        s_pdm.last_679_us = r->ts_us;
        s_pdm.wake_count++;
        break;
    default:
        break;
    }
}

static void account_frame(const frame_rec_t *r)
{
    bool ext = (r->flags & FR_EXT) != 0;
    id_stat_t *s = NULL;
    for (int i = 0; i < s_n_ids; i++) {
        if (s_ids[i].id == r->id && s_ids[i].ext == ext) { s = &s_ids[i]; break; }
    }
    if (!s) {
        if (s_n_ids >= MAX_IDS) { s_ids_overflow++; return; }
        s = &s_ids[s_n_ids++];
        memset(s, 0, sizeof(*s));
        s->id  = r->id;
        s->ext = ext;
        memcpy(s->data, r->data, 8);
    }
    for (int i = 0; i < 8; i++) {
        if (s->data[i] != r->data[i]) s->chg_us[i] = r->ts_us;
    }
    if (s->count > 0 && s->dlc != r->dlc) {
        for (int i = 0; i < 8; i++) s->chg_us[i] = r->ts_us;
    }
    s->dlc = r->dlc;
    memcpy(s->data, r->data, 8);
    s->count++;
    s->last_us = r->ts_us;
}

static void per_second_update(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < s_n_ids; i++) {
        s_ids[i].hz = (uint16_t)(s_ids[i].count - s_ids[i].count_prev_sec);
        s_ids[i].count_prev_sec = s_ids[i].count;
    }
    xSemaphoreGive(s_lock);
    uint32_t total = s_rx_total;
    s_rx_fps      = total - s_rx_prev_sec;
    s_rx_prev_sec = total;

    // Bus-off is latched until explicitly recovered. On a bench that is usually
    // a wiring/termination problem or someone unplugging the harness; recover
    // so the tool keeps working once it's fixed.
    twai_node_status_t st = {0};
    if (twai_node_get_info(s_node, &st, NULL) == ESP_OK && st.state == TWAI_ERROR_BUS_OFF) {
        ESP_LOGW(TAG, "CAN bus-off, recovering");
        twai_node_recover(s_node);
        s_bus_recoveries++;
    }
}

static esp_err_t can_bringup(void)
{
    // Power the transceiver and take it out of standby (see can_handler.h).
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << CAN_5V_EN_PIN) | (1ULL << CAN_SE_PIN),
        .mode         = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    gpio_set_level(CAN_5V_EN_PIN, 1);
    gpio_set_level(CAN_SE_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(20));

    twai_onchip_node_config_t cfg = {
        .io_cfg = {
            .tx = CAN_TX_PIN,
            .rx = CAN_RX_PIN,
            .quanta_clk_out    = -1,
            .bus_off_indicator = -1,
        },
        .bit_timing     = { .bitrate = 500000 },
        .tx_queue_depth = 16,
        .flags          = { .enable_listen_only = 0 },
    };
    esp_err_t err = twai_new_node_onchip(&cfg, &s_node);
    if (err != ESP_OK) return err;

    twai_mask_filter_config_t accept_all = { .id = 0, .mask = 0 };
    twai_node_config_mask_filter(s_node, 0, &accept_all);

    twai_event_callbacks_t cbs = { .on_rx_done = rx_done_cb, .on_tx_done = tx_done_cb };
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(s_node, &cbs, NULL));
    return twai_node_enable(s_node);
}

// Runs on core 1: twai_new_node_onchip() allocates its interrupt on the calling
// core, and WiFi owns core 0 (see oi_can.c for the same constraint).
static void bench_rx_task(void *arg)
{
    SemaphoreHandle_t ready = (SemaphoreHandle_t)arg;
    esp_err_t err = can_bringup();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "CAN bring-up failed: %s", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "CAN up: 500 kbit/s, normal mode (ACKing), all IDs accepted");
    }
    xSemaphoreGive(ready);
    if (err != ESP_OK) { vTaskDelete(NULL); return; }

    int64_t next_sec = esp_timer_get_time() + 1000000;
    frame_rec_t r;
    while (1) {
        if (xQueueReceive(s_rx_queue, &r, pdMS_TO_TICKS(100)) == pdTRUE) {
            s_rx_total++;
            trace_add(&r);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            account_frame(&r);
            decode_known(&r);
            xSemaphoreGive(s_lock);
        }
        if (esp_timer_get_time() >= next_sec) {
            next_sec += 1000000;
            per_second_update();
        }
    }
}

// ── CAN TX: VCM / LBC emulation ──────────────────────────────────────────────
// twai_node_transmit() queues a pointer to the frame, so the frame and its
// buffer must stay untouched until the controller has sent it. A ring of
// slots larger than (tx_queue_depth + 1 in flight) guarantees that: a slot is
// only reused after TX_SLOTS later frames were successfully queued.
#define TX_SLOTS 32
typedef struct { twai_frame_t f; uint8_t buf[8]; } tx_slot_t;
static tx_slot_t s_tx_ring[TX_SLOTS];
static unsigned  s_tx_idx;

static void bench_send(uint32_t id, const uint8_t *data, uint8_t dlc)
{
    tx_slot_t *s = &s_tx_ring[s_tx_idx];
    memset(s, 0, sizeof(*s));
    memcpy(s->buf, data, dlc);
    s->f.header.id  = id;
    s->f.header.dlc = dlc;
    s->f.buffer     = s->buf;
    s->f.buffer_len = dlc;
    if (twai_node_transmit(s_node, &s->f, 0) != ESP_OK) {
        s_tx_queue_full++;        // nobody ACKing us, or bus-off: queue backed up
        return;
    }
    s_tx_idx = (s_tx_idx + 1) % TX_SLOTS;

    frame_rec_t r = { .ts_us = esp_timer_get_time(), .id = id, .dlc = dlc, .flags = FR_TX };
    memcpy(r.data, data, dlc);
    trace_add(&r);
}

static void send_10ms(vcm_mode_t mode, uint8_t ctr)
{
    const bool charge = (mode == VCM_CHARGE);
    uint8_t b[8];

    // 0x11A — VCM shifter / system state. Park; 0x40 = car on, 0x80 = car off (charging).
    static const uint8_t d34[4][2] = { {0xaa, 0xc0}, {0x55, 0x00}, {0x55, 0x40}, {0xaa, 0x80} };
    memset(b, 0, sizeof(b));
    b[0] = 0x01;                       // Park
    b[1] = charge ? 0x80 : 0x40;
    b[3] = d34[ctr][0];
    b[4] = d34[ctr][1];
    b[6] = ctr;
    nissan_crc(b);
    bench_send(0x11A, b, 8);

    // 0x1D4 — target torque. Always 0 Nm. Byte 4 = HV status (0x02 off, 0x07 on).
    memset(b, 0, sizeof(b));
    b[0] = 0xF7;
    b[1] = 0x70;
    b[2] = 0x00;                       // torque request high bits: 0
    b[3] = 0x00;                       // torque request low bits: 0
    b[4] = (uint8_t)((charge ? 0x07 : 0x02) | (ctr << 6));
    b[5] = 0x44;
    b[6] = charge ? 0xE0 : 0x30;
    nissan_crc(b);
    bench_send(0x1D4, b, 8);

    // 0x1F2 — charge power / DC-DC control to the PDM. 0x64 = 0 kW, always.
    memset(b, 0, sizeof(b));
    b[0] = 0x30;
    b[1] = 0x64;
    b[2] = 0x20;
    b[3] = 0xAC;
    b[5] = 0x3C;
    b[6] = ctr;
    b[7] = 0x92;
    bench_send(0x1F2, b, 8);

    // 0x1DB — LBC battery status: 0 A, 0 V, main-relay permission, normal limits.
    memset(b, 0, sizeof(b));
    b[3] = 0x2b;
    b[4] = 0x40;
    b[6] = ctr;
    nissan_crc(b);
    bench_send(0x1DB, b, 8);

    // 0x1DC — LBC power limits.
    memset(b, 0, sizeof(b));
    b[0] = 0xA0;
    b[1] = 0x0A;
    b[2] = 0x05;
    b[3] = 0xD5;
    b[6] = ctr;
    nissan_crc(b);
    bench_send(0x1DC, b, 8);
}

static void send_100ms(uint8_t ctr)
{
    static const uint8_t m50b[7] = { 0x00, 0x00, 0x06, 0xc0, 0x00, 0x00, 0x00 };
    bench_send(0x50B, m50b, 7);

    uint8_t b[8] = { 0xA4, 0x40, 0xAA, 0x00, 0xDF, 0xC0, (uint8_t)(0x10 | ctr), 0 };
    nissan_crc(b);
    bench_send(0x55B, b, 8);

    static const uint8_t m59e[8] = { 0x00, 0x00, 0x0c, 0x76, 0x18, 0x00, 0x00, 0x00 };
    bench_send(0x59E, m59e, 8);

    static const uint8_t m5bc[8] = { 0x3D, 0x80, 0xF0, 0x64, 0xB0, 0x01, 0x00, 0x32 };
    bench_send(0x5BC, m5bc, 8);
}

static void bench_tx_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(10) ? pdMS_TO_TICKS(10) : 1;
    uint8_t ctr10 = 0, ctr100 = 0, div = 0;
    vcm_mode_t prev = VCM_OFF;

    while (1) {
        vTaskDelayUntil(&last, period);
        vcm_mode_t mode = s_vcm_mode;

        if (mode == VCM_OFF) {
            if (prev != VCM_OFF) {
                // Same "go to sleep" frame ZombieVerter sends when it stops talking.
                static const uint8_t sleep50b[7] = { 0 };
                bench_send(0x50B, sleep50b, 7);
                ESP_LOGI(TAG, "VCM emulation off");
            }
            prev = mode;
            continue;
        }
        if (prev != mode) ESP_LOGI(TAG, "VCM emulation mode %d", (int)mode);
        prev = mode;

        ctr10 = (ctr10 + 1) & 3;
        send_10ms(mode, ctr10);
        if (++div >= 10) {
            div = 0;
            ctr100 = (ctr100 + 1) & 3;
            send_100ms(ctr100);
        }
    }
}

// ── HTTP: chunked writer ─────────────────────────────────────────────────────
typedef struct { httpd_req_t *req; char buf[1024]; size_t len; } writer_t;

static void w_flush(writer_t *w)
{
    if (w->len) httpd_resp_send_chunk(w->req, w->buf, w->len);
    w->len = 0;
}

static void w_printf(writer_t *w, const char *fmt, ...)
{
    char tmp[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n >= (int)sizeof(tmp)) n = sizeof(tmp) - 1;
    if (w->len + n > sizeof(w->buf)) w_flush(w);
    memcpy(w->buf + w->len, tmp, n);
    w->len += n;
}

static void w_finish(writer_t *w)
{
    w_flush(w);
    httpd_resp_send_chunk(w->req, NULL, 0);
}

static long age_ms(int64_t now, int64_t then) { return then ? (long)((now - then) / 1000) : -1; }

// ── HTTP handlers ────────────────────────────────────────────────────────────

static esp_err_t index_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    // EMBED_TXTFILES appends a NUL; don't send it.
    return httpd_resp_send(req, leaf_bench_html_start, leaf_bench_html_end - leaf_bench_html_start - 1);
}

static esp_err_t status_handler(httpd_req_t *req)
{
    static id_stat_t ids[MAX_IDS];   // httpd runs handlers on one task, so static is safe
    int n;
    uint32_t overflow;
    inv_state_t inv;
    pdm_state_t pdm;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    n = s_n_ids;
    memcpy(ids, s_ids, sizeof(id_stat_t) * n);
    overflow = s_ids_overflow;
    inv = s_inv;
    pdm = s_pdm;
    xSemaphoreGive(s_lock);

    int64_t now = esp_timer_get_time();
    twai_node_status_t st = {0};
    twai_node_record_t rec = {0};
    twai_node_get_info(s_node, &st, &rec);
    static const char *state_names[] = { "error-active", "error-warning", "error-passive", "bus-off" };
    const char *state = st.state < 4 ? state_names[st.state] : "?";

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    writer_t *w = malloc(sizeof(writer_t));
    if (!w) return httpd_resp_send_500(req);
    w->req = req;
    w->len = 0;

    w_printf(w, "{\"up_ms\":%lld,\"vcm\":%d,\"heap\":%u,",
             (long long)((now - s_start_us) / 1000), (int)s_vcm_mode,
             (unsigned)esp_get_free_heap_size());
    w_printf(w, "\"bus\":{\"state\":\"%s\",\"tec\":%u,\"rec\":%u,\"bus_err\":%lu,"
                "\"rx\":%lu,\"fps\":%lu,\"rx_drop\":%lu,\"tx_ok\":%lu,\"tx_fail\":%lu,"
                "\"tx_full\":%lu,\"recover\":%lu,\"id_overflow\":%lu},",
             state, (unsigned)st.tx_error_count, (unsigned)st.rx_error_count,
             (unsigned long)rec.bus_err_num,
             (unsigned long)s_rx_total, (unsigned long)s_rx_fps, (unsigned long)s_rx_isr_drops,
             (unsigned long)s_tx_ok, (unsigned long)s_tx_fail, (unsigned long)s_tx_queue_full,
             (unsigned long)s_bus_recoveries, (unsigned long)overflow);
    w_printf(w, "\"inv\":{\"age\":%ld,\"tage\":%ld,\"volts\":%.1f,\"rpm\":%d,\"rpm_ok\":%d,"
                "\"status\":%u,\"motor_c\":%d,\"inv_c\":%d},",
             age_ms(now, inv.last_1da_us), age_ms(now, inv.last_55a_us), (double)inv.volts,
             inv.rpm, inv.rpm_valid ? 1 : 0, inv.status, inv.motor_c, inv.inv_c);
    w_printf(w, "\"pdm\":{\"age\":%ld,\"age393\":%ld,\"wage\":%ld,\"wakes\":%lu,"
                "\"ac\":%u,\"plug\":%u,\"act\":%u,\"avail\":%u},",
             age_ms(now, pdm.last_390_us), age_ms(now, pdm.last_393_us),
             age_ms(now, pdm.last_679_us), (unsigned long)pdm.wake_count,
             pdm.ac_stat, pdm.plug, pdm.act_pwr, pdm.avail_pwr);

    w_printf(w, "\"ids\":[");
    for (int i = 0; i < n; i++) {
        const id_stat_t *s = &ids[i];
        unsigned chg = 0;
        for (int b = 0; b < 8; b++) {
            if (s->chg_us[b] && now - s->chg_us[b] < CHANGE_HOLD_US) chg |= 1u << b;
        }
        char hex[17];
        for (int b = 0; b < s->dlc && b < 8; b++) sprintf(hex + 2 * b, "%02X", s->data[b]);
        hex[2 * (s->dlc < 8 ? s->dlc : 8)] = 0;
        w_printf(w, "%s{\"id\":%lu,\"x\":%d,\"d\":\"%s\",\"n\":%lu,\"hz\":%u,\"age\":%ld,\"chg\":%u}",
                 i ? "," : "", (unsigned long)s->id, s->ext ? 1 : 0, hex,
                 (unsigned long)s->count, s->hz, age_ms(now, s->last_us), chg);
    }
    w_printf(w, "]}");
    w_finish(w);
    free(w);
    return ESP_OK;
}

static bool query_int(httpd_req_t *req, const char *key, int *out)
{
    char q[64], v[16];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) return false;
    if (httpd_query_key_value(q, key, v, sizeof(v)) != ESP_OK) return false;
    *out = atoi(v);
    return true;
}

static esp_err_t vcm_handler(httpd_req_t *req)
{
    int mode;
    if (!query_int(req, "mode", &mode) || mode < 0 || mode >= VCM_MODE_COUNT) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "mode must be 0, 1 or 2");
    }
    s_vcm_mode = (vcm_mode_t)mode;
    return httpd_resp_sendstr(req, "ok");
}

static esp_err_t clear_handler(httpd_req_t *req)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_n_ids = 0;
    s_ids_overflow = 0;
    memset(&s_inv, 0, sizeof(s_inv));
    memset(&s_pdm, 0, sizeof(s_pdm));
    xSemaphoreGive(s_lock);
    s_rx_total = s_rx_prev_sec = s_rx_fps = s_rx_isr_drops = 0;
    s_tx_ok = s_tx_fail = s_tx_queue_full = s_bus_recoveries = 0;
    portENTER_CRITICAL(&s_trace_mux);
    s_trace_head = s_trace_len = 0;
    portEXIT_CRITICAL(&s_trace_mux);
    return httpd_resp_sendstr(req, "ok");
}

// SavvyCAN "GVRET" CSV, which SavvyCAN (and most CAN tools) open directly.
static esp_err_t trace_handler(httpd_req_t *req)
{
    if (!s_trace) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no capture buffer");

    s_trace_paused = true;           // freeze the ring while it's read out
    vTaskDelay(1);
    portENTER_CRITICAL(&s_trace_mux);
    size_t len = s_trace_len, head = s_trace_head;
    portEXIT_CRITICAL(&s_trace_mux);
    size_t start = (head + s_trace_cap - len) % s_trace_cap;

    httpd_resp_set_type(req, "text/csv");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"leaf_bench.csv\"");
    writer_t *w = malloc(sizeof(writer_t));
    if (!w) { s_trace_paused = false; return httpd_resp_send_500(req); }
    w->req = req;
    w->len = 0;
    w_printf(w, "Time Stamp,ID,Extended,Dir,Bus,LEN,D1,D2,D3,D4,D5,D6,D7,D8\n");
    for (size_t i = 0; i < len; i++) {
        const frame_rec_t *r = &s_trace[(start + i) % s_trace_cap];
        char line[96];
        int p = snprintf(line, sizeof(line), "%lld,%08lX,%s,%s,0,%u",
                         (long long)(r->ts_us - s_start_us), (unsigned long)r->id,
                         (r->flags & FR_EXT) ? "true" : "false",
                         (r->flags & FR_TX) ? "Tx" : "Rx", r->dlc);
        for (int b = 0; b < 8; b++) {
            if (b < r->dlc) p += snprintf(line + p, sizeof(line) - p, ",%02X", r->data[b]);
            else            p += snprintf(line + p, sizeof(line) - p, ",");
        }
        w_printf(w, "%s\n", line);
    }
    w_finish(w);
    free(w);
    s_trace_paused = false;
    return ESP_OK;
}

static esp_err_t favicon_handler(httpd_req_t *req)
{
    httpd_resp_set_status(req, "204 No Content");
    return httpd_resp_send(req, NULL, 0);
}

static esp_err_t start_http(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 8;
    cfg.stack_size       = 6144;
    cfg.lru_purge_enable = true;
    cfg.core_id          = 0;
    httpd_handle_t srv = NULL;
    esp_err_t err = httpd_start(&srv, &cfg);
    if (err != ESP_OK) return err;

    static const httpd_uri_t routes[] = {
        { .uri = "/",              .method = HTTP_GET, .handler = index_handler },
        { .uri = "/api/status",    .method = HTTP_GET, .handler = status_handler },
        { .uri = "/api/vcm",       .method = HTTP_GET, .handler = vcm_handler },
        { .uri = "/api/clear",     .method = HTTP_GET, .handler = clear_handler },
        { .uri = "/api/trace.csv", .method = HTTP_GET, .handler = trace_handler },
        { .uri = "/favicon.ico",   .method = HTTP_GET, .handler = favicon_handler },
    };
    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); i++) {
        httpd_register_uri_handler(srv, &routes[i]);
    }
    return ESP_OK;
}

// ── WiFi AP + mDNS ───────────────────────────────────────────────────────────

static esp_err_t start_wifi(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));

    wifi_config_t ap = {0};
    strncpy((char *)ap.ap.ssid, LEAF_BENCH_AP_SSID, sizeof(ap.ap.ssid) - 1);
    ap.ap.ssid_len = strlen(LEAF_BENCH_AP_SSID);
    strncpy((char *)ap.ap.password, LEAF_BENCH_AP_PASS, sizeof(ap.ap.password) - 1);
    ap.ap.authmode       = WIFI_AUTH_WPA2_PSK;
    ap.ap.max_connection = 4;
    ap.ap.channel        = 6;
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "WiFi AP \"%s\" (password \"%s\") -> http://192.168.4.1/",
             LEAF_BENCH_AP_SSID, LEAF_BENCH_AP_PASS);

    if (mdns_init() == ESP_OK) {
        mdns_hostname_set(LEAF_BENCH_MDNS);
        mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
        ESP_LOGI(TAG, "mDNS: http://%s.local/", LEAF_BENCH_MDNS);
    }
    return ESP_OK;
}

// ── entry point ──────────────────────────────────────────────────────────────

esp_err_t leaf_bench_start(void)
{
    s_start_us = esp_timer_get_time();
    s_lock     = xSemaphoreCreateMutex();
    s_rx_queue = xQueueCreate(512, sizeof(frame_rec_t));
    configASSERT(s_lock && s_rx_queue);

    // Capture buffer from the heap (only this mode pays for it). Take what fits.
    for (size_t cap = 3000; cap >= 500; cap /= 2) {
        s_trace = malloc(cap * sizeof(frame_rec_t));
        if (s_trace) { s_trace_cap = cap; break; }
    }
    ESP_LOGI(TAG, "Capture buffer: %u frames", (unsigned)s_trace_cap);

    SemaphoreHandle_t ready = xSemaphoreCreateBinary();
    xTaskCreatePinnedToCore(bench_rx_task, "bench_rx", 4096, ready, 6, NULL, 1);
    xSemaphoreTake(ready, portMAX_DELAY);
    vSemaphoreDelete(ready);
    if (!s_node) return ESP_FAIL;
    xTaskCreatePinnedToCore(bench_tx_task, "bench_tx", 3072, NULL, 7, NULL, 1);

    esp_err_t err = start_wifi();
    if (err != ESP_OK) return err;
    return start_http();
}
