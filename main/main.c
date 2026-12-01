#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"

#include "easy_gpio.h"
#include "lora.h"

#if CONFIG_FREERTOS_HZ < 1000
#error "Atur CONFIG_FREERTOS_HZ=1000 agar polling dan timer millisecond konsisten"
#endif

static const char *TAG = "PRS_PANTRY";

typedef enum {
    NODE_MAIN   = 1,
    NODE_PANTRY = 2,
    NODE_ICE    = 3,
    NODE_OVEN   = 4,
    NODE_DRONE  = 5
} node_id_t;

static const uint8_t s_node_id = NODE_PANTRY;

#define PIN_LORA_SCK     4
#define PIN_LORA_MISO    5
#define PIN_LORA_MOSI    6
#define PIN_LORA_NSS     7
#define PIN_LORA_RST     8
#define PIN_LORA_DIO0    2

#define PIN_SR_LATCH     0
#define PIN_SR_CLK       3
#define PIN_SR_DATA      10
#define PIN_EN_MOTOR     1

#define PIN_SERVO        20
#define PIN_SW_DOCK      21
#define PIN_BTN_MANUAL   9

#define DOCK_SIMULATION_JUMPER  1
#define PRS_SIMULASI_MEKANISME 1
#define PRS_ENABLE_ACTUATORS   0
#define PRS_CALIBRATION_OK     0
#define PRS_PCB_VERIFIED       0
#define PRS_MANUAL_BENCH_MODE  0
#define PRS_PHYSICAL_ENABLED   (PRS_ENABLE_ACTUATORS && !PRS_SIMULASI_MEKANISME)
#define DOCK_ACTIVE_LEVEL      LOW

#if PRS_ENABLE_ACTUATORS && !PRS_PCB_VERIFIED
#error "Verifikasi PCB, header uji, catu daya dan limit switch sebelum mengaktifkan aktuator"
#endif

#if PRS_ENABLE_ACTUATORS && !PRS_MANUAL_BENCH_MODE
#error "V5 fisik hanya untuk uji meja; transaksi fisik belum tervalidasi"
#endif

#define ENABLE_MANUAL_BUTTON  1

#define TOTAL_SLOT       12
#define DOCK_SIDES       6
#define PKT_LEN          3
_Static_assert(PKT_LEN == 3, "Paket LoRa harus 3 byte");
_Static_assert(TOTAL_SLOT == DOCK_SIDES * 2, "Setiap sisi punya 2 jalur stok");

#define LORA_FREQ_HZ     433000000
#define LORA_TX_POWER_MW 9
#define TASK_POLL_MS     10
#define STATUS_LOG_MS    30000
#define TX_ERROR_LOG_MS  10000
#define DOCK_DEBOUNCE_MS 30
#define BUTTON_DEBOUNCE_MS 30
#define BUTTON_HOLD_MS   3000
#define SERVO_PWM_HZ     50
#define SERVO_PWM_BITS   13
#define SERVO_US_GREEN   1200
#define SERVO_US_RED     1533
#define SERVO_DELAY_MS   400
#define PRS_N20_TRAVEL_MM                  660UL
#define PRS_N20_ASSUMED_OUTPUT_RPM         300UL
#define PRS_N20_ASSUMED_PULLEY_DIAMETER_MM 9UL
#define PRS_N20_PI_SCALED                 3141593ULL
#define PRS_N20_TRAVEL_TIME_MS ((PRS_N20_TRAVEL_MM * 60000000000ULL + (PRS_N20_ASSUMED_OUTPUT_RPM * PRS_N20_ASSUMED_PULLEY_DIAMETER_MM * PRS_N20_PI_SCALED) - 1ULL) / (PRS_N20_ASSUMED_OUTPUT_RPM * PRS_N20_ASSUMED_PULLEY_DIAMETER_MM * PRS_N20_PI_SCALED))
#define PRS_MOTOR_STOP_MARGIN_MS   2000UL
#define PULL_MS PRS_N20_TRAVEL_TIME_MS
#define PRS_BACKUP_MS (PULL_MS + PRS_MOTOR_STOP_MARGIN_MS)
#define DRONE_FRESH_MS              500U
#define PULL_TELEMETRY_TIMEOUT_MS   2500U

#if PRS_ENABLE_ACTUATORS && (PRS_SIMULASI_MEKANISME || !PRS_CALIBRATION_OK)
#error "Aktuator Pantry memerlukan mode fisik dan kalibrasi mekanisme"
#endif

#if PRS_ENABLE_ACTUATORS && (PRS_N20_TRAVEL_TIME_MS == 0)
#error "Kalibrasi waktu tempuh motor N20 untuk 660 mm wajib diisi sebelum mode fisik"
#endif

#if PRS_ENABLE_ACTUATORS && DOCK_SIMULATION_JUMPER
#error "Aktuator fisik memerlukan limit switch docking asli, bukan jumper simulasi"
#endif

#if PRS_ENABLE_ACTUATORS && !defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG)
#error "GPIO20/21 PRS membutuhkan konsol USB Serial JTAG dan UART0 nonaktif"
#endif

typedef enum {
    CMD_NONE     = 0x0,
    CMD_MAIN1    = 0x1,
    CMD_MAIN2    = 0x2,
    CMD_OPT1     = 0x3,
    CMD_OPT2     = 0x4,
    CMD_SW_DRONE = 0x5,
    CMD_SW_CAM   = 0x6
} command_t;

typedef enum {
    LANE_GREEN = 0,
    LANE_RED   = 1,
    LANE_NONE  = 2
} lane_t;

typedef enum {
    PULL_IDLE = 0,
    PULL_SERVO_SETTLING,
    PULL_MOTOR_ON
} pull_stage_t;

typedef struct {
    pull_stage_t stage;
    lane_t       lane;
    int          stock_slot;
    int          mag_side;
    uint32_t     stage_since_ms;
} pull_state_t;

static lora_t *s_radio;
static QueueHandle_t s_cmd_q;
static TaskHandle_t s_mech_task;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static bool s_stock_used[TOTAL_SLOT];
static bool s_mag_side_used[DOCK_SIDES];
static bool s_is_docked;
static uint16_t s_motor_mask;
static bool s_recovery_required;

static const uint8_t s_motor_bit[TOTAL_SLOT] = {
    1, 6, 2, 7, 3, 5, 4, 0, 8, 9, 10, 14
};

static uint16_t motor_bit_mask(int index)
{
    if (index < 0 || index >= TOTAL_SLOT) return 0;
    return (uint16_t)(1U << s_motor_bit[index]);
}

static lane_t s_current_lane = LANE_NONE;
static uint32_t s_lane_changed_ms;
static pull_state_t s_pull = {
    .stage = PULL_IDLE,
    .lane = LANE_NONE,
    .stock_slot = -1,
    .mag_side = -1
};

static uint8_t s_active_id;
static uint8_t s_last_seq;
static bool s_seq_seen;
static uint8_t s_event_target;
static uint8_t s_event_toggle;
static uint8_t s_pull_target;
static uint32_t s_last_main_ms;
static bool s_main_seen;
static bool s_manual_running;
static bool s_manual_motor_on;
static int s_manual_motor;
static uint32_t s_manual_since;
static uint32_t s_manual_tests;

typedef enum { MOTOR_RUNNING = 0, MOTOR_NORMAL_STOP, MOTOR_BACKUP_STOP } motor_stop_t;
static esp_timer_handle_t s_motor_normal;
static esp_timer_handle_t s_motor_watchdog;
static portMUX_TYPE s_timer_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_motor_timer_armed;
static int64_t s_normal_deadline_us;
static int64_t s_backup_deadline_us;
static motor_stop_t s_motor_stop_reason;
static uint32_t s_rx_main;
static uint32_t s_tx_count;
static uint32_t s_tx_failed;
static uint32_t s_tx_error_logged_ms;
static bool s_tx_error_active;
static bool s_tx_error_notified;
static bool s_tx_status_pending;
static uint8_t s_event_pending;
static bool s_dock_synced;
static uint8_t s_drone_slots[DOCK_SIDES];
static uint8_t s_remote_drone_id;
static uint32_t s_sync_count;
static uint32_t s_last_drone_ms;
static bool s_drone_seen;

static uint32_t servo_us_to_duty(uint16_t us)
{
    return (uint32_t)(((uint64_t)us * ((1UL << SERVO_PWM_BITS) - 1) + 10000) / 20000);
}

static esp_err_t set_lane(lane_t lane)
{
    if (lane == s_current_lane) return ESP_OK;
    if (lane != LANE_GREEN && lane != LANE_RED) return ESP_ERR_INVALID_ARG;
    const uint16_t us = (lane == LANE_GREEN) ? SERVO_US_GREEN : SERVO_US_RED;
    esp_err_t err = !PRS_PHYSICAL_ENABLED ? ESP_OK : analogWrite(PIN_SERVO, servo_us_to_duty(us));
    if (err == ESP_OK) {
        portENTER_CRITICAL(&s_mux);
        s_current_lane = lane;
        s_lane_changed_ms = millis();
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGD(TAG, "Jalur servo: %s", lane == LANE_GREEN ? "HIJAU" : "MERAH");
    } else {
        ESP_LOGE(TAG, "Gagal mengatur servo jalur: %s", esp_err_to_name(err));
    }
    return err;
}

static void sr_write(uint16_t value)
{
    digitalWrite(PIN_SR_LATCH, LOW);
    shiftOut(PIN_SR_DATA, PIN_SR_CLK, MSBFIRST, (uint8_t)(value >> 8));
    shiftOut(PIN_SR_DATA, PIN_SR_CLK, MSBFIRST, (uint8_t)(value & 0xFF));
    digitalWrite(PIN_SR_LATCH, HIGH);
}

static motor_stop_t motor_stop_reason(void)
{
    portENTER_CRITICAL(&s_timer_mux);
    motor_stop_t reason = s_motor_stop_reason;
    portEXIT_CRITICAL(&s_timer_mux);
    return reason;
}

static void motor_timer_expired(motor_stop_t reason)
{
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_timer_mux);
    int64_t deadline = reason == MOTOR_NORMAL_STOP ? s_normal_deadline_us : s_backup_deadline_us;
    if (s_motor_timer_armed && now >= deadline && s_motor_stop_reason == MOTOR_RUNNING) {
        gpio_set_level((gpio_num_t)PIN_EN_MOTOR, 0);
        s_motor_stop_reason = now >= s_backup_deadline_us ? MOTOR_BACKUP_STOP : reason;
        s_motor_timer_armed = false;
    }
    portEXIT_CRITICAL(&s_timer_mux);
}

static void motor_normal_callback(void *arg)
{
    (void)arg;
    motor_timer_expired(MOTOR_NORMAL_STOP);
}

static void motor_watchdog_callback(void *arg)
{
    (void)arg;
    motor_timer_expired(MOTOR_BACKUP_STOP);
}

static void motor_timers_cancel(void)
{
    portENTER_CRITICAL(&s_timer_mux);
    gpio_set_level((gpio_num_t)PIN_EN_MOTOR, 0);
    s_motor_timer_armed = false;
    s_motor_stop_reason = MOTOR_RUNNING;
    portEXIT_CRITICAL(&s_timer_mux);
    if (s_motor_normal) (void)esp_timer_stop(s_motor_normal);
    if (s_motor_watchdog) (void)esp_timer_stop(s_motor_watchdog);
}

static bool motor_timers_start(void)
{
    motor_timers_cancel();
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_timer_mux);
    s_normal_deadline_us = now + (int64_t)PULL_MS * 1000;
    s_backup_deadline_us = now + (int64_t)PRS_BACKUP_MS * 1000;
    s_motor_timer_armed = true;
    portEXIT_CRITICAL(&s_timer_mux);
    esp_err_t err = esp_timer_start_once(s_motor_watchdog, (uint64_t)PRS_BACKUP_MS * 1000);
    if (err == ESP_OK) err = esp_timer_start_once(s_motor_normal, (uint64_t)PULL_MS * 1000);
    if (err != ESP_OK) {
        motor_timers_cancel();
        ESP_LOGE(TAG, "Motor tidak dijalankan: timer gagal (%s)", esp_err_to_name(err));
        return false;
    }
    portENTER_CRITICAL(&s_timer_mux);
    bool ready = s_motor_timer_armed && s_motor_stop_reason == MOTOR_RUNNING;
    if (ready && PRS_PHYSICAL_ENABLED) gpio_set_level((gpio_num_t)PIN_EN_MOTOR, 1);
    portEXIT_CRITICAL(&s_timer_mux);
    if (!ready) motor_timers_cancel();
    return ready;
}

static bool dock_input_active(void)
{
    return digitalRead(PIN_SW_DOCK) == DOCK_ACTIVE_LEVEL;
}

static bool motor_set(int index, bool on)
{
    if (index < 0 || index >= TOTAL_SLOT) return false;
    if (!on) {
        motor_timers_cancel();
        s_motor_mask = 0;
        if (PRS_PHYSICAL_ENABLED) sr_write(0);
        return true;
    }
    motor_timers_cancel();
    s_motor_mask = motor_bit_mask(index);
    if (PRS_PHYSICAL_ENABLED) {
        bool docked_debounced;
        portENTER_CRITICAL(&s_mux);
        docked_debounced = s_is_docked;
        portEXIT_CRITICAL(&s_mux);
        if (s_manual_running) {
            if (!PRS_MANUAL_BENCH_MODE || docked_debounced || dock_input_active()) {
                s_motor_mask = 0;
                sr_write(0);
                return false;
            }
        } else if (!docked_debounced) {
            s_motor_mask = 0;
            sr_write(0);
            return false;
        }
        sr_write(s_motor_mask);
    }
    if (!motor_timers_start()) {
        s_motor_mask = 0;
        if (PRS_PHYSICAL_ENABLED) sr_write(0);
        return false;
    }
    ESP_LOGI(TAG, "MOTOR %d: %s ON, target=%llu ms, pengaman=%llu ms",
             index + 1, PRS_PHYSICAL_ENABLED ? "FISIK" : "VIRTUAL",
             (unsigned long long)PULL_MS, (unsigned long long)PRS_BACKUP_MS);
    return true;
}

static void motors_off(void)
{
    motor_timers_cancel();
    s_motor_mask = 0;
    sr_write(0);
}

static void reset_pull_state(void)
{
    portENTER_CRITICAL(&s_mux);
    s_pull.stage = PULL_IDLE;
    s_pull.lane = LANE_NONE;
    s_pull.stock_slot = -1;
    s_pull.mag_side = -1;
    portEXIT_CRITICAL(&s_mux);
}

static void abort_pull(void)
{
    pull_stage_t prev_stage;
    portENTER_CRITICAL(&s_mux);
    prev_stage = s_pull.stage;
    portEXIT_CRITICAL(&s_mux);
    if (prev_stage == PULL_IDLE) return;

    bool posisi_tidak_pasti = PRS_PHYSICAL_ENABLED && prev_stage == PULL_MOTOR_ON;
    motors_off();
    reset_pull_state();
    if (posisi_tidak_pasti) {
        portENTER_CRITICAL(&s_mux);
        s_recovery_required = true;
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGW(TAG, "PICK TERKUNCI: posisi carrier tidak pasti; periksa magazine, siapkan stok dan rekonsiliasi sistem");
    }
    ESP_LOGD(TAG, "Pengambilan dihentikan, motor dimatikan");
}

static void send_status(void)
{
    uint8_t red = 0, green = 0, landed = 0, event = 0, target = 0, toggle = 0;
    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < DOCK_SIDES; i++) {
        if (!s_stock_used[2 * i])     green++;
        if (!s_stock_used[2 * i + 1]) red++;
    }
    landed = s_is_docked ? 1 : 0;
    target = s_active_id;
    event = s_event_target == target ? s_event_pending : 0;
    toggle = s_event_toggle;
    portEXIT_CRITICAL(&s_mux);

    const uint8_t pkt[PKT_LEN] = {
        s_node_id,
        (uint8_t)((red << 4) | green),
        (uint8_t)((toggle << 7) | (target << 5) | (landed << 4) | event)
    };
    esp_err_t err = lora_send(s_radio, pkt, PKT_LEN, 0);
    if (err == ESP_OK) {
        s_tx_count++;
        if (s_tx_error_active && s_tx_error_notified) {
            ESP_LOGI(TAG, "TX Pantry pulih, total gagal=%lu", (unsigned long)s_tx_failed);
            s_tx_error_notified = false;
        }
        s_tx_error_active = false;
    } else {
        s_tx_failed++;
        uint32_t now_ms = millis();
        if (s_tx_failed == 1 || (uint32_t)(now_ms - s_tx_error_logged_ms) >= TX_ERROR_LOG_MS) {
            ESP_LOGE(TAG, "TX Pantry gagal (%s), total=%lu",
                     esp_err_to_name(err), (unsigned long)s_tx_failed);
            s_tx_error_logged_ms = now_ms;
            s_tx_error_notified = true;
        }
        s_tx_error_active = true;
    }
}

typedef struct { uint8_t cmd, target; uint32_t received_ms; } pick_cmd_t;

static void handle_main_command(uint8_t cmd, uint8_t target, uint8_t seq)
{
    if (cmd == CMD_NONE) {
        if (!s_seq_seen || (uint8_t)(seq - s_last_seq) < 128) {
            s_seq_seen = true;
            s_last_seq = seq;
        }
        return;
    }
    if (!s_seq_seen) {
        ESP_LOGD(TAG, "Perintah Main diabaikan: menunggu sinkronisasi seq (CMD_NONE)");
        return;
    }
    uint8_t delta = (uint8_t)(seq - s_last_seq);
    if (delta == 0 || delta >= 128) return;
    s_last_seq = seq;
    if (cmd != CMD_MAIN1 && cmd != CMD_MAIN2) return;
    pick_cmd_t item = {cmd, target, millis()};
    if (xQueueSend(s_cmd_q, &item, 0) != pdTRUE) ESP_LOGW(TAG, "Antrean pick penuh");
}

static void on_rx(lora_t *radio, const lora_packet_t *p, void *ctx)
{
    (void)radio;
    (void)ctx;
    if (!p->crc_ok || p->len != PKT_LEN) return;

    if (p->data[0] == NODE_MAIN) {
        uint8_t target = p->data[1] & 0x0F;
        uint8_t cmd = p->data[1] >> 4;
        if (target < 1 || target > 3 || cmd > CMD_SW_CAM) return;

        portENTER_CRITICAL(&s_mux);
        if (s_active_id != target) {
            s_active_id = target;
            s_dock_synced = false;
            s_drone_seen = false;
            s_last_drone_ms = 0;
        }
        s_main_seen = true;
        s_last_main_ms = millis();
        s_rx_main++;
        s_tx_status_pending = true;
        portEXIT_CRITICAL(&s_mux);

        handle_main_command(cmd, target, p->data[2]);
        if (s_mech_task) xTaskNotifyGive(s_mech_task);
        return;
    }

    if (p->data[0] != NODE_DRONE) return;
    uint8_t drone_id = (uint8_t)((p->data[1] >> 4) & 3u);
    bool ack_valid = (p->data[1] & 0x80u) != 0;
    uint8_t ack_toggle = (p->data[1] >> 6) & 1u;
    if (drone_id < 1 || drone_id > 3) return;
    uint16_t slots = (uint16_t)(((p->data[1] & 0x0Fu) << 8) | p->data[2]);
    uint8_t remote[DOCK_SIDES];
    for (int i = 0; i < DOCK_SIDES; ++i) {
        remote[i] = (uint8_t)((slots >> (10 - i * 2)) & 0x03u);
        if (remote[i] > 2) return;
    }

    uint8_t ack = 0;
    uint8_t stale_event = 0;
    uint8_t stale_target = 0;
    bool stok_habis = false;
    portENTER_CRITICAL(&s_mux);
    if (drone_id != s_active_id) {
        portEXIT_CRITICAL(&s_mux);
        return;
    }
    s_remote_drone_id = drone_id;
    s_drone_seen = true;
    s_last_drone_ms = millis();
    for (int i = 0; i < DOCK_SIDES; ++i) s_drone_slots[i] = remote[i];
    s_dock_synced = s_is_docked;

    if (s_event_pending != 0 && s_event_target != drone_id && s_is_docked && s_pull.stage == PULL_IDLE) {
        stale_event = s_event_pending;
        stale_target = s_event_target;
        s_event_pending = 0;
    }

    if (s_event_pending != 0 && s_event_target == drone_id) {
        uint8_t event = s_event_pending;
        int index = (event - 1) % DOCK_SIDES;
        uint8_t color = event <= DOCK_SIDES ? 2 : 1;
        if (ack_valid && ack_toggle == s_event_toggle && remote[index] == color) {
            ack = event;
            s_event_pending = 0;
            s_sync_count++;
            stok_habis = true;
            for (int i = 0; i < TOTAL_SLOT; i++) {
                if (!s_stock_used[i]) {
                    stok_habis = false;
                    break;
                }
            }
        }
    }
    if (s_is_docked && s_pull.stage == PULL_IDLE && s_event_pending == 0) {
        for (int i = 0; i < DOCK_SIDES; ++i) {
            s_mag_side_used[i] = remote[i] != 0;
        }
    }
    portEXIT_CRITICAL(&s_mux);

    if (stale_event) {
        ESP_LOGW(TAG, "Event tertunda (%u) Drone %u dibersihkan: Drone %u aktif di dock",
                 (unsigned)stale_event, (unsigned)stale_target, (unsigned)drone_id);
    }
    if (ack) {
        ESP_LOGI(TAG, "SINKRON OK: Drone slot %u=%s",
                 (unsigned)((ack - 1) % DOCK_SIDES + 1), ack <= DOCK_SIDES ? "HIJAU" : "MERAH");
        if (stok_habis) {
            ESP_LOGW(TAG, "SEMUA STOK HABIS: lepas Drone, kembalikan carrier dan isi ulang 12 payload");
            ESP_LOGW(TAG, "Stok habis: isi ulang dan rekonsiliasi saat seluruh sistem dihentikan");
        }
    }
}

static void start_pull(lane_t lane, uint32_t now, uint8_t target)
{
    bool docked, recovery, dock_synced, drone_seen;
    uint32_t last_drone_ms;
    uint8_t event_pending;
    pull_stage_t stage;

    portENTER_CRITICAL(&s_mux);
    docked = s_is_docked;
    recovery = s_recovery_required;
    dock_synced = s_dock_synced;
    drone_seen = s_drone_seen;
    last_drone_ms = s_last_drone_ms;
    event_pending = s_event_pending;
    stage = s_pull.stage;
    portEXIT_CRITICAL(&s_mux);

    if (!docked) return;
    if (PRS_MANUAL_BENCH_MODE || s_manual_running) {
        ESP_LOGW(TAG, "Pick ditolak: mode uji manual");
        return;
    }
    if (recovery) {
        ESP_LOGW(TAG, "Picking ditolak: perlu rekonsiliasi carrier dan magazine");
        return;
    }
    if (!dock_synced || !drone_seen ||
        (uint32_t)(now - last_drone_ms) > DRONE_FRESH_MS) {
        ESP_LOGW(TAG, "Picking ditolak: status slot Drone belum sinkron atau kedaluwarsa");
        return;
    }
    if (event_pending != 0) {
        ESP_LOGW(TAG, "Picking ditolak: menunggu konfirmasi slot sebelumnya dari Drone");
        return;
    }
    if (stage != PULL_IDLE) {
        ESP_LOGW(TAG, "Picking ditolak: proses sebelumnya masih berlangsung");
        return;
    }

    int stock_slot = -1, side = -1;
    portENTER_CRITICAL(&s_mux);
    if (target != s_active_id || target != s_remote_drone_id || !s_dock_synced) {
        portEXIT_CRITICAL(&s_mux);
        return;
    }
    for (int i = 0; i < DOCK_SIDES; ++i) {
        int physical_stock = 2 * i + (int)lane;
        if (!s_mag_side_used[i] && s_drone_slots[i] == 0 &&
            !s_stock_used[physical_stock]) {
            side = i;
            stock_slot = physical_stock;
            break;
        }
    }
    portEXIT_CRITICAL(&s_mux);
    if (side < 0 || stock_slot < 0) {
        ESP_LOGW(TAG, "Picking %s ditolak: magazine penuh atau stok tidak tersedia",
                 lane == LANE_GREEN ? "HIJAU" : "MERAH");
        return;
    }

    bool servo_moves = s_current_lane != lane;
    if (set_lane(lane) != ESP_OK) return;

    uint32_t lane_changed_ms;
    portENTER_CRITICAL(&s_mux);
    lane_changed_ms = s_lane_changed_ms;
    portEXIT_CRITICAL(&s_mux);
    if (PRS_PHYSICAL_ENABLED && (uint32_t)(millis() - lane_changed_ms) < SERVO_DELAY_MS) {
        servo_moves = true;
    }

    portENTER_CRITICAL(&s_mux);
    s_pull_target = target;
    s_pull.lane = lane;
    s_pull.stock_slot = stock_slot;
    s_pull.mag_side = side;
    s_pull.stage_since_ms = servo_moves ? now : (uint32_t)(now - SERVO_DELAY_MS);
    s_pull.stage = PULL_SERVO_SETTLING;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "PICK %s (%s): stok %u -> Drone slot %u, lane %s",
             lane == LANE_GREEN ? "HIJAU" : "MERAH",
             PRS_PHYSICAL_ENABLED ? "FISIK" : "VIRTUAL",
             (unsigned)(stock_slot + 1), (unsigned)(side + 1),
             servo_moves ? "BERPINDAH" : "TETAP");
}

static bool pull_valid(void)
{
    bool valid;
    uint32_t now = millis();
    portENTER_CRITICAL(&s_mux);
    int slot = s_pull.stock_slot, side = s_pull.mag_side;
    valid = s_is_docked && s_dock_synced && !s_recovery_required &&
            s_active_id == s_pull_target && s_remote_drone_id == s_pull_target &&
            s_drone_seen && (uint32_t)(now - s_last_drone_ms) <= PULL_TELEMETRY_TIMEOUT_MS &&
            s_main_seen && (uint32_t)(now - s_last_main_ms) <= PULL_TELEMETRY_TIMEOUT_MS &&
            !s_event_pending && slot >= 0 && slot < TOTAL_SLOT && side >= 0 && side < DOCK_SIDES &&
            !s_stock_used[slot] && !s_mag_side_used[side] && s_drone_slots[side] == 0 &&
            s_current_lane == s_pull.lane;
    portEXIT_CRITICAL(&s_mux);
    return valid;
}

static void service_pull(uint32_t now)
{
    pull_state_t pull_snap;
    portENTER_CRITICAL(&s_mux);
    pull_snap = s_pull;
    portEXIT_CRITICAL(&s_mux);

    if (pull_snap.stage == PULL_IDLE) return;

    if (!pull_valid()) {
        abort_pull();
        ESP_LOGW(TAG, "PICK DIBATALKAN: docking, target, stok atau telemetri berubah");
        return;
    }
    if (motor_stop_reason() == MOTOR_BACKUP_STOP) {
        abort_pull();
        ESP_LOGE(TAG, "Motor dihentikan oleh timer pengaman");
        return;
    }
    if (pull_snap.stage == PULL_SERVO_SETTLING &&
        (uint32_t)(now - pull_snap.stage_since_ms) >= SERVO_DELAY_MS) {
        if (!pull_valid() || !motor_set(pull_snap.stock_slot, true)) {
            motors_off();
            reset_pull_state();
            ESP_LOGE(TAG, "Picking dibatalkan: motor gagal diaktifkan");
            return;
        }
        portENTER_CRITICAL(&s_mux);
        s_pull.stage = PULL_MOTOR_ON;
        s_pull.stage_since_ms = millis();
        portEXIT_CRITICAL(&s_mux);
        return;
    }
    if (pull_snap.stage == PULL_MOTOR_ON &&
        motor_stop_reason() == MOTOR_NORMAL_STOP) {
        int slot = pull_snap.stock_slot;
        int side = pull_snap.mag_side;
        motor_set(slot, false);
        ESP_LOGI(TAG, "MOTOR %d: %s OFF OTOMATIS, timer selesai; tanpa sensor posisi",
                 slot + 1, PRS_PHYSICAL_ENABLED ? "FISIK" : "VIRTUAL");
        portENTER_CRITICAL(&s_mux);
        s_stock_used[slot] = true;
        s_mag_side_used[side] = true;
        s_event_target = s_pull_target;
        s_event_toggle ^= 1u;
        s_event_pending = (uint8_t)(side + 1 + (pull_snap.lane == LANE_RED ? DOCK_SIDES : 0));
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGI(TAG, "PICK SELESAI: stok %d -> slot %d; menunggu konfirmasi Drone",
                 slot + 1, side + 1);
        reset_pull_state();
    }
}

static void service_dock(uint32_t now)
{
    static bool last_raw;
    static bool initialized;
    static uint32_t raw_since;

    bool raw = dock_input_active();
    if (!initialized) {
        initialized = true;
        last_raw = raw;
        raw_since = now;
    }
    if (raw != last_raw) {
        last_raw = raw;
        raw_since = now;
    }
    if ((uint32_t)(now - raw_since) < DOCK_DEBOUNCE_MS) return;

    bool prev_docked;
    pull_stage_t prev_stage;
    portENTER_CRITICAL(&s_mux);
    prev_docked = s_is_docked;
    prev_stage = s_pull.stage;
    if (raw != s_is_docked) {
        s_is_docked = raw;
        if (raw) {
            memset(s_mag_side_used, 0, sizeof(s_mag_side_used));
            s_dock_synced = false;
        } else {
            s_dock_synced = false;
        }
    }
    portEXIT_CRITICAL(&s_mux);
    if (raw == prev_docked) return;

    if (raw) {
#if DOCK_SIMULATION_JUMPER
        ESP_LOGI(TAG, "DOCK: MENDARAT (jumper GPIO%d terpasang)", PIN_SW_DOCK);
#else
        ESP_LOGI(TAG, "DOCK: MENDARAT (limit switch aktif)");
#endif
    } else {
        bool sedang_mengambil = prev_stage != PULL_IDLE;
        abort_pull();
        xQueueReset(s_cmd_q);
        if (sedang_mengambil) {
            ESP_LOGW(TAG, "PICK DIBATALKAN: drone meninggalkan dock");
        }
#if DOCK_SIMULATION_JUMPER
        ESP_LOGI(TAG, "DOCK: LEPAS (jumper GPIO%d dilepas)", PIN_SW_DOCK);
#else
        ESP_LOGI(TAG, "DOCK: LEPAS (limit switch tidak aktif)");
#endif
    }
}

#if ENABLE_MANUAL_BUTTON
static void stop_manual_test(void)
{
    motors_off();
    s_manual_running = false;
    s_manual_motor_on = false;
    ESP_LOGI(TAG, "UJI MANUAL STOP: stok dan magazine tidak berubah");
}

static void service_manual_test(uint32_t now)
{
    if (!s_manual_running) return;
    bool docked;
    portENTER_CRITICAL(&s_mux);
    docked = s_is_docked;
    portEXIT_CRITICAL(&s_mux);

    if (docked || dock_input_active() || motor_stop_reason() == MOTOR_BACKUP_STOP) {
        if (motor_stop_reason() == MOTOR_BACKUP_STOP) ESP_LOGE(TAG, "UJI MANUAL: timer pengaman aktif");
        stop_manual_test();
        return;
    }
    if (!PRS_PHYSICAL_ENABLED) {
        if (motor_stop_reason() != MOTOR_NORMAL_STOP) return;
        stop_manual_test();
        ESP_LOGI(TAG, "UJI VIRTUAL: seluruh 12 jalur selesai bersama");
        return;
    }
    if (!s_manual_motor_on) {
        if ((uint32_t)(now - s_manual_since) < SERVO_DELAY_MS) return;
        if (!motor_set(s_manual_motor, true)) { stop_manual_test(); return; }
        s_manual_motor_on = true;
        s_manual_since = millis();
        return;
    }
    if (motor_stop_reason() != MOTOR_NORMAL_STOP) return;
    motors_off();
    ESP_LOGI(TAG, "UJI MOTOR %d selesai (timer, tanpa feedback posisi)", s_manual_motor + 1);
    s_manual_motor_on = false;
    if (++s_manual_motor >= TOTAL_SLOT) { stop_manual_test(); return; }
    if (set_lane((lane_t)(s_manual_motor % 2)) != ESP_OK) { stop_manual_test(); return; }
    s_manual_since = millis();
}

static void service_manual_button(uint32_t now)
{
    static bool raw_last, stable_down, initialized, long_done;
    static uint32_t raw_since, press_since;
    bool raw_down = digitalRead(PIN_BTN_MANUAL) == LOW;
    if (!initialized) {
        initialized = true;
        raw_last = stable_down = raw_down;
        long_done = raw_down;
        raw_since = now;
    }
    if (raw_down != raw_last) { raw_last = raw_down; raw_since = now; }
    if ((uint32_t)(now - raw_since) < BUTTON_DEBOUNCE_MS) return;

    bool docked, recovery;
    uint8_t event_pending;
    pull_stage_t stage;
    portENTER_CRITICAL(&s_mux);
    docked = s_is_docked;
    recovery = s_recovery_required;
    event_pending = s_event_pending;
    stage = s_pull.stage;
    portEXIT_CRITICAL(&s_mux);

    if (raw_down != stable_down) {
        stable_down = raw_down;
        if (raw_down) {
            press_since = now;
            long_done = false;
            if (s_manual_running) { stop_manual_test(); long_done = true; }
        } else if (!long_done && !s_manual_running && !docked &&
                   !dock_input_active() && stage == PULL_IDLE && !event_pending) {
            (void)set_lane(s_current_lane == LANE_GREEN ? LANE_RED : LANE_GREEN);
        }
    }
    if (!stable_down || long_done || (uint32_t)(now - press_since) < BUTTON_HOLD_MS) return;
    long_done = true;
    if (docked || dock_input_active() || stage != PULL_IDLE || event_pending || recovery) {
        ESP_LOGW(TAG, "UJI MANUAL ditolak: dock, transaksi atau rekonsiliasi belum aman");
        return;
    }
    if (PRS_PHYSICAL_ENABLED) {
        if (!PRS_MANUAL_BENCH_MODE || set_lane(LANE_GREEN) != ESP_OK) return;
        s_manual_running = true;
        s_manual_motor_on = false;
        s_manual_motor = 0;
        s_manual_since = millis();
        s_manual_tests++;
        ESP_LOGI(TAG, "UJI MEJA: 12 motor bergantian, tanpa Drone dan tanpa event picking");
        return;
    }
    s_motor_mask = 0;
    for (int i = 0; i < TOTAL_SLOT; i++) s_motor_mask |= motor_bit_mask(i);
    if (!motor_timers_start()) { s_motor_mask = 0; return; }
    s_manual_running = true;
    s_manual_since = now;
    s_manual_tests++;
    ESP_LOGI(TAG, "UJI VIRTUAL 12 MOTOR: mask=0x%04X, tanpa perubahan stok atau event Drone", (unsigned)s_motor_mask);
}
#endif

static void mechanism_task(void *arg)
{
    (void)arg;
    uint32_t last_report = millis();
    for (;;) {
        bool tx_due = false;
        portENTER_CRITICAL(&s_mux);
        if (s_tx_status_pending) {
            s_tx_status_pending = false;
            tx_due = true;
        }
        portEXIT_CRITICAL(&s_mux);
        if (tx_due) send_status();

        uint32_t now = millis();
        service_dock(now);
#if ENABLE_MANUAL_BUTTON
        service_manual_button(now);
        service_manual_test(now);
#endif
        bool docked_now;
        pull_stage_t stage_now;
        portENTER_CRITICAL(&s_mux);
        docked_now = s_is_docked;
        stage_now = s_pull.stage;
        portEXIT_CRITICAL(&s_mux);
        if (!docked_now && stage_now != PULL_IDLE) abort_pull();

        pick_cmd_t cmd;
        while (xQueueReceive(s_cmd_q, &cmd, 0) == pdTRUE) {
            uint8_t active_id;
            portENTER_CRITICAL(&s_mux);
            active_id = s_active_id;
            portEXIT_CRITICAL(&s_mux);
            uint32_t cmd_now = millis();
            if (cmd.target != active_id || (uint32_t)(cmd_now - cmd.received_ms) > DRONE_FRESH_MS) continue;
            if (cmd.cmd == CMD_MAIN1) start_pull(LANE_GREEN, cmd_now, cmd.target);
            else if (cmd.cmd == CMD_MAIN2) start_pull(LANE_RED, cmd_now, cmd.target);
        }
        service_pull(millis());

        if ((uint32_t)(now - last_report) >= STATUS_LOG_MS) {
            last_report = now;
            uint8_t red = 0, green = 0;
            char slots[DOCK_SIDES + 1];
            uint8_t pending, active_id;
            uint32_t synced, reset_count, rx_main;
            bool docked, recovery;
            pull_stage_t pull_stage;

            portENTER_CRITICAL(&s_mux);
            for (int i = 0; i < DOCK_SIDES; ++i) {
                if (!s_stock_used[i * 2]) green++;
                if (!s_stock_used[i * 2 + 1]) red++;
                slots[i] = s_drone_slots[i] == 1 ? 'R' : s_drone_slots[i] == 2 ? 'G' : '-';
            }
            slots[DOCK_SIDES] = '\0';
            pending = s_event_pending;
            active_id = s_remote_drone_id;
            synced = s_sync_count;
            reset_count = s_manual_tests;
            rx_main = s_rx_main;
            docked = s_is_docked;
            recovery = s_recovery_required;
            pull_stage = s_pull.stage;
            portEXIT_CRITICAL(&s_mux);

            ESP_LOGI(TAG, "RING: dock=%s stok=R%u/G%u slot=%s sinkron=%lu uji=%lu siap=%s event=%u RX1=%lu TX2=%lu gagal=%lu drone=%u",
                     docked ? "YA" : "TIDAK", (unsigned)red, (unsigned)green,
                     slots, (unsigned long)synced, (unsigned long)reset_count,
                     recovery ? "PERIKSA CARRIER" :
                     !red && !green ? "STOK HABIS" :
                     pending ? "TUNGGU DRONE" :
                     s_manual_running ? "UJI MANUAL" :
                     pull_stage != PULL_IDLE ? "MENARIK" :
                     !docked ? "TUNGGU DOCK" : "YA", (unsigned)pending,
                     (unsigned long)rx_main, (unsigned long)s_tx_count,
                     (unsigned long)s_tx_failed, (unsigned)active_id);
        }
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(TASK_POLL_MS));
    }
}

static esp_err_t init_pins(void)
{
    ESP_RETURN_ON_ERROR(gpio_set_level((gpio_num_t)PIN_EN_MOTOR, 0), TAG, "Gagal menyiapkan enable LOW");
    ESP_RETURN_ON_ERROR(pinMode(PIN_EN_MOTOR, OUTPUT), TAG, "Gagal inisialisasi enable motor");
    digitalWrite(PIN_EN_MOTOR, LOW);
    esp_timer_create_args_t normal_cfg = {
        .callback = motor_normal_callback,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "prs_n20_normal"
    };
    ESP_RETURN_ON_ERROR(esp_timer_create(&normal_cfg, &s_motor_normal), TAG,
                        "Gagal membuat timer normal motor");
    esp_timer_create_args_t watchdog_cfg = {
        .dispatch_method = ESP_TIMER_TASK,
        .callback = motor_watchdog_callback,
        .arg = NULL,
        .name = "prs_n20_stop"
    };
    ESP_RETURN_ON_ERROR(esp_timer_create(&watchdog_cfg, &s_motor_watchdog), TAG,
                        "Gagal membuat timer pengaman motor");
    ESP_RETURN_ON_ERROR(pinMode(PIN_SW_DOCK, INPUT_PULLUP), TAG, "Gagal inisialisasi input dock");
#if DOCK_SIMULATION_JUMPER
    ESP_LOGI(TAG, "Sensor dock: jumper GPIO%d, terpasang=MENDARAT", PIN_SW_DOCK);
#else
    ESP_LOGI(TAG, "Sensor dock: limit switch GPIO%d", PIN_SW_DOCK);
#endif
#if ENABLE_MANUAL_BUTTON
    ESP_RETURN_ON_ERROR(pinMode(PIN_BTN_MANUAL, INPUT_PULLUP), TAG, "Gagal inisialisasi tombol manual");
#endif
    ESP_RETURN_ON_ERROR(pinMode(PIN_SR_DATA, OUTPUT), TAG, "Gagal inisialisasi data register geser");
    ESP_RETURN_ON_ERROR(pinMode(PIN_SR_CLK, OUTPUT), TAG, "Gagal inisialisasi clock register geser");
    ESP_RETURN_ON_ERROR(pinMode(PIN_SR_LATCH, OUTPUT), TAG, "Gagal inisialisasi latch register geser");
    digitalWrite(PIN_EN_MOTOR, LOW);
    digitalWrite(PIN_SR_CLK, LOW);
    digitalWrite(PIN_SR_DATA, LOW);
    motors_off();

    if (PRS_PHYSICAL_ENABLED) {
        ESP_RETURN_ON_ERROR(analogWriteFrequency(SERVO_PWM_HZ), TAG, "Gagal mengatur frekuensi PWM servo");
        ESP_RETURN_ON_ERROR(analogWriteResolution(SERVO_PWM_BITS), TAG, "Gagal mengatur resolusi PWM servo");
    }
    return set_lane(LANE_GREEN);
}

static esp_err_t radio_init(void)
{
    lora_config_t cfg = LORA_CONFIG_DEFAULT(PIN_LORA_MOSI, PIN_LORA_MISO, PIN_LORA_SCK,
                                            PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
    cfg.frequency_hz = LORA_FREQ_HZ;
    cfg.sf = LORA_SF6;
    cfg.bw = LORA_BW_500K;
    cfg.cr = LORA_CR_4_5;
    cfg.preamble_len = 6;
    cfg.crc = true;
    cfg.header_mode = LORA_HEADER_IMPLICIT;
    cfg.implicit_payload_len = PKT_LEN;
    cfg.ldro = LORA_LDRO_OFF;
    cfg.tx_power_mw = LORA_TX_POWER_MW;

    return lora_begin(&cfg, &s_radio);
}

void app_main(void)
{
    ESP_ERROR_CHECK(init_pins());
    s_cmd_q = xQueueCreate(4, sizeof(pick_cmd_t));
    configASSERT(s_cmd_q);

    BaseType_t ok = xTaskCreate(mechanism_task, "pantry_mechanism", 4096, NULL, 5, &s_mech_task);
    configASSERT(ok == pdPASS);

    ESP_ERROR_CHECK(radio_init());
    ESP_ERROR_CHECK(lora_start_receive(s_radio, on_rx, NULL));

    ESP_LOGI(TAG, "SIAP: Pantry Node %u, ring 1->2->5->1, motor=%s, N20=%u mm",
             (unsigned)s_node_id, PRS_PHYSICAL_ENABLED ? "FISIK" : "VIRTUAL",
             (unsigned)PRS_N20_TRAVEL_MM);
    ESP_LOGI(TAG, "PCB: 2x74HC595, 3xL293D, 12 motor; mapping U3/U4 sesuai skematik");
    ESP_LOGW(TAG, "N20: asumsi %u RPM, puli %u mm, target %llu ms, pengaman %llu ms; wajib kalibrasi semua jalur",
             (unsigned)PRS_N20_ASSUMED_OUTPUT_RPM,
             (unsigned)PRS_N20_ASSUMED_PULLEY_DIAMETER_MM,
             (unsigned long long)PRS_N20_TRAVEL_TIME_MS,
             (unsigned long long)(PRS_N20_TRAVEL_TIME_MS + PRS_MOTOR_STOP_MARGIN_MS));
}