// stm32_link.c：与 STM32 的串口协议：发送、解析、ACK 重发、心跳
//
// ACK 用二值信号量等（不是每 5ms 轮询一次）：STM32 回一行 "OK\n" 就 give 一次，
// 等的一方立刻醒。重发交给 esp_timer 的一次性定时器，不再依赖接收任务被调度。

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "app_config.h"
#include "arm_bus.h"
#include "arm_state.h"
#include "stm32_link.h"

static const char *TAG = "arm";

static SemaphoreHandle_t s_tx_lock = NULL;
static SemaphoreHandle_t s_ack_sem = NULL; /* 每收到一行 OK/ERR 就 give 一次 */
static SemaphoreHandle_t s_fw_lock = NULL; /* 保护 s_stm32_fw 的 strncpy */
static esp_timer_handle_t s_pend_timer = NULL;

static volatile int64_t s_last_rx_us = 0;
volatile uint32_t s_cmd_cnt = 0;
volatile uint32_t s_err_cnt = 0;
volatile int s_retry_cnt = 0;
volatile int s_retry_fail = 0;

static char s_pend[192];
static int s_pend_tries = 0;
static bool s_pend_active = false;

static volatile uint32_t s_ack_seq = 0;
static volatile bool s_ack_ok = false;

static char s_stm32_fw[20];
static uint32_t s_stm32_size = 0;
static uint32_t s_stm32_crc = 0;
static char s_stm32_build[28];
/* D 命令回的自检计数：CCR 写入、体感写目标、MPU 读成功/失败。
 * 用来现场区分"固件在动"和"信号线干扰让舵机自己动"。 */
static volatile uint32_t s_dbg_ccr_writes;
static volatile uint32_t s_dbg_gesture_writes;
static volatile uint32_t s_dbg_read_ok;
static volatile uint32_t s_dbg_read_fail;
static volatile uint32_t s_dbg_cmd_cnt;
static volatile uint32_t s_dbg_heap;
static char s_dbg_rst[8];

void link_send(const char *fmt, ...) {
    if (!s_tx_lock) {
        return;
    }
    char line[128];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    if (xSemaphoreTake(s_tx_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        uart_write_bytes(LINK_UART, line, strlen(line));
        uart_write_bytes(LINK_UART, "\n", 1);
        xSemaphoreGive(s_tx_lock);
    }
    s_cmd_cnt++;
    ESP_LOGI(TAG, "> %s", line);
}

bool link_ok(void) {
    int64_t last = s_last_rx_us;
    return (last != 0) && ((esp_timer_get_time() - last) < LINK_STALE_US);
}

void link_touch(void) {
    s_last_rx_us = esp_timer_get_time();
}

void link_get_fw_info(link_fw_t *out) {
    if (!out) {
        return;
    }
    if (s_fw_lock != NULL) {
        xSemaphoreTake(s_fw_lock, portMAX_DELAY);
    }
    memcpy(out->fw, s_stm32_fw, sizeof(out->fw));
    memcpy(out->build, s_stm32_build, sizeof(out->build));
    out->size = s_stm32_size;
    out->crc = s_stm32_crc;
    if (s_fw_lock != NULL) {
        xSemaphoreGive(s_fw_lock);
    }
}

void link_get_dbg(uint32_t *ccr_writes, uint32_t *gesture_writes, uint32_t *read_ok,
                   uint32_t *read_fail) {
    if (ccr_writes != NULL) {
        *ccr_writes = s_dbg_ccr_writes;
    }
    if (gesture_writes != NULL) {
        *gesture_writes = s_dbg_gesture_writes;
    }
    if (read_ok != NULL) {
        *read_ok = s_dbg_read_ok;
    }
    if (read_fail != NULL) {
        *read_fail = s_dbg_read_fail;
    }
}

/* 复位原因 / 剩余堆 / 命令数：给网页显示用（不接 OLED 也能判"是不是复位循环"） */
void link_get_dbg_ext(uint32_t *cmd_cnt, uint32_t *heap, char *rst, size_t rst_len) {
    if (cmd_cnt != NULL) {
        *cmd_cnt = s_dbg_cmd_cnt;
    }
    if (heap != NULL) {
        *heap = s_dbg_heap;
    }
    if (rst != NULL && rst_len > 0U) {
        strncpy(rst, s_dbg_rst, rst_len - 1U);
        rst[rst_len - 1U] = '\0';
    }
}

void link_get_fw(char *out, size_t n) {
    if (n == 0) {
        return;
    }
    if (s_fw_lock != NULL) {
        xSemaphoreTake(s_fw_lock, portMAX_DELAY);
    }
    strncpy(out, s_stm32_fw, n - 1);
    out[n - 1] = '\0';
    if (s_fw_lock != NULL) {
        xSemaphoreGive(s_fw_lock);
    }
}

static void pend_timeout_cb(void *arg) {
    (void)arg;
    if (!s_pend_active) {
        return;
    }
    if (s_pend_tries >= PEND_MAX_TRIES) {
        s_pend_active = false;
        s_pend_tries = 0;
        s_retry_fail++;
        ESP_LOGW(TAG, "命令无应答，放弃重发: %s", s_pend);
        return;
    }
    s_pend_tries++;
    s_retry_cnt++;
    ESP_LOGW(TAG, "命令无应答，第 %d 次重发: %s", s_pend_tries, s_pend);
    link_send("%s", s_pend);
    esp_timer_start_once(s_pend_timer, (uint64_t)PEND_TIMEOUT_MS * 1000ULL);
}

void link_pend_track(const char *line) {
    if (s_pend_timer == NULL) {
        return;
    }
    strncpy(s_pend, line, sizeof(s_pend) - 1);
    s_pend[sizeof(s_pend) - 1] = '\0';
    s_pend_tries = 1;
    s_pend_active = true;
    esp_timer_stop(s_pend_timer);
    esp_timer_start_once(s_pend_timer, (uint64_t)PEND_TIMEOUT_MS * 1000ULL);
}

void link_pend_clear(void) {
    s_pend_active = false;
    s_pend_tries = 0;
    if (s_pend_timer != NULL) {
        esp_timer_stop(s_pend_timer);
    }
}

bool link_wait_ack(int timeout_ms) {
    if (s_ack_sem == NULL) {
        return false;
    }
    uint32_t base = s_ack_seq;
    TickType_t total = pdMS_TO_TICKS(timeout_ms);
    TickType_t t0 = xTaskGetTickCount();
    for (;;) {
        if (s_ack_seq != base) {
            return s_ack_ok;
        }
        TickType_t spent = xTaskGetTickCount() - t0;
        if (spent >= total) {
            return false;
        }
        if (xSemaphoreTake(s_ack_sem, total - spent) != pdTRUE) {
            /* 超时；醒过来也可能是别的回执，回去再比一次 seq */
            if (s_ack_seq == base) {
                return false;
            }
        }
    }
}

void link_handle_line(char *s) {
    if (strncmp(s, "OK", 2) == 0) {
        s_ack_ok = true;
        s_ack_seq++;
        if (s_ack_sem != NULL) {
            xSemaphoreGive(s_ack_sem);
        }
        link_pend_clear();
        link_touch();
        return;
    }
    if (strncmp(s, "ERR", 3) == 0) {
        s_err_cnt++;
        s_ack_ok = false;
        s_ack_seq++;
        if (s_ack_sem != NULL) {
            xSemaphoreGive(s_ack_sem);
        }
        link_pend_clear();
        link_touch();
        return;
    }
    if (strncmp(s, "VR,", 3) == 0) { /* VR,<版本>,<字节数>,<CRC32>,<编译时间> */
        char fw[20] = {0};
        char build[28] = {0};
        uint32_t size = 0;
        uint32_t crc = 0;
        const char *cursor = s + 3;
        const char *comma = strchr(cursor, ',');

        if (comma == NULL) {
            /* 老固件只回 VR,<版本> */
            strncpy(fw, cursor, sizeof(fw) - 1);
        } else {
            size_t len = (size_t)(comma - cursor);
            const char *next;

            if (len > sizeof(fw) - 1) {
                len = sizeof(fw) - 1;
            }
            memcpy(fw, cursor, len);
            fw[len] = '\0';

            next = strchr(comma + 1, ',');
            if (next != NULL) {
                size = (uint32_t)strtoul(comma + 1, NULL, 10);
                comma = strchr(next + 1, ',');
                if (comma != NULL) {
                    crc = (uint32_t)strtoul(next + 1, NULL, 16);
                    strncpy(build, comma + 1, sizeof(build) - 1);
                } else {
                    crc = (uint32_t)strtoul(next + 1, NULL, 16);
                }
            }
        }
        if (s_fw_lock != NULL) {
            xSemaphoreTake(s_fw_lock, portMAX_DELAY);
        }
        memcpy(s_stm32_fw, fw, sizeof(s_stm32_fw));
        memcpy(s_stm32_build, build, sizeof(s_stm32_build));
        s_stm32_size = size;
        s_stm32_crc = crc;
        if (s_fw_lock != NULL) {
            xSemaphoreGive(s_fw_lock);
        }
        link_touch();
        return;
    }
    if (strncmp(s, "D,", 2) == 0) {
        /* D,<CCR写入>,<体感写目标>,<MPU读成功>,<MPU读失败>,<命令数>,<剩余堆>,<复位原因>
         * 不用 sscanf：它会把整个 scanf 家族拉进固件（约 12KB），这里手拆 */
        const char *cursor = s + 2;
        uint32_t value[6] = {0, 0, 0, 0, 0, 0};
        int idx = 0;
        while ((idx < 6) && (*cursor != '\0')) {
            value[idx++] = (uint32_t)strtoul(cursor, (char **)&cursor, 10);
            while (*cursor == ',') {
                cursor++;
            }
        }
        if (idx >= 4) {
            s_dbg_ccr_writes = value[0];
            s_dbg_gesture_writes = value[1];
            s_dbg_read_ok = value[2];
            s_dbg_read_fail = value[3];
        }
        if (idx >= 6) {
            s_dbg_cmd_cnt = value[4];
            s_dbg_heap = value[5];
        }
        /* 最后一个字段是复位原因（IWDG/POR/PIN/...），到行尾为止 */
        if (idx >= 6 && *cursor != '\0') {
            size_t len = strcspn(cursor, "\r\n,");
            if (len >= sizeof(s_dbg_rst)) {
                len = sizeof(s_dbg_rst) - 1U;
            }
            memcpy(s_dbg_rst, cursor, len);
            s_dbg_rst[len] = '\0';
        }
        link_touch();
        return;
    }
    bool is_st = (strncmp(s, "ST,", 3) == 0);
    bool is_st2 = (strncmp(s, "ST2,", 4) == 0); /* 十分之一度，比 ST 多一位精度 */
    bool is_hb = (strncmp(s, "HB,", 3) == 0);
    if (!is_st && !is_st2 && !is_hb) {
        return;
    }
    char *p = strchr(s, ',');
    if (!p) {
        return;
    }
    p++;
    int field[8] = {0};
    int cnt = 0;
    while (cnt < 8 && p && *p) {
        field[cnt++] = atoi(p);
        p = strchr(p, ',');
        if (p) {
            p++;
        }
    }
    if (cnt >= 1) {
        s_mode = (field[0] == 1) ? 1 : 0;
        s_mode_valid = 1; /* 只有 STM32 亲口报的模式才算数 */
    }
    int angles[6];
    float model[6];
    state_get_pose(angles, model);
    for (int i = 0; i < 6 && (i + 1) < cnt; i++) {
        int servo_deg = field[i + 1];
        if (is_st2) {
            servo_deg = (servo_deg + 5) / 10; /* 0.1° → 1° */
        }
        /* ST 里是"线上角"(已镜像)，存回逻辑域，否则下次 jog 会再翻一次 */
        if (i < 5 && (s_mirror & (1 << i))) {
            servo_deg = 180 - servo_deg;
        }
        if (servo_deg < 0) {
            servo_deg = 0;
        }
        if (servo_deg > 180) {
            servo_deg = 180;
        }
        angles[i] = servo_deg;
        model[i] = (float)servo_deg;
    }
    state_set_pose(angles, model);
    link_touch();
}

void link_rx_task(void *arg) {
    (void)arg;
    char chunk[256];
    char line[192];
    size_t len = 0;
    for (;;) {
        size_t avail = 0;
        int recv_len = 0;

        if (uart_get_buffered_data_len(LINK_UART, &avail) == ESP_OK && avail > 0) {
            if (avail > sizeof(chunk)) {
                avail = sizeof(chunk);
            }
            recv_len = uart_read_bytes(LINK_UART, (uint8_t *)chunk, avail, pdMS_TO_TICKS(20));
        } else {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        for (int i = 0; i < recv_len; i++) {
            char ch = chunk[i];
            if (ch == '\r') {
                continue;
            }
            if (ch == '\n') {
                line[len] = '\0';
                if (len > 0) {
                    link_handle_line(line);
                }
                len = 0;
            } else if (len < sizeof(line) - 1) {
                line[len++] = ch;
            } else {
                len = 0; /* 超长行丢弃，重新找行首 */
            }
        }
    }
}

void link_hb_task(void *arg) {
    (void)arg;
    int64_t last_hb = 0;
    for (;;) {
        int64_t now;
        if (arm_updating()) {
            /* 正在给 STM32 刷固件：别插队，等它完事 */
            vTaskDelay(pdMS_TO_TICKS(HB_PERIOD_MS));
            continue;
        }
        now = esp_timer_get_time();
        {
            bool ok = link_ok();
            bool mode_ok = (s_mode_valid != 0) && (s_mode == s_desired_mode);

            if (!ok && (now - last_hb) > (int64_t)HB_RESEND_MS * 1000LL) {
                /* 链路还没通：H,1 打开周期状态，M 顺手把模式对上 */
                link_send("H,1");
                link_send("M,%d", s_desired_mode);
                last_hb = now;
            } else if (ok && !mode_ok && (now - last_hb) > 2LL * 1000LL * 1000LL) {
                /* 链路通、但模式对不上（或还没收到过 ST/ST2）→ 每 2 秒补一条 M。
                 * 不能只看 s_mode != s_desired_mode：开机时 s_mode 只是本地猜的，
                 * 只有 s_mode_valid 置位后才代表 STM32 真的在这个模式上。 */
                link_send("M,%d", s_desired_mode);
                last_hb = now;
            }
        }
        /* 每秒取一次 STM32 的自检计数（CCR 写入 / 体感写目标 / MPU 读成功失败）：
         * 现场判断"手臂自己动"到底是不是固件下的命令 */
        link_send("D");
        vTaskDelay(pdMS_TO_TICKS(HB_PERIOD_MS));
    }
}

void link_init(void) {
    s_tx_lock = xSemaphoreCreateMutex();
    s_ack_sem = xSemaphoreCreateBinary();
    s_fw_lock = xSemaphoreCreateMutex();

    const esp_timer_create_args_t ta = {
        .callback = pend_timeout_cb,
        .name = "pend_retry",
    };
    esp_timer_create(&ta, &s_pend_timer);

    uart_config_t uc = {0};
    uc.baud_rate = LINK_BAUD;
    uc.data_bits = UART_DATA_8_BITS;
    uc.parity = UART_PARITY_DISABLE;
    uc.stop_bits = UART_STOP_BITS_1;
    uc.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uc.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_param_config(LINK_UART, &uc));
    ESP_ERROR_CHECK(
        uart_set_pin(LINK_UART, LINK_TX_PIN, LINK_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
#if LINK_ON_UART0
    esp_log_level_set("*", ESP_LOG_NONE);
#else
    ESP_ERROR_CHECK(uart_driver_install(LINK_UART, 4096, 2048, 0, NULL, 0));
#endif
    xTaskCreate(link_rx_task, "link_rx", 4096, NULL, 10, NULL);
    xTaskCreate(link_hb_task, "link_hb", 3072, NULL, 5, NULL);
}
