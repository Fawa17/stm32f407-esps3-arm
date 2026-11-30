#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 统计量（只读） */
extern volatile uint32_t s_cmd_cnt;
extern volatile uint32_t s_err_cnt;
extern volatile int s_retry_cnt;
extern volatile int s_retry_fail;

void link_init(void);
void link_send(const char *fmt, ...);
bool link_ok(void);
void link_touch(void);
bool link_wait_ack(int timeout_ms);
void link_pend_track(const char *line);
void link_pend_clear(void);

/* STM32 侧自报的固件信息：版本、镜像字节数、CRC32、编译时间
 * 后三项用来分辨"网页升级到底有没有换成新固件" */
typedef struct {
    char fw[20];
    uint32_t size;
    uint32_t crc;
    char build[28];
} link_fw_t;

/* 拷一份 STM32 固件版本（内部持锁，不会读到 strncpy 的半截） */
void link_get_fw(char *out, size_t n);

/* 拷一份完整的固件信息（同样持锁） */
void link_get_fw_info(link_fw_t *out);

/* STM32 自检计数：CCR 写入次数、体感写目标次数、MPU 读成功/失败次数 */
void link_get_dbg(uint32_t *ccr_writes, uint32_t *gesture_writes, uint32_t *read_ok,
                  uint32_t *read_fail);
/* 复位原因 / 剩余堆 / 命令数（不接 OLED 时用它判断"是不是在复位循环"） */
void link_get_dbg_ext(uint32_t *cmd_cnt, uint32_t *heap, char *rst, size_t rst_len);

void link_handle_line(char *s);
void link_rx_task(void *arg);
void link_hb_task(void *arg);
