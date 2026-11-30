/*
 * NetLink.c - 和 ESP32-S3 的串口链路
 *
 * USART1 + DMA2_Stream2 循环接收，按行解析；中断里只搬数据，字符串处理都在
 * NetLink_Poll() 里做，不占用中断时间。
 */
#include "NetLink.h"
#include "usart.h"
#include "RobotArm.h"
#include "MPU6050.h"
#include "IAP.h"
#include "Param.h"
#include "Backup.h"
#include "FlashDrv.h"
#include "FreeRTOS.h"
#include "Watchdog.h"
#include "task.h"
#include "semphr.h"
#include "cmsis_os.h"
#include <string.h>

/* 发送方式：队列 + DMA + 任务通知。
 *   1 = 发送任务在后台把行交给 DMA，Net_Send() 只入队（netTask 不被发送时间占住）；
 *   0 = 直接 HAL_UART_Transmit() 阻塞发送（排查链路问题时用这版）。
 *
 * 注意：队列和 TX 任务**不能在 NetLink_Init() 里建**——那时调度器还没启动，
 * 建 RTOS 对象会让 BASEPRI 卡在 0x50，TIM4 的 HAL 时基中断被压住，
 * HAL_GetTick() 不再增长，初始化里的所有超时都会死循环。
 * 所以改由 NetLink_TxStart() 在 netTask 第一次运行时创建。 */
#define NET_TX_USE_DMA 1

/* 编译时间：每次重编都会变，用来分辨"网页升级有没有真的换成新固件" */
#define NET_FW_BUILD (__DATE__ " " __TIME__)
#define NET_TX_LINE 160
#define NET_TX_QLEN 8

#if (NET_TX_USE_DMA != 0)
static osMessageQueueId_t s_txq;
static TaskHandle_t s_tx_task; /* 发送完成用任务通知，不单独建信号量 */
static DMA_HandleTypeDef s_hdma_tx;
static volatile uint32_t s_tx_drop;
static volatile uint8_t s_tx_ready; /* 队列/线程都建成功才置 1，否则回退阻塞发送 */

static const osThreadAttr_t s_tx_attr = {
    .name = "netTx",
    .stack_size = 1024U, /* 512 太紧：line[160] + HAL 发送栈，溢出会进 hook 死循环→IWDG 复位 */
    .priority = (osPriority_t)osPriorityNormal,
};
#endif

/* ===================== 内部状态 ===================== */
static uint8_t s_rx_buf[NET_RX_BUF_SIZE]; /* DMA 环形缓冲 */
static uint16_t s_rd;                     /* 解析读指针 */

static char s_line[NET_LINE_MAX];
static uint16_t s_len;

/* 上电默认远程：体感模式必须由上位机显式发 M,0 才会进入。
 * 反过来的话，链路没接通（或开机握手丢帧）时手臂会跟着 IMU 一直乱动。 */
static uint8_t s_mode = NET_MODE_REMOTE;
static uint32_t s_last_cmd_ms;
static uint8_t s_hb_en;
static uint32_t s_last_hb_ms;

static uint32_t s_cmd_cnt;
static uint32_t s_err_cnt;

/* 固件版本号现在定义在 NetLink.h（Backup.c 也要用），这里不再重复定义 */

/* 发送数据。DMA 版只入队不阻塞；阻塞版直接发完再返回。 */
static void Net_Send(const char *s) {
#if (NET_TX_USE_DMA == 0)
    (void)HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), NET_TX_TIMEOUT_MS);
#else
    char line[NET_TX_LINE];
    uint16_t n;

    if (s_tx_ready == 0U) {
        /* 队列没建起来（内存不足）也要能回话，否则上位机看到的是 link:0 */
        (void)HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), NET_TX_TIMEOUT_MS);
        return;
    }
    n = (uint16_t)strlen(s);
    if (n >= (uint16_t)NET_TX_LINE) {
        n = (uint16_t)(NET_TX_LINE - 1);
    }
    memcpy(line, s, n);
    line[n] = '\0';

    if (xQueueSend(s_txq, line, 0U) != pdTRUE) {
        s_tx_drop++; /* 队列满：丢一条，但绝不阻塞 netTask */
    }
#endif
}

static uint16_t Net_U32ToStr(char *dst, uint32_t value);
static uint16_t Net_Hex32ToStr(char *dst, uint32_t value);

/* 运行中镜像的大小和 CRC32（第一次查询时算一次，约 40KB，几毫秒） */
static uint32_t s_img_size;
static uint32_t s_img_crc;
static uint8_t s_img_done;

static void Net_CalcSelfImage(void) {
    if (s_img_done != 0U) {
        return;
    }
    s_img_size = Backup_ImageSize();
    if (s_img_size == 0U) {
        s_img_size = 4096U; /* 读不出长度也给个下限，别去算整片 Flash */
    }
    s_img_crc = FlashDrv_Crc32(IAP_APP_BASE, s_img_size);
    s_img_done = 1U;
}

/* 版本行：VR,<版本>,<字节数>,<CRC32>,<编译时间>
 * 上位机把后三个字段显示出来，就能直接和本地 .bin 对比，确认升级是否生效 */
static void Net_SendVersion(void) {
    char line[96];
    uint16_t n;
    const char *build = NET_FW_BUILD;

    Net_CalcSelfImage();

    memcpy(line, "VR," NET_FW_VERSION ",", sizeof("VR," NET_FW_VERSION ",") - 1U);
    n = (uint16_t)(sizeof("VR," NET_FW_VERSION ",") - 1U);
    n = (uint16_t)(n + Net_U32ToStr(&line[n], s_img_size));
    line[n++] = ',';
    n = (uint16_t)(n + Net_Hex32ToStr(&line[n], s_img_crc));
    line[n++] = ',';
    while ((*build != '\0') && (n < (uint16_t)(sizeof(line) - 2U))) {
        line[n++] = *build++;
    }
    line[n++] = '\n';
    line[n] = '\0';
    Net_Send(line);
}

#if (NET_TX_USE_DMA != 0)
/* TX 任务：取一行 → DMA 发 → 等完成信号量（这里阻塞没关系，它只干这一件事） */
static void Net_TxTask(void *argument) {
    char line[NET_TX_LINE];

    (void)argument;
    for (;;) {
        if (xQueueReceive(s_txq, line, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (HAL_UART_Transmit_DMA(&huart1, (uint8_t *)line, (uint16_t)strlen(line)) != HAL_OK) {
            /* DMA 起不来（流被占用/状态不对）就直接阻塞发：链路优先，不能因为 DMA 一个
             * 外设配置问题就把整条回话通道丢掉 */
            (void)HAL_UART_Transmit(&huart1, (uint8_t *)line, (uint16_t)strlen(line),
                                    NET_TX_TIMEOUT_MS);
            continue;
        }
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(NET_TX_TIMEOUT_MS)) == 0U) {
            (void)HAL_UART_AbortTransmit(&huart1); /* 卡住就复位发送状态，别把 TX 任务焊死 */
            (void)HAL_UART_Transmit(&huart1, (uint8_t *)line, (uint16_t)strlen(line),
                                    NET_TX_TIMEOUT_MS);
        }
    }
}

/* HAL 的发送完成回调（DMA 搬完最后一行时从 DMA 中断里进来） */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    BaseType_t woken = pdFALSE;

    if (huart != &huart1) {
        return;
    }
    /* DMA 中断上下文：直接通知 TX 任务。用任务通知而不是二值信号量，
     * 既省一个对象，也不会有"给了信号量但没人取"的残留状态 */
    if (s_tx_task != NULL) {
        (void)xTaskNotifyFromISR(s_tx_task, 0U, eSetValueWithOverwrite, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

/* DMA2_Stream7 是 USART1_TX 的固定映射（通道 4） */
void DMA2_Stream7_IRQHandler(void) {
    HAL_DMA_IRQHandler(&s_hdma_tx);
}
#endif /* NET_TX_USE_DMA */

/* 无符号 32 位转十进制字符串，返回写入长度 */
static uint16_t Net_U32ToStr(char *dst, uint32_t value) {
    char tmp[10];
    uint16_t count = 0U;
    uint16_t i;

    if (value == 0U) {
        dst[0] = '0';
        dst[1] = '\0';
        return 1U;
    }
    while ((value > 0U) && (count < 10U)) {
        tmp[count] = (char)('0' + (uint8_t)(value % 10U));
        value /= 10U;
        count++;
    }
    for (i = 0U; i < count; i++) {
        dst[i] = tmp[count - 1U - i];
    }
    dst[count] = '\0';
    return count;
}

/* 32 位转 8 位大写十六进制，返回 8 */
static uint16_t Net_Hex32ToStr(char *dst, uint32_t value) {
    static const char s_hex[] = "0123456789ABCDEF";
    uint8_t i;

    for (i = 0U; i < 8U; i++) {
        dst[i] = s_hex[(value >> (28U - 4U * i)) & 0x0FU];
    }
    dst[8] = '\0';
    return 8U;
}

/* 无符号整数转字符串（避免引入 printf，省 Flash） */
static uint16_t Net_U16ToStr(char *dst, uint16_t v) {
    char tmp[6];
    uint8_t n = 0;
    uint8_t i;

    if (v == 0U) {
        dst[0] = '0';
        return 1U;
    }
    while (v > 0U && n < (uint8_t)sizeof(tmp)) {
        tmp[n++] = (char)('0' + (uint8_t)(v % 10U));
        v /= 10U;
    }
    for (i = 0; i < n; i++) {
        dst[i] = tmp[n - 1U - i];
    }
    return (uint16_t)n;
}

/* 发送 OK\n */
static void Net_Ok(void) {
    s_last_cmd_ms = HAL_GetTick();
    s_cmd_cnt++;
    Net_Send("OK\n");
}

/* 发送 ERR\n */
static void Net_Err(void) {
    s_err_cnt++;
    Net_Send("ERR\n");
}
/** 发送状态帧给上位机（ESP8266） 拼装后的数据格式示例： */
/** 解析一个"度"值，允许小数（最多 3 位） 为了 0.1° 级直线插补：P 命令里写 90.5 就真的是 90.5°， */
static uint8_t Net_ParseDeg(const char **pp, float max, float *out) {
    const char *p = *pp;
    float v = 0.0f;
    float frac = 0.0f;
    float scale = 0.1f;
    uint8_t d = 0;
    uint8_t f = 0;

    while (*p == ' ')
        p++;

    while (*p >= '0' && *p <= '9') {
        v = v * 10.0f + (float)(*p - '0');
        if (v > 1000.0f)
            return 0U;
        p++;
        d++;
    }

    if (*p == '.') {
        p++;
        while (*p >= '0' && *p <= '9') {
            if (f < 3U) {
                frac += (float)(*p - '0') * scale;
                scale *= 0.1f;
                f++;
            }
            p++;
        }
    }

    if (d == 0U && f == 0U)
        return 0U;

    v += frac;
    if (v > max)
        return 0U;

    *out = v;
    *pp = p;
    return 1U;
}

/** 发一帧 0.1° 精度的状态：ST2,<mode>,<a0x10>,...,<a5x10>,<alive>
 * 用整数发"十分之一度"，避免为了打印 float 拖进几 KB 的 printf。 */
static void Net_SendStatus10(uint8_t with_alive) {
    static const char head[] = "ST2,";
    char buf[64];
    uint16_t n = 0;
    uint8_t i;

    for (i = 0; head[i] != '\0'; i++)
        buf[n++] = head[i];
    n += Net_U16ToStr(&buf[n], s_mode);

    for (i = 0; i < ROBOTARM_AXIS_NUM; i++) {
        float a = RobotArm_GetAngleF(i) * 10.0f;
        buf[n++] = ',';
        n += Net_U16ToStr(&buf[n], (uint16_t)(a + 0.5f));
    }

    if (with_alive) {
        buf[n++] = ',';
        n += Net_U16ToStr(&buf[n], (uint16_t)(NetLink_LinkAlive() ? 1U : 0U));
    }
    buf[n++] = '\n';
    buf[n] = '\0';
    Net_Send(buf);
}

static void Net_SendStatus(const char *head, uint8_t with_alive) {
    char buf[64];
    uint16_t n = 0;
    uint8_t i;

    while (*head != '\0' && n < 8U) {
        buf[n++] = *head++;
    }
    buf[n++] = ',';
    n += Net_U16ToStr(&buf[n], s_mode);

    for (i = 0; i < ROBOTARM_AXIS_NUM; i++) {
        buf[n++] = ',';
        n += Net_U16ToStr(&buf[n], RobotArm_GetAngle(i));
    }

    if (with_alive) {
        buf[n++] = ',';
        n += Net_U16ToStr(&buf[n], NetLink_LinkAlive());
    }

    buf[n++] = '\n';
    buf[n] = '\0';
    Net_Send(buf);
}

/** 解析无符号16位整数 解析一个 0~max 的十进制数，后面不跟分隔符时也能停 */
static uint8_t Net_ParseU16(const char **pp, uint16_t max, uint16_t *out) {
    const char *p = *pp;
    uint32_t v = 0;
    uint8_t d = 0;

    while (*p == ' ')
        p++;

    while (*p >= '0' && *p <= '9') {
        v = v * 10U + (uint32_t)(*p - '0');
        if (v > 65535U)
            return 0U;
        p++;
        d++;
    }
    if (d == 0U || v > max)
        return 0U;

    *out = (uint16_t)v;
    *pp = p;
    return 1U;
}

/** 解析标志位（0或1） M,0|1、G,0|1、H,0|1 这种带逗号前缀，且值只能是 0 或 1 的指令 */
static uint8_t Net_ParseFlag(const char **pp, uint16_t *out) {
    const char *p = *pp;

    if (*p != ',')
        return 0U;
    p++;
    if (!Net_ParseU16(&p, 1U, out))
        return 0U;

    *pp = p;
    return 1U;
}

/**
 * @brief 解析无符号32位整数（IAP 的 size / offset / crc 用得到）
 */
static uint8_t Net_ParseU32(const char **pp, uint32_t max, uint32_t *out) {
    const char *p = *pp;
    uint32_t v = 0;
    uint8_t d = 0;

    while (*p == ' ')
        p++;

    while (*p >= '0' && *p <= '9') {
        uint32_t nv = v * 10U + (uint32_t)(*p - '0');
        if (nv < v)
            return 0U; /* 溢出 */
        v = nv;
        p++;
        d++;
        if (d > 10U)
            return 0U;
    }
    if (d == 0U || v > max)
        return 0U;

    *out = v;
    *pp = p;
    return 1U;
}

/** 解析十六进制字符串（两字符 = 一字节） */
static uint8_t Net_ParseHex(const char **pp, uint8_t *out, uint8_t max, uint8_t *outlen) {
    const char *p = *pp;
    uint8_t n = 0;

    while (n < max) {
        uint8_t hi, lo;
        char c1 = p[0];
        char c2 = p[1];

        if (c1 >= '0' && c1 <= '9')
            hi = (uint8_t)(c1 - '0');
        else if (c1 >= 'a' && c1 <= 'f')
            hi = (uint8_t)(c1 - 'a' + 10);
        else if (c1 >= 'A' && c1 <= 'F')
            hi = (uint8_t)(c1 - 'A' + 10);
        else
            break;

        if (c2 >= '0' && c2 <= '9')
            lo = (uint8_t)(c2 - '0');
        else if (c2 >= 'a' && c2 <= 'f')
            lo = (uint8_t)(c2 - 'a' + 10);
        else if (c2 >= 'A' && c2 <= 'F')
            lo = (uint8_t)(c2 - 'A' + 10);
        else
            break;

        out[n++] = (uint8_t)((hi << 4) | lo);
        p += 2;
    }

    if (n == 0U)
        return 0U;

    *pp = p;
    *outlen = n;
    return 1U;
}

/** 处理接收到的每一行数据 */
static void Net_HandleLine(char *line) {
    const char *p = line;
    float fdeg[ROBOTARM_AXIS_NUM];  // 目标角度（浮点，P 命令支持小数）
    uint16_t v;                     // 解析结果
    uint8_t i;                      // 循环变量
    char cmd;                       // 命令字母
    uint32_t u32;                   // IAP 的 size / offset
    uint32_t crc;                   // IAP 的 CRC32
    uint8_t chunk[48];              // IAP 一帧数据（hex 解码后 ≤48 字节）
    uint8_t n;                      // hex 解出的字节数

    while (*p == ' ')
        p++;
    if (*p == '#')
        p++; /* 行首 '#' 可有可无，方便人眼/日志区分 */
    if (*p == '\0')
        return;

    cmd = *p++;  // 取命令字母
    if (cmd >= 'a' && cmd <= 'z')
        cmd = (char)(cmd - 'a' + 'A');  // 转大写，方便上位机大小写都能识别

    /* 升级期间（U 之后到 E 结束）只认 U/W/E：
       其它命令一律回 ERR，绝不能让机械臂在写 Flash 的时候被指令带走，
       也不能让一次误发的 P 打乱升级节奏。 */
    if (IAP_Active() != 0U) {
        if (cmd == 'U' || cmd == 'W' || cmd == 'E') {
            IAP_Touch();
        } else {
            Net_Err();
            return;
        }
    }

    // 开始解析参数
    switch (cmd) {
    case 'P': /* P,a0..a5[,ms]，a 允许小数（如 90.5） */
        for (i = 0; i < ROBOTARM_AXIS_NUM; i++) {
            if (*p != ',') {
                Net_Err();
                return;
            }
            p++;
            if (!Net_ParseDeg(&p, (float)ROBOTARM_MAX_ANGLE, &fdeg[i])) {
                Net_Err();
                return;
            }
        }
        if (*p == ',') {  // 有指定动作需要的时间
            p++;
            if (!Net_ParseU16(&p, 60000U, &v)) {
                Net_Err();
                return;
            }
            if (v > 0U)
                RobotArm_SetTargetsTimedF(fdeg, v);
            else
                RobotArm_SetTargetsF(fdeg);
        } else {
            RobotArm_SetTargetsF(fdeg);
        }
        Net_Ok();
        break;

    case 'M': /* M,0|1 */
        if (!Net_ParseFlag(&p, &v)) {
            Net_Err();
            return;
        }
        NetLink_SetMode((uint8_t)v);
        Net_Ok();
        Net_SendStatus("ST", 1U); /* 顺带回一帧，上位机好确认模式 */
        Net_SendStatus10(0U);     /* 0.1° 精度版本（ST2），上位机要细就用它 */
        break;

    case 'G': /* G,0|1  夹爪 张开/闭合 */
        if (!Net_ParseFlag(&p, &v)) {
            Net_Err();
            return;
        }
        RobotArm_SetTarget(ARM_GRIPPER, (v == 0U) ? (uint8_t)GRIP_OPEN : (uint8_t)GRIP_CLOSE);
        Net_Ok();
        break;

    case 'C': { /* C,<axis>,<tmin_us>,<tmax_us>  单轴两点标定（单位微秒） */
        uint32_t ax, tmin_us, tmax_us;

        if (*p != ',') {
            Net_Err();
            return;
        }
        p++;
        if (!Net_ParseU32(&p, 5U, &ax)) {
            Net_Err();
            return;
        }
        if (*p != ',') {
            Net_Err();
            return;
        }
        p++;
        if (!Net_ParseU32(&p, 2600U, &tmin_us)) {
            Net_Err();
            return;
        }
        if (*p != ',') {
            Net_Err();
            return;
        }
        p++;
        if (!Net_ParseU32(&p, 2600U, &tmax_us)) {
            Net_Err();
            return;
        }

        /* 协议收微秒、驱动收计数：这里换算，别让单位问题流进驱动层 */
        RobotArm_SetCalib((uint8_t)ax, tmin_us * SERVO_TICKS_PER_US, tmax_us * SERVO_TICKS_PER_US);
        (void)Param_Save(); /* 顺手写进 W25Q16，掉电不丢 */
        Net_Ok();
        break;
    }

    case 'S': /* 急停：保持当前角度 */
        RobotArm_Stop();
        Net_Ok();
        break;

    case 'Q': /* 查询状态：版本 + 镜像大小 + CRC + 编译时间 */
        s_last_cmd_ms = HAL_GetTick();
        s_cmd_cnt++;
        Net_SendVersion(); /* 版本握手：上位机据此确认两端固件 */
        Net_SendStatus("ST", 1U);
        Net_SendStatus10(0U); /* 追加 0.1° 精度帧 */
        break;

    case 'D': { /* 自检计数：CCR 写入 / 体感写目标 / MPU 读成功 / 读失败 */
        char line[96];
        char num[12];
        uint32_t read_ok = 0U;
        uint32_t read_fail = 0U;
        uint32_t gesture_writes = 0U;

        MPU6050_GetStats(&read_ok, &read_fail, &gesture_writes);
        strcpy(line, "D,");
        (void)Net_U32ToStr(num, RobotArm_CcrWrites());
        strcat(line, num);
        strcat(line, ",");
        (void)Net_U32ToStr(num, gesture_writes);
        strcat(line, num);
        strcat(line, ",");
        (void)Net_U32ToStr(num, read_ok);
        strcat(line, num);
        strcat(line, ",");
        (void)Net_U32ToStr(num, read_fail);
        strcat(line, num);
        strcat(line, ",");
        (void)Net_U32ToStr(num, NetLink_GetCmdCount());
        strcat(line, num);
        strcat(line, ",");
        (void)Net_U32ToStr(num, (uint32_t)xPortGetFreeHeapSize());
        strcat(line, num);
        strcat(line, ",");
        strcat(line, Watchdog_ResetCauseStr()); /* 上次复位原因：IWDG -> 复位循环 */
        strcat(line, "\n");
        Net_Send(line);
        break;
    }

    case 'H': /* H,0|1  周期回传开关 */
        if (!Net_ParseFlag(&p, &v)) {
            Net_Err();
            return;
        }
        s_hb_en = (uint8_t)v;
        s_last_hb_ms = HAL_GetTick();
        Net_Ok();
        break;

    case 'U': /* U,<size>,<crc>  开始升级：擦暂存区与元数据区 */
        if (*p != ',') {
            Net_Err();
            return;
        }
        p++;
        if (!Net_ParseU32(&p, IAP_STAGE_MAX, &u32)) {
            Net_Err();
            return;
        }
        if (*p != ',') {
            Net_Err();
            return;
        }
        p++;
        if (!Net_ParseU32(&p, 0xFFFFFFFFUL, &crc)) {
            Net_Err();
            return;
        }
        if (IAP_Begin(u32, crc) != 0U) {
            Net_Ok(); /* 擦除要 1~2 秒，上位机要给足超时 */
        } else {
            Net_Err();
        }
        break;

    case 'W': /* W,<offset>,<hex>  写一段数据（offset 必须严格递增） */
        if (*p != ',') {
            Net_Err();
            return;
        }
        p++;
        if (!Net_ParseU32(&p, IAP_STAGE_MAX, &u32)) {
            Net_Err();
            return;
        }
        if (*p != ',') {
            Net_Err();
            return;
        }
        p++;
        if (!Net_ParseHex(&p, chunk, (uint8_t)sizeof(chunk), &n)) {
            Net_Err();
            return;
        }
        if (IAP_Write(u32, chunk, n) != 0U) {
            Net_Ok();
        } else {
            Net_Err();
        }
        break;

    case 'E': /* E,<crc>  结束：校验通过后写元数据并重启 */
        if (*p != ',') {
            Net_Err();
            return;
        }
        p++;
        if (!Net_ParseU32(&p, 0xFFFFFFFFUL, &crc)) {
            Net_Err();
            return;
        }
        if (IAP_End(crc) != 0U) {
            Net_Send("OK\n");
            HAL_Delay(30); /* 等串口把 OK 发完再复位 */
            IAP_Reboot();
        } else {
            Net_Err();
        }
        break;

    default:
        Net_Err();
        break;
    }
}

/** 初始化网络链接（USART1 异步 115200 + DMA2_Stream2 循环接收）。
 * F407 版：USART1 挂在 APB2，RX 对应 DMA2_Stream2 通道 4。 */
void NetLink_Init(void) {
    GPIO_InitTypeDef gpio = {0};

    /* ---------- 1. PA10 上拉：ESP 没插/没上电时不会收到一堆噪声字节 ---------- */
    __HAL_RCC_GPIOA_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_10;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* ---------- 2. DMA2_Stream2 / Channel4：USART1_RX → s_rx_buf ----------
     * 字节宽、内存地址递增、循环模式，直接写寄存器，不依赖 CubeMX 的 DMA 配置 */
    __HAL_RCC_DMA2_CLK_ENABLE();

    DMA2_Stream2->CR &= ~DMA_SxCR_EN;
    while ((DMA2_Stream2->CR & DMA_SxCR_EN) != 0U) {
        /* 等流真正关闭才能改配置 */
    }
    // 清除中断标志
    DMA2->LIFCR = DMA_LIFCR_CFEIF2 | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CHTIF2 |
                  DMA_LIFCR_CTCIF2;
    // 配置流寄存器
    DMA2_Stream2->PAR = (uint32_t)&USART1->DR;
    DMA2_Stream2->M0AR = (uint32_t)s_rx_buf;
    DMA2_Stream2->NDTR = NET_RX_BUF_SIZE;
    DMA2_Stream2->CR = (4U << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_PL_1;

    /* 打开 USART1 的 DMA 接收请求 */
    USART1->CR3 |= USART_CR3_DMAR;
    // 使能 DMA2_Stream2
    DMA2_Stream2->CR |= DMA_SxCR_EN;

#if (NET_TX_USE_DMA != 0)
    /* ---------- 3. DMA2_Stream7 / Channel4：发送用（内存 → USART1_TX） ---------- */
    s_hdma_tx.Instance = DMA2_Stream7;
    s_hdma_tx.Init.Channel = DMA_CHANNEL_4;
    s_hdma_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    s_hdma_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    s_hdma_tx.Init.MemInc = DMA_MINC_ENABLE;
    s_hdma_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    s_hdma_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    s_hdma_tx.Init.Mode = DMA_NORMAL;
    s_hdma_tx.Init.Priority = DMA_PRIORITY_MEDIUM;
    s_hdma_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    (void)HAL_DMA_Init(&s_hdma_tx);
    __HAL_LINKDMA(&huart1, hdmatx, s_hdma_tx);
    /* 中断优先级必须 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(5)，否则 freeRTOS 断言 */
    /* USART1 的 TC 中断：DMA 发完最后一字节后由它触发 TX 完成回调（优先级必须 >= 5） */
    HAL_NVIC_SetPriority(USART1_IRQn, 6U, 0U);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 6U, 0U);
    HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);
    USART1->CR3 |= USART_CR3_DMAT;

    /* 发送队列和 TX 任务不在这里建：调度器启动前建 RTOS 对象会把 BASEPRI 留在 0x50。
     * 由 netTask 第一次运行时调 NetLink_TxStart() 创建。 */
    s_tx_drop = 0U;
    s_tx_ready = 0U;
#endif

    /* 清一次可能残留的接收标志 */
    (void)USART1->SR;
    (void)USART1->DR;

    s_rd = 0;
    s_len = 0;
    s_mode = NET_MODE_REMOTE;
    s_hb_en = 0;
    s_cmd_cnt = 0;
    s_err_cnt = 0;
    s_last_cmd_ms = HAL_GetTick();
    s_last_hb_ms = HAL_GetTick();
}

/**
 * @brief 创建发送队列和 TX 任务（必须在调度器启动之后调用）
 * @note  放在 netTask 第一次运行时执行；建不起来就一直用阻塞发送，链路不断。
 */
void NetLink_TxStart(void) {
#if (NET_TX_USE_DMA != 0)
    osThreadId_t id;

    if (s_tx_ready != 0U) {
        return;
    }
    if (s_txq == NULL) {
        s_txq = osMessageQueueNew(NET_TX_QLEN, NET_TX_LINE, NULL);
    }
    s_tx_drop = 0U;
    if (s_txq == NULL) {
        return; /* 内存不够：继续用阻塞发送 */
    }
    id = osThreadNew(Net_TxTask, NULL, &s_tx_attr);
    if (id == NULL) {
        (void)osMessageQueueDelete(s_txq);
        s_txq = NULL;
        return;
    }
    s_tx_task = (TaskHandle_t)id;
    s_tx_ready = 1U;
#endif
}

/**
 * @brief 清空接收缓冲区
 */
void NetLink_Flush(void) {
    s_rd = (uint16_t)(NET_RX_BUF_SIZE - DMA2_Stream2->NDTR);
    if (s_rd >= NET_RX_BUF_SIZE)
        s_rd = 0;
    s_len = 0;
}

/**
 * @brief 主循环的非阻塞轮询：把 DMA 收到的字节解析成命令并执行
 */
void NetLink_Poll(void) {
    uint16_t pos = (uint16_t)(NET_RX_BUF_SIZE - DMA2_Stream2->NDTR);  // DMA 写指针位置
    uint8_t c;

    IAP_Tick(); /* 升级没人喂了（WiFi 掉线/网页关掉）就自动退出维护模式 */

    if (pos >= NET_RX_BUF_SIZE)
        pos = NET_RX_BUF_SIZE - 1U;
    // 判断读写指针是否相等，若不相等则说明有新数据到来，需要处理
    while (s_rd != pos) {
        c = s_rx_buf[s_rd];
        s_rd++;
        if (s_rd >= NET_RX_BUF_SIZE)
            s_rd = 0;  // 环形：读到末尾就回到开头
        // 收到换行符就认为是一行数据结束，开始解析
        if (c == '\n') {
            if (s_len > 0U) {
                s_line[s_len] = '\0';
                Net_HandleLine(s_line);
            }
            s_len = 0;
        }
        // 收到回车符就忽略，避免上位机发送 CRLF 时多解析一次
        else if (c != '\r') {
            if (s_len < (NET_LINE_MAX - 1U)) {
                s_line[s_len++] = (char)c;
            } else {
                s_len = 0; /* 超长行：整行丢弃，等下一个换行重新同步 */
                s_err_cnt++;
            }
        }
    }

    /* 周期状态回传（H,1 开启） */
    if (s_hb_en) {
        uint32_t now = HAL_GetTick();
        if ((now - s_last_hb_ms) >= NET_HEARTBEAT_MS) {
            s_last_hb_ms = now;
            Net_SendStatus("HB", 0U);
            Net_SendStatus10(0U); /* 顺带一帧 0.1° 精度状态 */
        }
    }
    /* 自发信标：不管上位机有没有发 H,1，每秒主动报一次版本和状态。
     * 上位机只要串口通就能知道下位机活着，排查链路时先看这个。 */
    {
        static uint32_t s_beacon_ms;
        uint32_t now2 = HAL_GetTick();
        if ((now2 - s_beacon_ms) >= 1000U) {
            s_beacon_ms = now2;
            Net_SendVersion();
            Net_SendStatus10(0U);
        }
    }
}

/** 获取当前模式 */
uint8_t NetLink_GetMode(void) {
    return s_mode;
}
/** 设置当前模式 */
void NetLink_SetMode(uint8_t mode) {
    s_mode = (mode == NET_MODE_REMOTE) ? (uint8_t)NET_MODE_REMOTE : (uint8_t)NET_MODE_GESTURE;
    s_last_cmd_ms = HAL_GetTick();
}
/** 检查链接是否存活 */
uint8_t NetLink_LinkAlive(void) {
    return ((uint32_t)(HAL_GetTick() - s_last_cmd_ms) < NET_LINK_TIMEOUT_MS) ? 1U : 0U;
}

/** 获取命令计数 */
uint32_t NetLink_GetCmdCount(void) {
    return s_cmd_cnt;
}

/** 获取错误计数 */
uint32_t NetLink_GetErrCount(void) {
    return s_err_cnt;
}
