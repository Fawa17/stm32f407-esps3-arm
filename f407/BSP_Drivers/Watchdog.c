/*
 * Watchdog.c - 独立看门狗 + 任务心跳
 *
 * 超时 = RLR(3000) * 预分频(64) / 32000 ≈ 6s；LSI 在 17~47kHz 之间飘，实际 4~11s。
 * 留这么长是因为 IAP 擦 128KB 扇区要 1~2 秒，擦除期间喂不了狗。
 *
 * 心跳用事件组：每个任务跑完一圈给自己那一位置 1，wdTask 每 200ms 看是不是全齐，
 * 齐了才喂狗并把位清零重新计。这样不用维护时间戳数组，也不用自己处理 tick 回绕。
 */

#include "Watchdog.h"
#include "main.h" /* 提供 IWDG 寄存器定义（stm32f4xx.h） */
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "event_groups.h"

#if WATCHDOG_ENABLE

#define WD_ALL_BITS ((EventBits_t)((1U << WD_TASK_NUM) - 1U))

/* 早启动窗口：PR=256 分频、RLR=4095 ⇒ 4095*256/32000 ≈ 33s（LSI 17~47kHz 实际 22~61s）。
 * 够覆盖 main() 里全部初始化（OLED 超时 + 参数/备份读 + 六路软启动 + 传感器标定）。 */
#define WD_EARLY_PR 0x07U
#define WD_EARLY_RLR 4095U

static EventGroupHandle_t s_eg = NULL;
static volatile uint8_t s_started;
static volatile uint8_t s_early;

/* 改 PR/RLR 之前要等 SR 里对应的"更新中"标志清零，否则新值会被丢掉 */
static void Iwdg_WaitIdle(uint32_t sr_mask) {
    uint32_t spin = 0U;

    while (((IWDG->SR & sr_mask) != 0U) && (spin < 100000U)) {
        spin++;
    }
}

void Watchdog_StartEarly(void) {
    if (s_started) {
        return;
    }
    s_early = 1U;
    s_started = 1U; /* 让 FeedRaw 从这一刻起就有效（心跳位还有任务报到，晚点再说） */

    IWDG->KR = 0x5555U; /* 解写保护 */
    Iwdg_WaitIdle(IWDG_SR_PVU | IWDG_SR_RVU);
    IWDG->PR = WD_EARLY_PR;
    IWDG->RLR = WD_EARLY_RLR;
    IWDG->KR = 0xAAAAU; /* 先装计数 */
    IWDG->KR = 0xCCCCU; /* 启动：之后再也关不掉 */
}

void Watchdog_Start(void) {
    if (s_eg == NULL) {
        s_eg = xEventGroupCreate();
    }

    /* 早启动过的话，这里把窗口收紧到 6s（下一次重装生效） */
    IWDG->KR = 0x5555U;
    Iwdg_WaitIdle(IWDG_SR_PVU | IWDG_SR_RVU);
    IWDG->PR = 0x04U;
    IWDG->RLR = 3000U;
    IWDG->KR = 0xAAAAU;
    if (!s_started) {
        s_started = 1U;
        IWDG->KR = 0xCCCCU;
    }
    s_early = 0U;

    /* 刚启动时大家还没跑满一圈，先把位全置上，给一个宽限期 */
    if (s_eg != NULL) {
        xEventGroupSetBits(s_eg, WD_ALL_BITS);
    }
}

void Watchdog_KeepAlive(uint8_t id) {
    if (!s_started || s_eg == NULL || id >= WD_TASK_NUM) {
        return;
    }
    xEventGroupSetBits(s_eg, (EventBits_t)(1U << id));
}

uint16_t Watchdog_OverdueMask(void) {
    if (!s_started || s_eg == NULL) {
        return 0U;
    }
    EventBits_t bits = xEventGroupGetBits(s_eg);
    return (uint16_t)(WD_ALL_BITS & ~bits);
}

uint8_t Watchdog_AllAlive(void) {
    return (Watchdog_OverdueMask() == 0U) ? 1U : 0U;
}

void Watchdog_FeedRaw(void) {
    if (!s_started) {
        return;
    }
    IWDG->KR = 0xAAAAU;
}

void Watchdog_Commit(void) {
    if (!s_started) {
        return;
    }
    /* 早启动阶段还没有任务心跳（s_eg 都没建），此时调用者只会是初始化流程，
     * 直接喂一口即可；等 WdTask 接管后 s_early 就清掉了。 */
    if (s_early) {
        IWDG->KR = 0xAAAAU;
        return;
    }
    /* 必须四个任务都报到过才清位；否则保持原状，让 IWDG 到点把板子复位，
     * 这样卡死的任务不会被"顺手喂一口"的代码掩盖掉。 */
    if (!Watchdog_AllAlive()) {
        return;
    }
    if (s_eg != NULL) {
        xEventGroupClearBits(s_eg, WD_ALL_BITS);
    }
    IWDG->KR = 0xAAAAU;
}

/* 复位原因：只看 RCC_CSR 的六个标志位，读之前先留快照再清（CSR 是全 1 清除） */
static const char *s_reset_cause = "POR";

void Watchdog_CaptureResetCause(void) {
    uint32_t csr = RCC->CSR;

    if ((csr & RCC_CSR_IWDGRSTF) != 0U) {
        s_reset_cause = "IWDG";
    } else if ((csr & RCC_CSR_WWDGRSTF) != 0U) {
        s_reset_cause = "WWDG";
    } else if ((csr & RCC_CSR_LPWRRSTF) != 0U) {
        s_reset_cause = "LPWR";
    } else if ((csr & RCC_CSR_SFTRSTF) != 0U) {
        s_reset_cause = "SW";
    } else if ((csr & RCC_CSR_PORRSTF) != 0U) {
        s_reset_cause = "POR";
    } else if ((csr & RCC_CSR_PINRSTF) != 0U) {
        s_reset_cause = "PIN";
    } else if ((csr & RCC_CSR_BORRSTF) != 0U) {
        s_reset_cause = "BOR";
    } else {
        s_reset_cause = "???";
    }
    RCC->CSR |= RCC_CSR_RMVF; /* 清标志，下一次上电才不会读到这次的残留 */
}

const char *Watchdog_ResetCauseStr(void) {
    return s_reset_cause;
}

#else /* !WATCHDOG_ENABLE -------------------------------------------------*/

void Watchdog_StartEarly(void) {
}

void Watchdog_CaptureResetCause(void) {
}

const char *Watchdog_ResetCauseStr(void) {
    return "off";
}
void Watchdog_Start(void) {
}
void Watchdog_KeepAlive(uint8_t id) {
    (void)id;
}
uint8_t Watchdog_AllAlive(void) {
    return 1U;
}
void Watchdog_FeedRaw(void) {
}
void Watchdog_Commit(void) {
}
uint16_t Watchdog_OverdueMask(void) {
    return 0U;
}

#endif /* WATCHDOG_ENABLE */
