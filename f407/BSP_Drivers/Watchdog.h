/*
 * Watchdog.h - 独立看门狗 + 任务心跳
 *
 * 喂狗拆成两个动作，别混用：
 *   Watchdog_FeedRaw()  只写 IWDG->KR，不动心跳状态。给擦除扇区、写备份这类
 *                       长时间阻塞的代码用 —— 它们本来就不在任务调度里跑，
 *                       不能代表"所有任务都活过一轮"。
 *   Watchdog_Commit()   先看四个任务是不是都报到过，齐了才清位并喂狗。
 *                       只有 wdTask 应该调用它。
 */

#ifndef __WATCHDOG_H
#define __WATCHDOG_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 调试开关：0 = 完全不启用（所有函数变空操作） */
#define WATCHDOG_ENABLE 1

/* 任务编号（与 freertos.c 里的报到调用一一对应） */
#define WD_TASK_ARM 0U
#define WD_TASK_GESTURE 1U
#define WD_TASK_NET 2U
#define WD_TASK_OLED 3U
#define WD_TASK_NUM 4U

/** 上电就启动 IWDG（约 33s 超时），覆盖 main() 里调度器启动之前的全部初始化。
 *  WdTask 跑起来以后再调 Watchdog_Start() 把窗口收紧到 6s 并接管心跳。
 *  不先开这一段的话，"上电到 WdTask 第一次跑"之间死机会永远没人复位。 */
void Watchdog_StartEarly(void);

/** 启动 IWDG（约 6s 超时）。重复调用无副作用，只有第一次生效 */
void Watchdog_Start(void);

/** 某任务报到（每跑完一圈调用一次） */
void Watchdog_KeepAlive(uint8_t id);

/** 四个任务是否都在期限内报到过 */
uint8_t Watchdog_AllAlive(void);

/** 当前各任务的"超期"位图，bit=1 表示该任务超期（调试/上屏用） */
uint16_t Watchdog_OverdueMask(void);

/** 只喂硬件狗，不清心跳位：长时间阻塞的擦/写操作用 */
void Watchdog_FeedRaw(void);

/** 心跳全齐 → 清位 → 喂狗；不齐则保持原样，让 IWDG 到点复位 */
void Watchdog_Commit(void);

/** 上电第一件事调用：读 RCC_CSR 记下这次复位的原因，然后清标志。
 *  上屏用 —— "手臂自己动"如果是复位循环造成的，屏上会一直显示 IWDG。 */
void Watchdog_CaptureResetCause(void);

/** 上次复位原因（短字符串，直接上屏）：POR / PIN / BOR / IWDG / WWDG / SW / LPWR */
const char *Watchdog_ResetCauseStr(void);

#ifdef __cplusplus
}
#endif

#endif /* __WATCHDOG_H */
