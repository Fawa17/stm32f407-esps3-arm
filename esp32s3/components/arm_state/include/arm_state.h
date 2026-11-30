#pragma once

#include <stdbool.h>
#include <stdint.h>

/* 跨模块共享状态。写的时候走 state_set_pose()，不要直接改，否则 h_state 可能读到
 * "前三个关节新、后三个旧" 的姿态快照。 */
extern volatile int s_mode;       /* -1 = 未知，0 = 体感，1 = 远程 */
extern volatile int s_mode_valid; /* 1 = s_mode 来自 STM32 的 ST/ST2 回报 */
extern volatile int s_desired_mode;
extern volatile int s_angles[6];
extern float s_model[6];
extern int s_mirror;
extern volatile int s_line_err;
extern float s_cart_xyz[3];
extern bool s_cart_valid;

void arm_state_init(void);

/* 姿态快照：一次拷 6 个整数 + 6 个浮点，内部持锁；两个参数都可以给 NULL */
void state_get_pose(int angles[6], float model[6]);
void state_set_pose(const int angles[6], const float model[6]);

/* 升级中标志：httpd 置位，心跳和运动接口只读 */
void arm_updating_set(bool on);
bool arm_updating(void);

/* 直线插补请求：长度 1 的队列 + 任务通知，新请求天然覆盖旧的 */
bool line_submit(const float from[3], const float to[3], float pitch, bool auto_tool, int ms);
void line_cancel(void);

void apply_mirror(int angles[6]);
void apply_mirror_f(float angles_f[6]);
void mirror_save(void);
void mirror_load(void);
void pose_send(const int logic[6], int ms);
void pose_send_f(const float logic[6], int ms);
void cmd_pose(const int angles_in[6], int ms);
void line_task(void *arg);
