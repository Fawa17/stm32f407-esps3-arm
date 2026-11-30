// arm_state.c：关节目标、镜像换算、直线插补与共享状态
//
// 这里的变量是三个任务共用的：link_rx 解析回执写、httpd 处理请求写、line 任务写，
// 而 /api/state 要把它们拼成一份 JSON。所以姿态一律用 state_get_pose/state_set_pose
// 读写（内部一把短锁，临界区只有十几个字节的拷贝）。

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "nvs.h"

#include "app_config.h"
#include "arm_ik.h"
#include "arm_state.h"
#include "arm_bus.h"

static const char *TAG = "arm";

/* 姿态快照锁 */
static SemaphoreHandle_t s_pose_lock = NULL;
/* 升级中标志（一个写者，多个读者，正是事件组的用法） */
static EventGroupHandle_t s_eg = NULL;
/* 直线插补请求队列：长度 1，"只留最新"是队列本身保证的 */
static QueueHandle_t s_line_q = NULL;
static TaskHandle_t s_line_task_h = NULL;

typedef struct {
    float from[3];
    float to[3];
    float pitch;
    bool auto_tool;
    int ms;
} line_req_t;

volatile int s_mode = -1;      /* -1 = 还没确认，等 STM32 的 ST/ST2 回来再填 */
volatile int s_mode_valid = 0; /* 0 = s_mode 是猜的，1 = STM32 亲口说的 */
volatile int s_desired_mode = DEFAULT_MODE;
volatile int s_angles[6] = {90, 90, 90, 90, 90, GRIP_CLOSE_DEG};
float s_model[6] = {90.0f, 90.0f, 90.0f, 90.0f, 90.0f, 25.0f};
int s_mirror = 7;
volatile int s_line_err = 0;
float s_cart_xyz[3];
bool s_cart_valid = false;

void arm_state_init(void) {
    if (s_pose_lock == NULL) {
        s_pose_lock = xSemaphoreCreateMutex();
    }
    if (s_eg == NULL) {
        s_eg = xEventGroupCreate();
    }
    if (s_line_q == NULL) {
        s_line_q = xQueueCreate(1, sizeof(line_req_t));
    }
}

void state_get_pose(int angles[6], float model[6]) {
    if (s_pose_lock != NULL) {
        xSemaphoreTake(s_pose_lock, portMAX_DELAY);
    }
    if (angles != NULL) {
        for (int i = 0; i < 6; i++) {
            angles[i] = s_angles[i];
        }
    }
    if (model != NULL) {
        for (int i = 0; i < 6; i++) {
            model[i] = s_model[i];
        }
    }
    if (s_pose_lock != NULL) {
        xSemaphoreGive(s_pose_lock);
    }
}

void state_set_pose(const int angles[6], const float model[6]) {
    if (s_pose_lock != NULL) {
        xSemaphoreTake(s_pose_lock, portMAX_DELAY);
    }
    if (angles != NULL) {
        for (int i = 0; i < 6; i++) {
            s_angles[i] = angles[i];
        }
    }
    if (model != NULL) {
        for (int i = 0; i < 6; i++) {
            s_model[i] = model[i];
        }
    }
    if (s_pose_lock != NULL) {
        xSemaphoreGive(s_pose_lock);
    }
}

void arm_updating_set(bool on) {
    if (s_eg == NULL) {
        return;
    }
    if (on) {
        xEventGroupSetBits(s_eg, 1U << 0);
    } else {
        xEventGroupClearBits(s_eg, 1U << 0);
    }
}

bool arm_updating(void) {
    if (s_eg == NULL) {
        return false;
    }
    return (xEventGroupGetBits(s_eg) & (1U << 0)) != 0U;
}

bool line_submit(const float from[3], const float to[3], float pitch, bool auto_tool, int ms) {
    if (s_line_q == NULL) {
        return false;
    }
    line_req_t req;
    for (int i = 0; i < 3; i++) {
        req.from[i] = from[i];
        req.to[i] = to[i];
    }
    req.pitch = pitch;
    req.auto_tool = auto_tool;
    req.ms = ms;
    s_line_err = 0;
    xQueueOverwrite(s_line_q, &req);
    if (s_line_task_h != NULL) {
        xTaskNotifyGive(s_line_task_h);
    }
    return true;
}

void line_cancel(void) {
    if (s_line_task_h != NULL) {
        xTaskNotifyGive(s_line_task_h);
    }
}

void apply_mirror(int angles[6]) {
    for (int i = 0; i < 5; i++) {
        if (s_mirror & (1 << i)) {
            angles[i] = 180 - angles[i];
        }
    }
}

void apply_mirror_f(float angles_f[6]) {
    if (s_mirror == 0) {
        return;
    }
    for (int i = 0; i < 5; i++) {
        if (s_mirror & (1 << i)) {
            angles_f[i] = 180.0f - angles_f[i];
        }
    }
}

void mirror_save(void) {
    nvs_handle_t h;
    if (nvs_open("arm", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "mirror", (uint8_t)s_mirror);
        nvs_commit(h);
        nvs_close(h);
    }
}

void mirror_load(void) {
    nvs_handle_t h;
    if (nvs_open("arm", NVS_READONLY, &h) == ESP_OK) {
        uint8_t mirror_bits = 0;
        if (nvs_get_u8(h, "mirror", &mirror_bits) == ESP_OK) {
            s_mirror = mirror_bits;
        }
        nvs_close(h);
    }
}

void pose_send(const int logic[6], int ms) {
    char buf[80];
    int angles[6];
    int cur[6];
    for (int i = 0; i < 6; i++) {
        angles[i] = logic[i];
    }
    apply_mirror(angles); /* 只在这里产生"线上角"，下发到 STM32 */

    state_get_pose(cur, NULL);
    if (ms <= 0) {
        int tmax = 60;
        for (int i = 0; i < 6; i++) {
            int delta = logic[i] - cur[i]; /* 逻辑角对逻辑角 */
            int sp = (i == 5) ? GRIP_SPEED_DPS : JOINT_SPEED_DPS;
            int t_need = (delta < 0 ? -delta : delta) * 1000 / sp;
            if (t_need > tmax) {
                tmax = t_need;
            }
        }
        if (tmax > 1500) {
            tmax = 1500;
        }
        ms = tmax;
    }
    if (ms > 0) {
        snprintf(buf, sizeof(buf), "P,%d,%d,%d,%d,%d,%d,%d", angles[0], angles[1], angles[2],
                 angles[3], angles[4], angles[5], ms);
    } else {
        snprintf(buf, sizeof(buf), "P,%d,%d,%d,%d,%d,%d", angles[0], angles[1], angles[2],
                 angles[3], angles[4], angles[5]);
    }
    link_pend_track(buf); /* 没收到 OK 就自动重发 */
    link_send("%s", buf);

    /* 两条真相源都只存逻辑角：镜像结果算完就扔，绝不回写 */
    {
        float model[6];
        for (int i = 0; i < 6; i++) {
            model[i] = (float)logic[i];
        }
        state_set_pose(logic, model);
    }
}

void pose_send_f(const float logic[6], int ms) {
    char buf[128];
    int angles[6];
    float angles_f[6];
    int cur[6];
    for (int i = 0; i < 6; i++) {
        angles_f[i] = logic[i];
        if (angles_f[i] < 0.0f) {
            angles_f[i] = 0.0f;
        }
        if (angles_f[i] > 180.0f) {
            angles_f[i] = 180.0f;
        }
        angles[i] = (int)(angles_f[i] + 0.5f);
    }
    state_get_pose(cur, NULL);
    if (ms <= 0) {
        int tmax = 60;
        for (int i = 0; i < 6; i++) {
            float delta = angles_f[i] - (float)cur[i]; /* 逻辑角对逻辑角 */
            float delta_abs = delta < 0 ? -delta : delta;
            float sp = (i == 5) ? (float)GRIP_SPEED_DPS : (float)JOINT_SPEED_DPS;
            int t_need = (int)(delta_abs * 1000.0f / sp);
            if (t_need > tmax) {
                tmax = t_need;
            }
        }
        if (tmax > 1500) {
            tmax = 1500;
        }
        ms = tmax;
    }
    apply_mirror_f(angles_f); /* 镜像只在这里做一次 */

    snprintf(buf, sizeof(buf), "P,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d", angles_f[0], angles_f[1],
             angles_f[2], angles_f[3], angles_f[4], angles_f[5], ms);
    link_pend_track(buf);
    link_send("%s", buf);
    state_set_pose(angles, logic);
}

void cmd_pose(const int angles_in[6], int ms) {
    int angles[6];
    float model[6];
    for (int i = 0; i < 6; i++) {
        angles[i] = angles_in[i];
        if (angles[i] < 0 || angles[i] > 180) {
            return;
        }
        model[i] = (float)angles[i];
    }
    line_cancel(); /* 人手动介入时，自动轨迹让路 */

    /* 记下镜像前的"模型姿态"：IK 就近择优要用它，否则每换一个点都可能换一组解 */
    state_set_pose(angles, model);

    /* 注意：镜像换算在 pose_send 内部做，这里千万不能再 apply_mirror 一次 */
    /*
     * 只"希望"切到远程，不自己把 s_mode 改成 1：
     * 这一帧 M,1 可能丢，改了就等于伪造了 STM32 的回执，
     * link_hb_task 再也不会补发，网页显示远程、实际还在体感。
     */
    if (s_mode != 1) {
        link_pend_track("M,1");
        link_send("M,1");
    }
    s_desired_mode = 1; /* 发了姿态命令就说明想用网络控制 */

    pose_send(angles, ms);
}

void line_task(void *arg) {
    (void)arg;
    s_line_task_h = xTaskGetCurrentTaskHandle();
    for (;;) {
        line_req_t req;
        if (s_line_q == NULL || xQueueReceive(s_line_q, &req, portMAX_DELAY) != pdTRUE) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        /* 进队时为了叫醒任务留下过通知，先清掉，否则第一拍会立刻"被打断" */
        xTaskNotifyWait(0, 0xFFFFFFFF, NULL, 0);

        int steps = req.ms / LINE_STEP_MS;
        if (steps < 1) {
            steps = 1;
        }
        bool ok = true;
        bool cut = false;
        for (int step = 1; step <= steps; step++) {
            float ratio = (float)step / (float)steps;
            float x = req.from[0] + (req.to[0] - req.from[0]) * ratio;
            float y = req.from[1] + (req.to[1] - req.from[1]) * ratio;
            float z = req.from[2] + (req.to[2] - req.from[2]) * ratio;

            float model_now[6];
            int cur[6];
            state_get_pose(cur, model_now);

            ArmIKResult r;
            if (!ArmIK_SolveEx(x, y, z, req.pitch, req.auto_tool, model_now, &r) || !r.ok) {
                s_line_err = 1;
                ok = false;
                break;
            }
            /* 保留 0.1°：整度下发时 40cm 外的末端误差就有 0.7cm/度，直线会变成折线 */
            float fs[6];
            for (int i = 0; i < 4; i++) {
                float servo_deg = r.servo[i];
                fs[i] = servo_deg < 0.0f ? 0.0f : (servo_deg > 180.0f ? 180.0f : servo_deg);
            }
            fs[4] = (float)cur[4];
            fs[5] = (float)cur[5];

            if (s_mode != 1) {
                link_pend_track("M,1");
                link_send("M,1");
            }
            s_desired_mode = 1;
            pose_send_f(fs, LINE_STEP_MS);

            /* 下一拍；期间有任何手动命令都会给本任务发通知，立刻让路 */
            if (xTaskNotifyWait(0, 0xFFFFFFFF, NULL, pdMS_TO_TICKS(LINE_STEP_MS)) == pdTRUE) {
                cut = true;
                break;
            }
        }
        if (!cut && ok) {
            s_cart_xyz[0] = req.to[0];
            s_cart_xyz[1] = req.to[1];
            s_cart_xyz[2] = req.to[2];
            s_cart_valid = true;
            ESP_LOGI(TAG, "直线插补到位");
        } else if (!cut) {
            ESP_LOGW(TAG, "直线插补中途无解已停止");
        }
    }
}
