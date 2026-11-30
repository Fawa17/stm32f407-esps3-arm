// app_main.c：只做启动编排，具体逻辑在下面的模块里
#include <stdbool.h>

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "app_config.h"
#include "arm_ik.h"
#include "arm_state.h"
#include "stm32_link.h"
#include "web_server.h"
#include "wifi_mgr.h"

static const char *TAG = "arm";

void app_main(void) {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    mirror_load(); /* 上次用 /api/mirror 定的关节方向 */

    arm_state_init(); /* 姿态锁、升级标志、插补队列 */
    link_init();
    xTaskCreate(line_task, "line", 4096, NULL, 4, NULL); /* 笛卡尔直线插补 */

    wifi_start();
    start_http();

    xTaskCreate(discovery_task, "discover", 3072, NULL, 3, NULL);
#if WIFI_FALLBACK_AP && AP_ALWAYS
    start_ap_fallback(); /* 排查模式：不等 STA 失败，直接开热点 */
#endif

    ESP_LOGI(TAG, "ready  fw=%s  几何: D1=%.2f A1=%.2f A2=%.2f A3=%.2f", FW_TAG, (double)ARM_D1,
             (double)ARM_A1, (double)ARM_A2, (double)ARM_A3);

    /* 开机握手：STM32 那边上电要 1 秒多才配好串口，只发一次很可能丢在空气里。
     * 连发三次（间隔 1.2 秒），期间 s_mode 保持 -1，网页显示"未知"而不是乱猜。 */
    for (int attempt = 0; attempt < 3; attempt++) {
        vTaskDelay(pdMS_TO_TICKS(attempt == 0 ? 300 : 1200));
        link_send("H,1");
        link_send("M,%d", DEFAULT_MODE);
        if (attempt == 0) {
            link_send("G,1"); /* 上电先把夹爪合上 */
        }
        link_send("Q");
    }

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        int ang[6];
        state_get_pose(ang, NULL);
        ESP_LOGI(TAG, "ip=%s mode=%d link=%d angles=%d/%d/%d/%d/%d/%d", cur_ip_str(), (int)s_mode,
                 link_ok() ? 1 : 0, ang[0], ang[1], ang[2], ang[3], ang[4], ang[5]);
    }
}
