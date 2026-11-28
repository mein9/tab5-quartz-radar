// Tab5 Wideband Quartz Crystal Radar — Full-Span RTL-SDR Blog V4 (24-1766 MHz)
// Polar Emitter Radar, Sub-Bin Parabolic CFO Crystal Tracker & Live Audio Monitor.
// Works standalone AND under M5Launcher OTA slots.

#include <M5Unified.h>

#include "esp_app_format.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "kbd.h"
#include "radar_engine.h"
#include "ui.h"

static const char *TAG = "tab5_qradar";

static void handle_m5launcher_handover() {
    uint8_t launcher_init = 0xFF;
    nvs_handle_t l;
    if (nvs_open("launcher", NVS_READONLY, &l) == ESP_OK) {
        nvs_get_u8(l, "init", &launcher_init);
        nvs_close(l);
    }
    if (launcher_init == 1 && nvs_open("launcher", NVS_READWRITE, &l) == ESP_OK) {
        nvs_set_u8(l, "init", 0);
        nvs_commit(l);
        nvs_close(l);
    }
    const int reason = (int)esp_rom_get_reset_reason(0);
    if (reason != 1 || launcher_init != 0) return;

    const esp_partition_t *running = esp_ota_get_running_partition();
    if (!running || running->subtype < ESP_PARTITION_SUBTYPE_APP_OTA_MIN ||
        running->subtype >= ESP_PARTITION_SUBTYPE_APP_OTA_MAX) {
        return;
    }
    const esp_partition_t *launcher =
        esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, nullptr);
    esp_app_desc_t desc;
    if (!launcher || esp_ota_get_partition_description(launcher, &desc) != ESP_OK) return;

    ESP_LOGI(TAG, "Cold power-on in OTA slot: handing over to M5Launcher (%s)", desc.project_name);
    if (esp_ota_set_boot_partition(launcher) == ESP_OK) esp_restart();
}

extern "C" void app_main(void) {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS unavailable (%s), continuing without erasing shared NVS", esp_err_to_name(err));
    }

    handle_m5launcher_handover();

    auto cfg = M5.config();
    cfg.internal_imu = false;
    cfg.internal_spk = true;
    cfg.internal_mic = false;
    M5.begin(cfg);

    ESP_LOGI(TAG, "Tab5 Quartz Radar starting — display %dx%d",
             (int)M5.Display.width(), (int)M5.Display.height());

    radar_usb_power_init();
    radar_engine_start();
    kbd_start();
    ui_init();

    for (;;) {
        ui_tick();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
