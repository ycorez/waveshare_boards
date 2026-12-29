/*
 * SPDX-FileCopyrightText: 2026 Waveshare
 * SPDX-License-Identifier: Apache-2.0
 */

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_board_manager_includes.h"

#if __has_include(<esp_lcd_co6300.h>)
#define HAS_CO6300_LCD 1
#include "esp_lcd_co6300.h"
#endif  /* __has_include(<esp_lcd_co6300.h>) */

#if __has_include(<esp_lcd_touch_cst3530.h>)
#define HAS_CST3530_TOUCH 1
#include "esp_lcd_touch_cst3530.h"
#endif  /* __has_include(<esp_lcd_touch_cst3530.h>) */

static const char *TAG = "WS_P4_AMOLED_3_19_SETUP";

#define LCD_VCI_EN_GPIO GPIO_NUM_51
#define LCD_TP_RST_GPIO GPIO_NUM_49

#if defined(HAS_CO6300_LCD)
__attribute__((weak)) esp_err_t lcd_dsi_panel_factory_entry_t(
    esp_lcd_dsi_bus_handle_t dsi_handle,
    dev_display_lcd_config_t *lcd_cfg,
    dev_display_lcd_handles_t *lcd_handles)
{
    ESP_RETURN_ON_FALSE(dsi_handle && lcd_cfg && lcd_handles, ESP_ERR_INVALID_ARG, TAG,
                        "invalid DSI factory arguments");

    /* VCI_EN (GPIO51) is pulled high externally by R72 (10K). Explicitly
     * configure it as output and cycle LOW (60 ms) -> HIGH (50 ms) so the
     * CO6300 AMOLED panel always enters reset from a clean power-on state,
     * including after a soft reboot or when lcd_power_ctrl is skipped. */
    const gpio_config_t vci_cfg = {
        .pin_bit_mask = 1ULL << LCD_VCI_EN_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&vci_cfg), TAG, "Failed to configure LCD VCI_EN GPIO");
    gpio_set_level(LCD_VCI_EN_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(60));
    gpio_set_level(LCD_VCI_EN_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(50));

    /* Release TP_RST (GPIO49) HIGH after VCI_EN powers up so the on-cell
     * CST3530 touch controller ACKs dev_lcd_touch_sub_i2c's I2C probe. */
    const gpio_config_t tp_rst_cfg = {
        .pin_bit_mask = 1ULL << LCD_TP_RST_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&tp_rst_cfg), TAG, "Failed to configure TP_RST GPIO");
    gpio_set_level(LCD_TP_RST_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(20));

    co6300_vendor_config_t vendor_config = {
        .flags = {
            .use_mipi_interface = 1,
        },
        .mipi_config = {
            .dsi_bus = dsi_handle,
            .dpi_config = &lcd_cfg->sub_cfg.dsi.dpi_config,
        },
    };

    const esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = lcd_cfg->sub_cfg.dsi.reset_gpio_num,
        .rgb_ele_order = lcd_cfg->rgb_ele_order,
        .bits_per_pixel = lcd_cfg->bits_per_pixel,
        .data_endian = lcd_cfg->data_endian,
        .flags = {
            .reset_active_high = lcd_cfg->sub_cfg.dsi.reset_active_high,
        },
        .vendor_config = &vendor_config,
    };

    esp_err_t ret = esp_lcd_new_panel_co6300(lcd_handles->io_handle, &panel_config, &lcd_handles->panel_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create CO6300 panel: %s", esp_err_to_name(ret));
        return ret;
    }

    return ESP_OK;
}
#endif  /* defined(HAS_CO6300_LCD) */

#if defined(HAS_CST3530_TOUCH)
__attribute__((weak)) esp_err_t lcd_touch_factory_entry_t(
    const esp_lcd_panel_io_handle_t io,
    const esp_lcd_touch_config_t *touch_dev_config,
    esp_lcd_touch_handle_t *ret_touch)
{
    ESP_RETURN_ON_FALSE(io && touch_dev_config && ret_touch, ESP_ERR_INVALID_ARG, TAG,
                        "invalid touch factory arguments");

    /* Resolve the configured I2C peripheral name (falling back to i2c_master)
     * so downstream amends that rebind lcd_touch still find the right bus. */
    const char *i2c_name = "i2c_master";
    dev_lcd_touch_config_t *bmgr_touch_cfg = NULL;
    if (esp_board_manager_get_device_config(ESP_BOARD_DEVICE_NAME_LCD_TOUCH, (void **)&bmgr_touch_cfg) == ESP_OK &&
            bmgr_touch_cfg && bmgr_touch_cfg->sub_cfg.i2c.i2c_name && bmgr_touch_cfg->sub_cfg.i2c.i2c_name[0] != '\0') {
        i2c_name = bmgr_touch_cfg->sub_cfg.i2c.i2c_name;
    }

    /* waveshare/esp_lcd_touch_cst3530 bypasses esp_lcd_panel_io to issue 32-bit
     * commands directly on the I2C master bus passed via driver_data. */
    void *i2c_bus = NULL;
    esp_err_t ret = esp_board_periph_get_handle(i2c_name, &i2c_bus);
    if (ret != ESP_OK || !i2c_bus) {
        ESP_LOGE(TAG, "Failed to get %s handle: %s", i2c_name, esp_err_to_name(ret));
        return ret != ESP_OK ? ret : ESP_ERR_INVALID_STATE;
    }

    esp_lcd_touch_config_t cfg = *touch_dev_config;
    cfg.driver_data = i2c_bus;

    ret = esp_lcd_touch_new_i2c_cst3530(io, &cfg, ret_touch);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create CST3530 touch driver: %s", esp_err_to_name(ret));
        return ret;
    }

    /* TP_INT (GPIO2) has no external pull-up on the schematic, and
     * esp_lcd_touch_new_i2c_cst3530() calls gpio_reset_pin() when reconfiguring
     * the interrupt pin as input. Re-enable the internal pull-up. */
    if (cfg.int_gpio_num != GPIO_NUM_NC) {
        gpio_set_pull_mode(cfg.int_gpio_num, GPIO_PULLUP_ONLY);
    }

    return ESP_OK;
}
#endif  /* defined(HAS_CST3530_TOUCH) */
