/*
 * SPDX-FileCopyrightText: 2026 Waveshare
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_board_manager_includes.h"
#if __has_include(<esp_lcd_hi8561.h>)
#define HAS_HI8561_LCD 1
#include "esp_lcd_hi8561.h"
#endif  /* __has_include(<esp_lcd_hi8561.h>) */
#if __has_include(<esp_lcd_touch_hi8561.h>)
#define HAS_HI8561_TOUCH 1
#include "esp_lcd_touch_hi8561.h"
#endif  /* __has_include(<esp_lcd_touch_hi8561.h>) */

static const char *TAG = "WS_P4_4_05_SETUP_DEVICE";

#define HI8561_TOUCH_INFO_START_ADDR 0x20011008

#if defined(HAS_HI8561_LCD)
__attribute__((weak)) esp_err_t lcd_dsi_panel_factory_entry_t(esp_lcd_dsi_bus_handle_t dsi_handle, dev_display_lcd_config_t *lcd_cfg, dev_display_lcd_handles_t *lcd_handles)
{
    hi8561_vendor_config_t vendor_config = {
        .mipi_config = {
            .dsi_bus = dsi_handle,
            .dpi_config = &lcd_cfg->sub_cfg.dsi.dpi_config,
        },
    };

    esp_lcd_panel_dev_config_t lcd_dev_config = {
        .reset_gpio_num = lcd_cfg->sub_cfg.dsi.reset_gpio_num,
        .rgb_ele_order = lcd_cfg->rgb_ele_order,
        .bits_per_pixel = lcd_cfg->bits_per_pixel,
        .data_endian = lcd_cfg->data_endian,
        .flags = {
            .reset_active_high = lcd_cfg->sub_cfg.dsi.reset_active_high,
        },
        .vendor_config = &vendor_config,
    };

    esp_err_t ret = esp_lcd_new_panel_hi8561(lcd_handles->io_handle, &lcd_dev_config, &lcd_handles->panel_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create hi8561 panel: %s", esp_err_to_name(ret));
        return ESP_FAIL;
    }

    return ESP_OK;
}
#endif  /* defined(HAS_HI8561_LCD) */

#if defined(HAS_HI8561_TOUCH)
static esp_err_t (*s_hi8561_orig_del)(esp_lcd_touch_handle_t tp) = NULL;

static esp_err_t hi8561_touch_del_wrapper(esp_lcd_touch_handle_t tp)
{
    i2c_master_dev_handle_t tp_i2c_dev = tp ? (i2c_master_dev_handle_t)tp->config.user_data : NULL;
    esp_err_t ret = s_hi8561_orig_del ? s_hi8561_orig_del(tp) : ESP_OK;
    if (tp_i2c_dev) {
        esp_err_t rm_ret = i2c_master_bus_rm_device(tp_i2c_dev);
        if (ret == ESP_OK && rm_ret != ESP_OK) {
            ret = rm_ret;
        }
    }
    return ret;
}

__attribute__((weak)) esp_err_t lcd_touch_factory_entry_t(const esp_lcd_panel_io_handle_t io, const esp_lcd_touch_config_t *touch_dev_config, esp_lcd_touch_handle_t *ret_touch)
{
    void *i2c_bus = NULL;
    esp_err_t ret = esp_board_periph_get_handle("i2c_master", &i2c_bus);
    if (ret != ESP_OK || !i2c_bus) {
        ESP_LOGE(TAG, "Failed to get i2c_master handle: %s", esp_err_to_name(ret));
        return ret != ESP_OK ? ret : ESP_ERR_INVALID_STATE;
    }

    uint16_t dev_addr_7bit = ESP_LCD_TOUCH_IO_I2C_HI8561_ADDRESS;
    uint32_t scl_speed_hz = 100000;
    dev_lcd_touch_config_t *bmgr_touch_cfg = NULL;
    if (esp_board_manager_get_device_config(ESP_BOARD_DEVICE_NAME_LCD_TOUCH, (void **)&bmgr_touch_cfg) == ESP_OK && bmgr_touch_cfg) {
        if (bmgr_touch_cfg->sub_cfg.i2c.i2c_addr_count > 0 && bmgr_touch_cfg->sub_cfg.i2c.i2c_addr[0] != 0) {
            dev_addr_7bit = (uint16_t)(bmgr_touch_cfg->sub_cfg.i2c.i2c_addr[0] >> 1);
        }
        if (bmgr_touch_cfg->sub_cfg.i2c.io_i2c_config.scl_speed_hz > 0) {
            scl_speed_hz = bmgr_touch_cfg->sub_cfg.i2c.io_i2c_config.scl_speed_hz;
        }
    }

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = dev_addr_7bit,
        .scl_speed_hz = scl_speed_hz,
    };
    i2c_master_dev_handle_t tp_i2c_dev = NULL;
    ret = i2c_master_bus_add_device((i2c_master_bus_handle_t)i2c_bus, &dev_cfg, &tp_i2c_dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add HI8561 touch I2C device: %s", esp_err_to_name(ret));
        return ret;
    }

    static const esp_lcd_touch_io_hi8561_config_t tp_hi8561_config = {
        .dev_addr = ESP_LCD_TOUCH_IO_I2C_HI8561_ADDRESS,
        .touch_info_start_address = HI8561_TOUCH_INFO_START_ADDR,
    };
    esp_lcd_touch_config_t cfg = *touch_dev_config;
    cfg.driver_data = (void *)&tp_hi8561_config;
    cfg.user_data = tp_i2c_dev;

    ret = esp_lcd_touch_new_i2c_hi8561(io, &cfg, ret_touch);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create hi8561 touch driver: %s", esp_err_to_name(ret));
        i2c_master_bus_rm_device(tp_i2c_dev);
        return ret;
    }

    if (*ret_touch && (*ret_touch)->del != hi8561_touch_del_wrapper) {
        s_hi8561_orig_del = (*ret_touch)->del;
        (*ret_touch)->del = hi8561_touch_del_wrapper;
    }

    return ESP_OK;
}
#endif  /* defined(HAS_HI8561_TOUCH) */
