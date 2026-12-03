#include "include/my_tasks.h"

#include "web_api/web_api_common.h"
#include "web_api/web_api_http.h"
#include "web_api/web_api_ota.h"
#include "web_api/web_api_ws.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"

namespace
{
    using robot::web_api::TAG;

    // ======================== Hardcoded SoftAP Configuration ========================
    // ESP32 broadcasts its own 2.4GHz WiFi hotspot (default gateway IP: 192.168.4.1).
#ifndef ROBOT_WIFI_SSID
#define ROBOT_WIFI_SSID "Robot"
#endif

#ifndef ROBOT_WIFI_PASS
#define ROBOT_WIFI_PASS "12345678"
#endif

    constexpr uint8_t WIFI_AP_CHANNEL = 6;
    constexpr uint8_t WIFI_AP_MAX_CONN = 4;

    void wifi_event_handler(void* /*arg*/, const esp_event_base_t event_base, const int32_t event_id,
                            void* /*event_data*/)
    {
        if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STACONNECTED)
        {
            ESP_LOGI(TAG, "Station joined SoftAP '%s'", ROBOT_WIFI_SSID);
        }
        else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STADISCONNECTED)
        {
            ESP_LOGI(TAG, "Station left SoftAP '%s'", ROBOT_WIFI_SSID);
        }
    }
}

bool robot::tasks::connect_wifi()
{
    // Confirm the running OTA partition on first boot after update to prevent bootloader rollback
    robot::web_api::mark_ota_partition_valid_if_needed();

    if (std::strlen(ROBOT_WIFI_SSID) == 0)
    {
        ESP_LOGW(TAG, "ROBOT_WIFI_SSID is empty, skipping SoftAP and web_api_task");
        return false;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t* ap_netif = esp_netif_create_default_wifi_ap();
    if (ap_netif == nullptr)
    {
        ESP_LOGE(TAG, "Failed to create default WiFi SoftAP netif");
        return false;
    }

    const wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&init_cfg) != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_wifi_init failed, skipping web_api_task");
        esp_netif_destroy_default_wifi(ap_netif);
        return false;
    }

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT,
        ESP_EVENT_ANY_ID,
        &wifi_event_handler,
        nullptr,
        nullptr
    ));

    wifi_config_t wifi_cfg{};
    const size_t ssid_len = std::min(std::strlen(ROBOT_WIFI_SSID), sizeof(wifi_cfg.ap.ssid) - 1);
    std::memcpy(wifi_cfg.ap.ssid, ROBOT_WIFI_SSID, ssid_len);
    wifi_cfg.ap.ssid_len = static_cast<uint8_t>(ssid_len);
    wifi_cfg.ap.channel = WIFI_AP_CHANNEL;
    wifi_cfg.ap.max_connection = WIFI_AP_MAX_CONN;
    wifi_cfg.ap.beacon_interval = 100;
    wifi_cfg.ap.dtim_period = 1;

    const size_t pass_len = std::strlen(ROBOT_WIFI_PASS);
    if (pass_len == 0)
    {
        wifi_cfg.ap.authmode = WIFI_AUTH_OPEN;
    }
    else if (pass_len < 8)
    {
        ESP_LOGW(TAG, "SoftAP password shorter than 8 chars; falling back to OPEN auth");
        wifi_cfg.ap.authmode = WIFI_AUTH_OPEN;
    }
    else
    {
        std::strncpy(reinterpret_cast<char*>(wifi_cfg.ap.password), ROBOT_WIFI_PASS, sizeof(wifi_cfg.ap.password) - 1);
        wifi_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
        wifi_cfg.ap.pmf_cfg.required = false;
    }

    if (esp_wifi_set_mode(WIFI_MODE_AP) != ESP_OK ||
        esp_wifi_set_config(WIFI_IF_AP, &wifi_cfg) != ESP_OK ||
        esp_wifi_start() != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to start SoftAP '%s', web_api_task will NOT start", ROBOT_WIFI_SSID);
        esp_wifi_deinit();
        esp_netif_destroy_default_wifi(ap_netif);
        return false;
    }

    // Use 20MHz bandwidth & zero modem sleep for clean direct-link RF stability and lowest latency
    esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW20);
    esp_wifi_set_ps(WIFI_PS_NONE);

    esp_netif_ip_info_t ip_info{};
    if (esp_netif_get_ip_info(ap_netif, &ip_info) == ESP_OK)
    {
        std::snprintf(robot::web_api::g_ip_addr_str, sizeof(robot::web_api::g_ip_addr_str), IPSTR, IP2STR(&ip_info.ip));
    }

    ESP_LOGI(TAG, "SoftAP '%s' started! Connect laptop WiFi and open gateway IP: %s", ROBOT_WIFI_SSID,
             robot::web_api::g_ip_addr_str);
    return true;
}

[[noreturn]] void robot::tasks::web_api_task(void* pvParameter)
{
    auto* sharing_context = static_cast<sharing_contents*>(pvParameter);

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 8192;
    config.task_priority = WEB_API_TASK_PRIORITY;
    config.core_id = 1; // Pin httpd to Core 1 so Core 0 stays dedicated to ControllerTask
    config.max_open_sockets = 7;
    config.max_uri_handlers = 24;
    config.lru_purge_enable = true;
    config.recv_wait_timeout = 10;
    config.send_wait_timeout = 5;
    config.uri_match_fn = httpd_uri_match_wildcard;

    httpd_handle_t server = nullptr;
    const esp_err_t start_err = httpd_start(&server, &config);
    if (start_err == ESP_OK)
    {
        robot::web_api::g_httpd_server = server;

        ESP_ERROR_CHECK(robot::web_api::register_ws_routes(server, sharing_context));
        ESP_ERROR_CHECK(robot::web_api::register_http_routes(server, sharing_context));
        ESP_ERROR_CHECK(robot::web_api::register_ota_routes(server));

        ESP_LOGI(TAG, "WebSocket & REST server started at ws://%s/ws", robot::web_api::g_ip_addr_str);
    }
    else
    {
        ESP_LOGE(TAG, "Failed to start HTTP/WS server: %s", esp_err_to_name(start_err));
    }

    while (true)
    {
        if (robot::web_api::g_pending_reboot.load())
        {
            // Allow HTTP 200 response TCP packets to flush before rebooting into new firmware
            vTaskDelay(pdMS_TO_TICKS(800));
            ESP_LOGI(TAG, "Rebooting into updated OTA firmware...");
            esp_restart();
        }

        robot::web_api::schedule_ws_broadcast(robot::web_api::g_httpd_server, sharing_context);
        vTaskDelay(pdMS_TO_TICKS(robot::web_api::get_ws_interval_ms()));
    }
}
