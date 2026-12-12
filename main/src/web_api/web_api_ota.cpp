#include "web_api_ota.h"
#include "web_api_common.h"

#include <cstdio>
#include <memory>

#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_ota_ops.h"

namespace robot::web_api
{
    namespace
    {
        constexpr uint8_t ESP_APP_IMAGE_MAGIC = 0xE9;
        constexpr size_t OTA_RECV_BUF_SIZE = 4096;
        constexpr int OTA_MAX_TIMEOUT_RETRIES = 3;

        // POST /api/ota : Stream raw .bin firmware image (application/octet-stream) to next OTA slot
        esp_err_t post_ota_handler(httpd_req_t* req)
        {
            bool expected = false;
            if (!g_ota_in_progress.compare_exchange_strong(expected, true))
            {
                return send_json_error(req, "409 Conflict", "OTA update already in progress");
            }

            struct OtaGuard
            {
                ~OtaGuard() { g_ota_in_progress.store(false); }
            } guard;

            const esp_partition_t* update_partition = esp_ota_get_next_update_partition(nullptr);
            if (update_partition == nullptr)
            {
                return send_json_error(req, "500 Internal Server Error", "No OTA partition available");
            }

            if (req->content_len <= sizeof(esp_app_desc_t))
            {
                return send_json_error(req, "400 Bad Request", "Firmware binary is empty or too small");
            }
            if (req->content_len > update_partition->size)
            {
                return send_json_error(req, "413 Content Too Large", "Firmware exceeds OTA partition size");
            }

            ESP_LOGI(
                TAG,
                "Starting OTA update to partition '%s' (offset 0x%lx, image size %u bytes)",
                update_partition->label,
                static_cast<unsigned long>(update_partition->address),
                static_cast<unsigned>(req->content_len)
            );

            auto buf = std::make_unique<char[]>(OTA_RECV_BUF_SIZE);
            esp_ota_handle_t ota_handle = 0;
            bool ota_begun = false;
            size_t total_received = 0;
            int timeout_retries = 0;

            while (total_received < req->content_len)
            {
                const size_t remaining = req->content_len - total_received;
                const size_t to_read = (remaining < OTA_RECV_BUF_SIZE) ? remaining : OTA_RECV_BUF_SIZE;
                const int received = httpd_req_recv(req, buf.get(), to_read);

                if (received <= 0)
                {
                    if (received == HTTPD_SOCK_ERR_TIMEOUT && ++timeout_retries <= OTA_MAX_TIMEOUT_RETRIES)
                    {
                        continue;
                    }
                    if (ota_begun) esp_ota_abort(ota_handle);
                    ESP_LOGE(TAG, "OTA socket receive failed at %u / %u bytes", static_cast<unsigned>(total_received),
                             static_cast<unsigned>(req->content_len));
                    return send_json_error(req, "408 Request Timeout", "OTA transfer interrupted");
                }
                timeout_retries = 0;

                if (!ota_begun)
                {
                    if (static_cast<uint8_t>(buf[0]) != ESP_APP_IMAGE_MAGIC)
                    {
                        ESP_LOGE(TAG, "Invalid firmware magic byte: 0x%02X (expected 0xE9)",
                                 static_cast<uint8_t>(buf[0]));
                        return send_json_error(req, "400 Bad Request",
                                               "Invalid ESP32 firmware .bin header (magic != 0xE9)");
                    }
                    const esp_err_t err = esp_ota_begin(update_partition, OTA_WITH_SEQUENTIAL_WRITES, &ota_handle);
                    if (err != ESP_OK)
                    {
                        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
                        return send_json_error(req, "500 Internal Server Error", "esp_ota_begin failed");
                    }
                    ota_begun = true;
                }

                const esp_err_t write_err = esp_ota_write(ota_handle, buf.get(), static_cast<size_t>(received));
                if (write_err != ESP_OK)
                {
                    esp_ota_abort(ota_handle);
                    ESP_LOGE(TAG, "esp_ota_write failed: %s", esp_err_to_name(write_err));
                    return send_json_error(req, "500 Internal Server Error", "esp_ota_write failed");
                }

                total_received += static_cast<size_t>(received);
            }

            esp_err_t err = esp_ota_end(ota_handle);
            if (err != ESP_OK)
            {
                ESP_LOGE(TAG, "esp_ota_end validation failed: %s", esp_err_to_name(err));
                return send_json_error(req, "400 Bad Request", "Firmware validation failed in esp_ota_end");
            }

            err = esp_ota_set_boot_partition(update_partition);
            if (err != ESP_OK)
            {
                ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
                return send_json_error(req, "500 Internal Server Error", "Failed to set new boot partition");
            }

            ESP_LOGI(TAG, "OTA update complete (%u bytes written to '%s'). Scheduling reboot...",
                     static_cast<unsigned>(total_received), update_partition->label);

            char resp[192]{};
            std::snprintf(
                resp,
                sizeof(resp),
                R"({"ok":true,"partition":"%s","bytes":%u,"message":"OTA success, rebooting"})",
                update_partition->label,
                static_cast<unsigned>(total_received)
            );
            const esp_err_t send_err = send_json_response(req, "200 OK", resp);
            g_pending_reboot.store(true);
            return send_err;
        }
    }

    void mark_ota_partition_valid_if_needed()
    {
        const esp_partition_t* running = esp_ota_get_running_partition();
        esp_ota_img_states_t ota_state{};
        if (running != nullptr && esp_ota_get_state_partition(running, &ota_state) == ESP_OK)
        {
            if (ota_state == ESP_OTA_IMG_PENDING_VERIFY)
            {
                ESP_LOGI(TAG, "OTA pending verify on '%s', marking app valid", running->label);
                esp_ota_mark_app_valid_cancel_rollback();
            }
        }
    }

    esp_err_t register_ota_routes(httpd_handle_t server)
    {
        const httpd_uri_t ota_route = {
            .uri = "/api/ota",
            .method = HTTP_POST,
            .handler = post_ota_handler,
            .user_ctx = nullptr,
        };
        return httpd_register_uri_handler(server, &ota_route);
    }
}
