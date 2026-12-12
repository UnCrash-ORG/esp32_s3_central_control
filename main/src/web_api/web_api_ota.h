#ifndef ROBOT_WEB_API_OTA_H
#define ROBOT_WEB_API_OTA_H

#include "esp_err.h"
#include "esp_http_server.h"

namespace robot::web_api
{
    // Confirm the running OTA partition on first boot after update to prevent bootloader rollback
    void mark_ota_partition_valid_if_needed();

    // Register POST /api/ota handler
    esp_err_t register_ota_routes(httpd_handle_t server);
}

#endif // ROBOT_WEB_API_OTA_H
