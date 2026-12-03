#ifndef ROBOT_WEB_API_WS_H
#define ROBOT_WEB_API_WS_H

#include "include/my_tasks.h"

#include <cstdint>

#include "esp_err.h"
#include "esp_http_server.h"

namespace robot::web_api
{
    esp_err_t register_ws_routes(httpd_handle_t server, robot::tasks::sharing_contents* ctx);

    // Enqueues an asynchronous binary telemetry frame broadcast if any WS clients are connected
    void schedule_ws_broadcast(httpd_handle_t server, robot::tasks::sharing_contents* ctx);

    uint32_t get_ws_interval_ms();
}

#endif // ROBOT_WEB_API_WS_H
