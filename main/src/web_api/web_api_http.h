#ifndef ROBOT_WEB_API_HTTP_H
#define ROBOT_WEB_API_HTTP_H

#include "include/my_tasks.h"

#include "esp_err.h"
#include "esp_http_server.h"

namespace robot::web_api
{
    // Register all RESTful API routes and CORS preflight handler
    esp_err_t register_http_routes(httpd_handle_t server, robot::tasks::sharing_contents* ctx);
}

#endif // ROBOT_WEB_API_HTTP_H
