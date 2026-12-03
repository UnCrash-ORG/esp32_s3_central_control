#include "web_api_common.h"

#include <cstdio>

#include "esp_wifi.h"

namespace robot::web_api
{
    httpd_handle_t g_httpd_server = nullptr;
    std::atomic<bool> g_ota_in_progress{false};
    std::atomic<bool> g_pending_reboot{false};
    std::atomic<bool> g_controller_paused{false};
    char g_ip_addr_str[16] = "192.168.4.1";
    std::mutex g_pid_mutex;

    int get_connected_client_rssi()
    {
        wifi_sta_list_t sta_list{};
        if (esp_wifi_ap_get_sta_list(&sta_list) == ESP_OK && sta_list.num > 0)
        {
            return sta_list.sta[0].rssi;
        }
        return 0;
    }

    void set_cors_headers(httpd_req_t* req)
    {
        httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
        httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, PUT, OPTIONS");
        httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type, X-Requested-With");
        httpd_resp_set_hdr(req, "Access-Control-Allow-Private-Network", "true");
    }

    esp_err_t send_json_response(httpd_req_t* req, const char* status, const char* json_body)
    {
        set_cors_headers(req);
        httpd_resp_set_status(req, status);
        httpd_resp_set_type(req, "application/json; charset=utf-8");
        return httpd_resp_send(req, json_body, HTTPD_RESP_USE_STRLEN);
    }

    esp_err_t send_json_error(httpd_req_t* req, const char* status, const char* message)
    {
        char buf[192]{};
        std::snprintf(buf, sizeof(buf), R"({"ok":false,"error":"%s"})", message);
        return send_json_response(req, status, buf);
    }

    bool read_request_body(httpd_req_t* req, char* buf, const size_t buf_cap, size_t& out_len)
    {
        if (req->content_len <= 0 || req->content_len >= buf_cap)
        {
            return false;
        }
        size_t total = 0;
        while (total < req->content_len)
        {
            const int received = httpd_req_recv(req, buf + total, req->content_len - total);
            if (received <= 0)
            {
                if (received == HTTPD_SOCK_ERR_TIMEOUT) continue;
                return false;
            }
            total += static_cast<size_t>(received);
        }
        buf[total] = '\0';
        out_len = total;
        return true;
    }
}
