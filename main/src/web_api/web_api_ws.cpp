#include "web_api_ws.h"
#include "web_api_common.h"
#include "web_api_json.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <string_view>

#include "esp_log.h"
#include "esp_timer.h"
#include "lwip/sockets.h"

namespace robot::web_api
{
    namespace
    {
        constexpr uint32_t WS_TELEMETRY_MAGIC = 0x52425431U; // "RBT1"
        constexpr uint32_t WS_DEFAULT_INTERVAL_MS = 33; // ~30 Hz default push rate
        constexpr uint32_t WS_MIN_INTERVAL_MS = 15; // Max ~66 Hz
        constexpr uint32_t WS_MAX_INTERVAL_MS = 1000; // Min 1 Hz
        constexpr size_t MAX_HTTPD_CLIENTS = 8;

        // 64-byte little-endian binary telemetry frame sent over WebSocket (/ws)
        struct __attribute__ ((packed)) WsTelemetryPacket
        {
            uint32_t magic;
            uint32_t timestamp_ms;
            float ax;
            float ay;
            float az;
            float gx;
            float gy;
            float gz;
            float yaw;
            float pitch;
            float roll;
            float battery_voltage;
            float motors_rps[4];
        };
        static_assert(sizeof(WsTelemetryPacket) == 64, "WsTelemetryPacket must be 64 bytes");

        std::atomic<bool> s_ws_work_queued{false};
        std::atomic<uint32_t> s_ws_interval_ms{WS_DEFAULT_INTERVAL_MS};

        void configure_ws_socket_low_latency(const int sockfd)
        {
            if (sockfd < 0) return;
            int nodelay = 1;
            lwip_setsockopt(sockfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

            // Prevent a dead client socket from stalling the httpd thread during RF dropouts
            timeval snd_timeout{
                .tv_sec = 0,
                .tv_usec = 250000,
            };
            lwip_setsockopt(sockfd, SOL_SOCKET, SO_SNDTIMEO, &snd_timeout, sizeof(snd_timeout));
        }

        bool has_active_ws_clients(httpd_handle_t server, int* out_ws_fds, size_t& out_count)
        {
            out_count = 0;
            if (server == nullptr) return false;

            std::array < int, MAX_HTTPD_CLIENTS > client_fds{};
            size_t fds_count = client_fds.size();
            if (httpd_get_client_list(server, &fds_count, client_fds.data()) != ESP_OK)
            {
                return false;
            }

            for (size_t i = 0; i < fds_count; ++i)
            {
                if (httpd_ws_get_fd_info(server, client_fds[i]) == HTTPD_WS_CLIENT_WEBSOCKET)
                {
                    out_ws_fds[out_count++] = client_fds[i];
                }
            }
            return out_count > 0;
        }

        // GET /ws : WebSocket endpoint (receives rate config and ping frames; telemetry is pushed in binary)
        esp_err_t ws_handler(httpd_req_t* req)
        {
            const int sockfd = httpd_req_to_sockfd(req);
            if (req->method == HTTP_GET)
            {
                configure_ws_socket_low_latency(sockfd);
                ESP_LOGI(TAG, "WebSocket client connected (fd=%d)", sockfd);
                return ESP_OK;
            }

            httpd_ws_frame_t ws_pkt{};
            ws_pkt.type = HTTPD_WS_TYPE_TEXT;
            esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 0);
            if (ret != ESP_OK) return ret;

            if (ws_pkt.len == 0 || ws_pkt.len > 256)
            {
                return ESP_OK;
            }

            std::array<uint8_t, 257> payload_buf{};
            ws_pkt.payload = payload_buf.data();
            ret = httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
            if (ret != ESP_OK) return ret;
            payload_buf[ws_pkt.len] = 0;

            if (ws_pkt.type == HTTPD_WS_TYPE_TEXT)
            {
                const std::string_view msg(reinterpret_cast<const char*>(payload_buf.data()), ws_pkt.len);
                const JsonPtr root = parse_json(msg);
                if (!root)
                {
                    return ESP_OK;
                }

                float req_interval = 0.0f;
                if (get_json_float(root.get(), "interval_ms", req_interval))
                {
                    const auto clamped = std::clamp(
                        static_cast<uint32_t>(std::lround(req_interval)),
                        WS_MIN_INTERVAL_MS,
                        WS_MAX_INTERVAL_MS
                    );
                    s_ws_interval_ms.store(clamped);
                }

                float ping_id = 0.0f;
                if (get_json_float(root.get(), "ping", ping_id))
                {
                    const int rssi = get_connected_client_rssi();
                    char pong_json[96]{};
                    const int pong_len = std::snprintf(
                        pong_json,
                        sizeof(pong_json),
                        R"({"pong":%.0f,"rssi":%d})",
                        ping_id,
                        rssi
                    );
                    httpd_ws_frame_t resp_pkt{};
                    resp_pkt.final = true;
                    resp_pkt.type = HTTPD_WS_TYPE_TEXT;
                    resp_pkt.payload = reinterpret_cast<uint8_t*>(pong_json);
                    resp_pkt.len = static_cast<size_t>(pong_len);
                    return httpd_ws_send_frame(req, &resp_pkt);
                }
            }
            return ESP_OK;
        }

        // Executed inside httpd context via httpd_queue_work (zero heap allocs per frame)
        void ws_broadcast_work_cb(void* arg)
        {
            struct QueueFlagReset
            {
                ~QueueFlagReset() { s_ws_work_queued.store(false); }
            } reset_guard;

            auto* ctx = static_cast<robot::tasks::sharing_contents*>(arg);
            httpd_handle_t server = g_httpd_server;
            if (ctx == nullptr || server == nullptr || g_ota_in_progress.load())
            {
                return;
            }

            std::array < int, MAX_HTTPD_CLIENTS > ws_fds{};
            size_t ws_count = 0;
            if (!has_active_ws_clients(server, ws_fds.data(), ws_count))
            {
                return;
            }

            const uint64_t now_ms = static_cast<uint64_t>(esp_timer_get_time()) / 1000ULL;
            const auto imu = ctx->devices.imu.peek_data();
            WsTelemetryPacket pkt{
                .magic = WS_TELEMETRY_MAGIC,
                .timestamp_ms = static_cast<uint32_t>(now_ms),
                .ax = safe_float(imu.ax_m),
                .ay = safe_float(imu.ay_m),
                .az = safe_float(imu.az_m),
                .gx = safe_float(imu.gx_rad),
                .gy = safe_float(imu.gy_rad),
                .gz = safe_float(imu.gz_rad),
                .yaw = safe_float(imu.yaw_rad),
                .pitch = safe_float(imu.pitch_rad),
                .roll = safe_float(imu.roll_rad),
                .battery_voltage = safe_float(ctx->sharing_variables.battery_voltage_v.load()),
                .motors_rps = {
                    safe_float(ctx->devices.motors[0].get_now_rps()),
                    safe_float(ctx->devices.motors[1].get_now_rps()),
                    safe_float(ctx->devices.motors[2].get_now_rps()),
                    safe_float(ctx->devices.motors[3].get_now_rps()),
                },
            };

            httpd_ws_frame_t frame{};
            frame.final = true;
            frame.fragmented = false;
            frame.type = HTTPD_WS_TYPE_BINARY;
            frame.payload = reinterpret_cast<uint8_t*>(&pkt);
            frame.len = sizeof(pkt);

            for (size_t i = 0; i < ws_count; ++i)
            {
                if (httpd_ws_send_frame_async(server, ws_fds[i], &frame) != ESP_OK)
                {
                    httpd_sess_trigger_close(server, ws_fds[i]);
                }
            }
        }
    }

    esp_err_t register_ws_routes(httpd_handle_t server, robot::tasks::sharing_contents* ctx)
    {
        const httpd_uri_t ws_route = {
            .uri = "/ws",
            .method = HTTP_GET,
            .handler = ws_handler,
            .user_ctx = ctx,
            .is_websocket = true,
            .handle_ws_control_frames = false,
            .supported_subprotocol = nullptr,
        };
        return httpd_register_uri_handler(server, &ws_route);
    }

    void schedule_ws_broadcast(httpd_handle_t server, robot::tasks::sharing_contents* ctx)
    {
        if (server == nullptr || g_ota_in_progress.load())
        {
            return;
        }

        std::array < int, MAX_HTTPD_CLIENTS > ws_fds{};
        size_t ws_count = 0;
        if (has_active_ws_clients(server, ws_fds.data(), ws_count))
        {
            bool expected = false;
            if (s_ws_work_queued.compare_exchange_strong(expected, true))
            {
                if (httpd_queue_work(server, ws_broadcast_work_cb, ctx) != ESP_OK)
                {
                    s_ws_work_queued.store(false);
                }
            }
        }
    }

    uint32_t get_ws_interval_ms()
    {
        return s_ws_interval_ms.load();
    }
}
