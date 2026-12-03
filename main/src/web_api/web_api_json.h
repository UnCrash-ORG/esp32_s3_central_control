#ifndef ROBOT_WEB_API_JSON_H
#define ROBOT_WEB_API_JSON_H

#include <memory>
#include <string_view>

#include "cJSON.h"
#include "pid.hpp"

namespace robot::web_api
{
    struct CJsonDeleter
    {
        void operator()(cJSON* ptr) const noexcept
        {
            if (ptr != nullptr)
            {
                cJSON_Delete(ptr);
            }
        }
    };

    using JsonPtr = std::unique_ptr<cJSON, CJsonDeleter>;

    JsonPtr parse_json(std::string_view sv);

    bool get_json_float(const cJSON* obj, const char* key, float& out_val);
    bool get_json_bool(const cJSON* obj, const char* key, bool& out_val);
    bool parse_pid_object(const cJSON* obj, espp::Pid::Config& cfg, const char*& err_msg);
}

#endif // ROBOT_WEB_API_JSON_H
