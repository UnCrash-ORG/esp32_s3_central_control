#include "web_api_json.h"

#include <cmath>

namespace robot::web_api
{
    JsonPtr parse_json(const std::string_view sv)
    {
        if (sv.empty())
        {
            return nullptr;
        }
        return JsonPtr(cJSON_ParseWithLength(sv.data(), sv.size()));
    }

    bool get_json_float(const cJSON* obj, const char* key, float& out_val)
    {
        if (!cJSON_IsObject(obj))
        {
            return false;
        }
        const cJSON* item = cJSON_GetObjectItemCaseSensitive(obj, key);
        if (!cJSON_IsNumber(item))
        {
            return false;
        }
        const auto parsed = static_cast<float>(item->valuedouble);
        if (!std::isfinite(parsed))
        {
            return false;
        }
        out_val = parsed;
        return true;
    }

    bool get_json_bool(const cJSON* obj, const char* key, bool& out_val)
    {
        if (!cJSON_IsObject(obj))
        {
            return false;
        }
        const cJSON* item = cJSON_GetObjectItemCaseSensitive(obj, key);
        if (!cJSON_IsBool(item))
        {
            return false;
        }
        out_val = cJSON_IsTrue(item) != 0;
        return true;
    }

    bool parse_pid_object(const cJSON* obj, espp::Pid::Config& cfg, const char*& err_msg)
    {
        if (!cJSON_IsObject(obj) ||
            !get_json_float(obj, "kp", cfg.kp) ||
            !get_json_float(obj, "ki", cfg.ki) ||
            !get_json_float(obj, "kd", cfg.kd) ||
            !get_json_float(obj, "integrator_min", cfg.integrator_min) ||
            !get_json_float(obj, "integrator_max", cfg.integrator_max) ||
            !get_json_float(obj, "output_min", cfg.output_min) ||
            !get_json_float(obj, "output_max", cfg.output_max))
        {
            err_msg = "Missing or invalid PID numeric fields";
            return false;
        }
        if (cfg.integrator_min > cfg.integrator_max)
        {
            err_msg = "integrator_min must be <= integrator_max";
            return false;
        }
        if (cfg.output_min > cfg.output_max)
        {
            err_msg = "output_min must be <= output_max";
            return false;
        }
        return true;
    }
}
