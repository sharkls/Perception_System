#ifndef NEW_SYSTEM_ACTIVITY_COMMON_ACTIVITY_TYPES_HPP
#define NEW_SYSTEM_ACTIVITY_COMMON_ACTIVITY_TYPES_HPP

#include <string>

namespace newsys
{

enum class LifecycleState
{
    Unconfigured,
    Inactive,
    Active,
    Degraded,
    Error,
    Shutdown
};

struct ActivityContext
{
    std::string name;
    std::string config_path;
};

}  // namespace newsys

#endif
