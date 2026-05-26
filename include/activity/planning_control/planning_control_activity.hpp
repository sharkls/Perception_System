#ifndef NEW_SYSTEM_ACTIVITY_PLANNING_CONTROL_PLANNING_CONTROL_ACTIVITY_HPP
#define NEW_SYSTEM_ACTIVITY_PLANNING_CONTROL_PLANNING_CONTROL_ACTIVITY_HPP

#include <cstdint>
#include <string>

#include "activity/base/activity_base.hpp"

namespace newsys
{

struct PlanningControlConfig
{
    uint32_t domain_id{0};
    std::string comm_type{"shm"};
    uint32_t segment_size{32 * 1024 * 1024};
};

class PlanningControlActivity final : public ActivityBase
{
public:
    using ActivityBase::ActivityBase;

protected:
    bool OnConfigure() override;
    bool OnActivate() override;
    void OnDeactivate() override;
    void OnShutdown() override;

private:
    bool LoadConfig();
    PlanningControlConfig cfg_;
};

}  // namespace newsys

#endif
