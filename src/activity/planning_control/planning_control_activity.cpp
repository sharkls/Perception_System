#include "activity/planning_control/planning_control_activity.hpp"
#include "activity/common/activity_cli.hpp"
#include "activity/common/proto_config_loader.hpp"

#include "PlanningControlConfig.pb.h"

namespace newsys
{

bool PlanningControlActivity::OnConfigure() { return LoadConfig(); }
bool PlanningControlActivity::OnActivate() { return true; }
void PlanningControlActivity::OnDeactivate() {}
void PlanningControlActivity::OnShutdown() {}

bool PlanningControlActivity::LoadConfig()
{
    newsys::config::PlanningControlConfig cfg;
    if (!LoadTextProtoFile(context().config_path, &cfg))
    {
        return false;
    }
    cfg_.domain_id = cfg.dds().domain_id();
    cfg_.comm_type = cfg.dds().comm_type();
    cfg_.segment_size = cfg.dds().segment_size();
    return true;
}

}  // namespace newsys

int main()
{
    const std::string config_path = newsys::ProjectConfigPath("conf/activity/planning_control.cfg");
    newsys::PlanningControlActivity activity({ "planning_control_activity", config_path });
    if (!activity.Configure()) return 1;
    if (!activity.Activate()) return 2;
    newsys::WaitForShutdownSignal();
    activity.Deactivate();
    activity.Shutdown();
    return 0;
}
