#include "activity/health_monitor/health_monitor_activity.hpp"
#include "activity/common/activity_cli.hpp"
#include "activity/common/proto_config_loader.hpp"

#include "HealthMonitorConfig.pb.h"

namespace newsys
{

bool HealthMonitorActivity::OnConfigure() { return LoadConfig(); }
bool HealthMonitorActivity::OnActivate() { return true; }
void HealthMonitorActivity::OnDeactivate() {}
void HealthMonitorActivity::OnShutdown() {}

bool HealthMonitorActivity::LoadConfig()
{
    newsys::config::HealthMonitorConfig cfg;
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
    const std::string config_path = newsys::ProjectConfigPath("conf/activity/health_monitor.cfg");
    newsys::HealthMonitorActivity activity({ "health_monitor_activity", config_path });
    if (!activity.Configure()) return 1;
    if (!activity.Activate()) return 2;
    newsys::WaitForShutdownSignal();
    activity.Deactivate();
    activity.Shutdown();
    return 0;
}
