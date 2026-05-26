#include "activity/lifecycle_manager/lifecycle_manager_activity.hpp"
#include "activity/common/activity_cli.hpp"
#include "activity/common/proto_config_loader.hpp"

#include "LifecycleManagerConfig.pb.h"

namespace newsys
{

bool LifecycleManagerActivity::OnConfigure() { return LoadConfig(); }
bool LifecycleManagerActivity::OnActivate() { return true; }
void LifecycleManagerActivity::OnDeactivate() {}
void LifecycleManagerActivity::OnShutdown() {}

bool LifecycleManagerActivity::LoadConfig()
{
    newsys::config::LifecycleManagerConfig cfg;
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
    const std::string config_path = newsys::ProjectConfigPath("conf/activity/lifecycle_manager.cfg");
    newsys::LifecycleManagerActivity activity({ "lifecycle_manager_activity", config_path });
    if (!activity.Configure()) return 1;
    if (!activity.Activate()) return 2;
    newsys::WaitForShutdownSignal();
    activity.Deactivate();
    activity.Shutdown();
    return 0;
}
