#ifndef NEW_SYSTEM_ACTIVITY_BASE_ACTIVITY_BASE_HPP
#define NEW_SYSTEM_ACTIVITY_BASE_ACTIVITY_BASE_HPP

#include <atomic>
#include <string>

#include "activity/common/activity_types.hpp"
#include "core/fastdds/dds_node.hpp"

namespace newsys
{

class ActivityBase
{
public:
    explicit ActivityBase(ActivityContext context);
    virtual ~ActivityBase() = default;

    bool Configure();
    bool Activate();
    void Deactivate();
    void Shutdown();

    LifecycleState state() const;
    const ActivityContext &context() const;
    DdsNode& node();

protected:
    virtual bool OnConfigure() = 0;
    virtual bool OnActivate() = 0;
    virtual void OnDeactivate() = 0;
    virtual void OnShutdown() = 0;

private:
    ActivityContext context_;
    std::atomic<LifecycleState> state_{LifecycleState::Unconfigured};
    DdsNode node_;
};

}  // namespace newsys

#endif
