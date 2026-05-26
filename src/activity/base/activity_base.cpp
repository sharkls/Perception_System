#include "activity/base/activity_base.hpp"

namespace newsys
{

ActivityBase::ActivityBase(ActivityContext context) : context_(std::move(context))
{
}

bool ActivityBase::Configure()
{
    if (!OnConfigure())
    {
        state_.store(LifecycleState::Error);
        return false;
    }
    state_.store(LifecycleState::Inactive);
    return true;
}

bool ActivityBase::Activate()
{
    if (!OnActivate())
    {
        state_.store(LifecycleState::Error);
        return false;
    }
    state_.store(LifecycleState::Active);
    return true;
}

void ActivityBase::Deactivate()
{
    OnDeactivate();
    state_.store(LifecycleState::Inactive);
}

void ActivityBase::Shutdown()
{
    OnShutdown();
    state_.store(LifecycleState::Shutdown);
}

LifecycleState ActivityBase::state() const
{
    return state_.load();
}

const ActivityContext &ActivityBase::context() const
{
    return context_;
}

DdsNode& ActivityBase::node()
{
    return node_;
}

}  // namespace newsys
