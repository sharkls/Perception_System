#ifndef NEW_SYSTEM_ACTIVITY_COMMON_ACTIVITY_CLI_HPP
#define NEW_SYSTEM_ACTIVITY_COMMON_ACTIVITY_CLI_HPP

#include <atomic>
#include <chrono>
#include <csignal>
#include <string>
#include <thread>

namespace newsys
{

inline std::string ProjectConfigPath(const std::string& relative_path)
{
#ifdef NEW_SYSTEM_PROJECT_ROOT
    return std::string(NEW_SYSTEM_PROJECT_ROOT) + "/" + relative_path;
#else
    return relative_path;
#endif
}

inline std::atomic<bool>& ShutdownFlag()
{
    static std::atomic<bool> flag{false};
    return flag;
}

inline void HandleShutdownSignal(int)
{
    ShutdownFlag().store(true);
}

inline void WaitForShutdownSignal()
{
    ShutdownFlag().store(false);
    std::signal(SIGINT, HandleShutdownSignal);
    std::signal(SIGTERM, HandleShutdownSignal);
    while (!ShutdownFlag().load())
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
}

}  // namespace newsys

#endif
