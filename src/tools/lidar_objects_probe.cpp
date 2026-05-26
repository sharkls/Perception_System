#include <chrono>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include "CAlgResult.h"
#include "CAlgResultPubSubTypes.h"
#include "core/fastdds/dds_node.hpp"

namespace
{

std::atomic<bool> g_running{true};

void HandleSignal(int)
{
    g_running.store(false);
}

std::string SourceName(uint8_t source)
{
    switch (source)
    {
        case 1: return "camera";
        case 2: return "lidar";
        case 3: return "radar";
        case 4: return "camera+lidar";
        case 5: return "fusion";
        default: return "unknown";
    }
}

}  // namespace

int main()
{
    std::signal(SIGINT, HandleSignal);
    std::signal(SIGTERM, HandleSignal);

    newsys::DdsConfig config;
    config.node_name = "lidar_objects_probe";
    config.domain_id = 0;
    config.comm_type = newsys::DdsCommType::Shm;
    config.segment_size = 32U * 1024U * 1024U;

    newsys::DdsNode node;
    if (node.Init(config) != 0)
    {
        std::cerr << "[lidar_objects_probe] failed to init DDS node\n";
        return 1;
    }

    const std::string topic = "/lidar/objects";
    if (!node.AddTopic(topic,
            eprosima::fastdds::dds::TypeSupport(new CAlgResultPubSubType())))
    {
        std::cerr << "[lidar_objects_probe] failed to add topic " << topic << "\n";
        return 2;
    }

    uint32_t recv_count = 0;
    auto reader = node.CreateReader<CAlgResult>(
        topic,
        [&](const CAlgResult& msg, const newsys::DdsMessageInfo& info, void*) {
            ++recv_count;
            std::size_t object_count = 0;
            if (!msg.vecFrameResult().empty())
            {
                object_count = msg.vecFrameResult().front().vecObjectResult().size();
            }

            std::cout << "[lidar_objects_probe] recv_count=" << recv_count
                      << " frame=" << msg.unFrameId()
                      << " ts=" << msg.lTimeStamp()
                      << " frame_results=" << msg.vecFrameResult().size()
                      << " objects=" << object_count
                      << " topic=" << info.topic_name
                      << " node=" << info.node_name;

            if (!msg.vecFrameResult().empty() && !msg.vecFrameResult().front().vecObjectResult().empty())
            {
                const auto& object = msg.vecFrameResult().front().vecObjectResult().front();
                std::cout << " first_object={class=" << object.strClass()
                          << ",source=" << SourceName(object.ucSource())
                          << ",score=" << object.confidence()
                          << ",x=" << object.x()
                          << ",y=" << object.y()
                          << ",z=" << object.z()
                          << ",w=" << object.w()
                          << ",l=" << object.l()
                          << ",h=" << object.h()
                          << ",yaw=" << object.yaw()
                          << "}";
            }
            std::cout << "\n";
        },
        nullptr);

    if (reader == nullptr || !reader->Init())
    {
        std::cerr << "[lidar_objects_probe] failed to create reader\n";
        return 3;
    }

    while (g_running.load())
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    return 0;
}
