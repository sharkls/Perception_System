#ifndef NEW_SYSTEM_CORE_FASTDDS_DDS_NODE_HPP
#define NEW_SYSTEM_CORE_FASTDDS_DDS_NODE_HPP

#include <map>
#include <memory>
#include <string>

#include <fastdds/dds/domain/DomainParticipant.hpp>

#include "core/fastdds/dds_config.hpp"
#include "core/fastdds/dds_reader.hpp"
#include "core/fastdds/dds_writer.hpp"

namespace newsys
{

using eprosima::fastdds::dds::TypeSupport;

class DdsNode
{
public:
    DdsNode() = default;
    ~DdsNode();

    int8_t Init(const DdsConfig& config);
    bool AddTopic(const std::string& topic_name, TypeSupport type);
    bool RemoveTopic(const std::string& topic_name);

    template <typename MessageT>
    std::shared_ptr<DdsReader<MessageT>> CreateReader(
        const std::string& topic_name,
        const typename DdsReader<MessageT>::CallbackFunc& callback,
        void* data_handle = nullptr)
    {
        auto it = topics_.find(topic_name);
        if (it == topics_.end())
        {
            return nullptr;
        }
        return std::make_shared<DdsReader<MessageT>>(
            subscriber_, it->second, GetDefaultDataReaderQos(), callback, data_handle);
    }

    std::shared_ptr<DdsWriter> CreateWriter(const std::string& topic_name);

private:
    eprosima::fastdds::dds::DataReaderQos GetDefaultDataReaderQos();
    eprosima::fastdds::dds::DataWriterQos GetDefaultDataWriterQos();

    DdsConfig config_;
    std::map<std::string, eprosima::fastdds::dds::TypeSupport> message_types_;
    std::map<std::string, eprosima::fastdds::dds::Topic*> topics_;
    eprosima::fastdds::dds::DomainParticipant* participant_{nullptr};
    eprosima::fastdds::dds::Publisher* publisher_{nullptr};
    eprosima::fastdds::dds::Subscriber* subscriber_{nullptr};
};

}  // namespace newsys

#endif
