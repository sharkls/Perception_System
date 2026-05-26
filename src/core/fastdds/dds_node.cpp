#include "core/fastdds/dds_node.hpp"

#include <iostream>
#include <sstream>

#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/rtps/common/Locator.h>
#include <fastdds/rtps/transport/TCPv4TransportDescriptor.h>
#include <fastdds/rtps/transport/UDPv4TransportDescriptor.h>
#include <fastdds/rtps/transport/shared_mem/SharedMemTransportDescriptor.h>
#include <fastrtps/utils/IPLocator.h>

namespace newsys
{

namespace
{

const char* CommTypeName(DdsCommType type)
{
    switch (type)
    {
    case DdsCommType::Udp:
        return "udp";
    case DdsCommType::Shm:
        return "shm";
    case DdsCommType::Tcp:
        return "tcp";
    case DdsCommType::Default:
    default:
        return "default";
    }
}

std::string DescribeTransport(const DdsConfig& config)
{
    std::ostringstream oss;
    oss << "comm_type=" << CommTypeName(config.comm_type)
        << " domain_id=" << config.domain_id
        << " segment_size=" << config.segment_size;
    if (!config.white_list.empty())
    {
        oss << " white_list=" << config.white_list;
    }
    if (config.comm_type == DdsCommType::Tcp)
    {
        oss << " tcp_role=" << (config.tcp.role == DdsTcpRole::Server ? "server" : "client")
            << " ip=" << config.tcp.ip
            << " listen_port=" << config.tcp.listen_port
            << " peer_ip=" << config.tcp.peer_ip
            << " peer_port=" << config.tcp.peer_port;
    }
    return oss.str();
}

}  // namespace

using eprosima::fastdds::dds::ASYNCHRONOUS_PUBLISH_MODE;
using eprosima::fastdds::dds::DataReaderQos;
using eprosima::fastdds::dds::DataWriterQos;
using eprosima::fastdds::dds::DomainParticipantFactory;
using eprosima::fastdds::dds::PUBLISHER_QOS_DEFAULT;
using eprosima::fastdds::dds::BEST_EFFORT_RELIABILITY_QOS;
using eprosima::fastdds::dds::RELIABLE_RELIABILITY_QOS;
using eprosima::fastdds::dds::SUBSCRIBER_QOS_DEFAULT;
using eprosima::fastdds::dds::TOPIC_QOS_DEFAULT;
using eprosima::fastdds::dds::TRANSIENT_LOCAL_DURABILITY_QOS;
using eprosima::fastdds::dds::VOLATILE_DURABILITY_QOS;

DdsNode::~DdsNode()
{
    if (participant_ != nullptr)
    {
        for (auto& topic : topics_)
        {
            participant_->delete_topic(topic.second);
        }

        if (publisher_ != nullptr)
        {
            participant_->delete_publisher(publisher_);
        }
        if (subscriber_ != nullptr)
        {
            participant_->delete_subscriber(subscriber_);
        }
        DomainParticipantFactory::get_instance()->delete_participant(participant_);
    }
}

int8_t DdsNode::Init(const DdsConfig& config)
{
    config_ = config;
    std::cout << "[dds][node] init node=" << config.node_name
              << " " << DescribeTransport(config) << "\n";

    auto qos = DomainParticipantFactory::get_instance()->get_default_participant_qos();
    qos.name(config.node_name);
    qos.transport().use_builtin_transports = false;

    if (config.comm_type == DdsCommType::Udp)
    {
        auto transport = std::make_shared<eprosima::fastdds::rtps::UDPv4TransportDescriptor>();
        if (!config.white_list.empty())
        {
            transport->interfaceWhiteList.emplace_back(config.white_list);
        }
        qos.transport().user_transports.push_back(transport);
    }
    else if (config.comm_type == DdsCommType::Shm)
    {
        auto transport = std::make_shared<eprosima::fastdds::rtps::SharedMemTransportDescriptor>();
        if (config.segment_size > 0)
        {
            transport->segment_size(config.segment_size);
        }
        qos.transport().user_transports.push_back(transport);
    }
    else if (config.comm_type == DdsCommType::Tcp)
    {
        auto transport = std::make_shared<eprosima::fastdds::rtps::TCPv4TransportDescriptor>();
        qos.transport().user_transports.push_back(transport);

        if (config.tcp.role == DdsTcpRole::Server)
        {
            if (!config.tcp.ip.empty())
            {
                transport->set_WAN_address(config.tcp.ip);
            }
            if (config.tcp.listen_port > 0)
            {
                transport->add_listener_port(static_cast<uint16_t>(config.tcp.listen_port));
            }
        }
        else
        {
            eprosima::fastdds::rtps::Locator peer_locator;
            peer_locator.kind = LOCATOR_KIND_TCPv4;
            eprosima::fastrtps::rtps::IPLocator::setIPv4(peer_locator, config.tcp.peer_ip);
            eprosima::fastrtps::rtps::IPLocator::setPhysicalPort(peer_locator, static_cast<uint16_t>(config.tcp.peer_port));
            qos.wire_protocol().builtin.initialPeersList.push_back(peer_locator);
        }
    }
    else
    {
        auto udp_transport = std::make_shared<eprosima::fastdds::rtps::UDPv4TransportDescriptor>();
        if (!config.white_list.empty() && config.white_list != "0.0.0.0")
        {
            udp_transport->interfaceWhiteList.emplace_back(config.white_list);
        }
        auto shm_transport = std::make_shared<eprosima::fastdds::rtps::SharedMemTransportDescriptor>();
        if (config.segment_size > 0)
        {
            shm_transport->segment_size(config.segment_size);
        }
        qos.transport().user_transports.push_back(udp_transport);
        qos.transport().user_transports.push_back(shm_transport);
    }

    participant_ = DomainParticipantFactory::get_instance()->create_participant(config.domain_id, qos);
    if (participant_ == nullptr)
    {
        std::cerr << "[dds][node] create_participant failed node=" << config.node_name << "\n";
        return -1;
    }
    std::cout << "[dds][node] participant created node=" << config.node_name << "\n";

    publisher_ = participant_->create_publisher(PUBLISHER_QOS_DEFAULT);
    if (publisher_ == nullptr)
    {
        std::cerr << "[dds][node] create_publisher failed node=" << config.node_name << "\n";
        return -2;
    }
    std::cout << "[dds][node] publisher created node=" << config.node_name << "\n";

    subscriber_ = participant_->create_subscriber(SUBSCRIBER_QOS_DEFAULT);
    if (subscriber_ == nullptr)
    {
        std::cerr << "[dds][node] create_subscriber failed node=" << config.node_name << "\n";
        return -3;
    }
    std::cout << "[dds][node] subscriber created node=" << config.node_name << "\n";

    return 0;
}

bool DdsNode::AddTopic(const std::string& topic_name, TypeSupport type)
{
    if (topics_.find(topic_name) != topics_.end())
    {
        std::cerr << "[dds][node] topic already exists topic=" << topic_name << "\n";
        return false;
    }

    std::string type_name = type->getName();
    if (message_types_.find(type_name) == message_types_.end())
    {
        type.register_type(participant_);
        message_types_.insert({type_name, type});
        std::cout << "[dds][node] register type type=" << type_name << " topic=" << topic_name << "\n";
    }

    topics_[topic_name] = participant_->create_topic(topic_name, type_name, TOPIC_QOS_DEFAULT);
    std::cout << "[dds][node] add topic topic=" << topic_name
              << " type=" << type_name
              << " ok=" << (topics_[topic_name] != nullptr) << "\n";
    return topics_[topic_name] != nullptr;
}

bool DdsNode::RemoveTopic(const std::string& topic_name)
{
    auto it = topics_.find(topic_name);
    if (it == topics_.end())
    {
        return true;
    }
    participant_->delete_topic(it->second);
    topics_.erase(it);
    return true;
}

DataReaderQos DdsNode::GetDefaultDataReaderQos()
{
    auto qos = subscriber_->get_default_datareader_qos();
    qos.history().depth = static_cast<int32_t>(config_.reader_qos.history_depth);
    qos.resource_limits().max_instances = 1;
    qos.resource_limits().max_samples = static_cast<int32_t>(config_.reader_qos.max_samples);
    qos.resource_limits().max_samples_per_instance = static_cast<int32_t>(config_.reader_qos.max_samples);
    qos.reliability().kind = config_.reader_qos.reliable ? RELIABLE_RELIABILITY_QOS : BEST_EFFORT_RELIABILITY_QOS;
    qos.durability().kind = config_.reader_qos.transient_local ? TRANSIENT_LOCAL_DURABILITY_QOS : VOLATILE_DURABILITY_QOS;
    qos.data_sharing().automatic();
    return qos;
}

DataWriterQos DdsNode::GetDefaultDataWriterQos()
{
    auto qos = publisher_->get_default_datawriter_qos();
    qos.history().depth = static_cast<int32_t>(config_.writer_qos.history_depth);
    qos.resource_limits().max_instances = 1;
    qos.resource_limits().max_samples = static_cast<int32_t>(config_.writer_qos.max_samples);
    qos.resource_limits().max_samples_per_instance = static_cast<int32_t>(config_.writer_qos.max_samples);
    qos.reliability().kind = config_.writer_qos.reliable ? RELIABLE_RELIABILITY_QOS : BEST_EFFORT_RELIABILITY_QOS;
    qos.publish_mode().kind = config_.writer_qos.async_publish ? ASYNCHRONOUS_PUBLISH_MODE : eprosima::fastdds::dds::SYNCHRONOUS_PUBLISH_MODE;
    qos.durability().kind = config_.writer_qos.transient_local ? TRANSIENT_LOCAL_DURABILITY_QOS : VOLATILE_DURABILITY_QOS;
    qos.data_sharing().automatic();
    return qos;
}

std::shared_ptr<DdsWriter> DdsNode::CreateWriter(const std::string& topic_name)
{
    auto it = topics_.find(topic_name);
    if (it == topics_.end())
    {
        return nullptr;
    }
    return std::make_shared<DdsWriter>(publisher_, it->second, GetDefaultDataWriterQos());
}

}  // namespace newsys
