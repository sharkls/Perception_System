#ifndef NEW_SYSTEM_CORE_FASTDDS_DDS_CONFIG_HPP
#define NEW_SYSTEM_CORE_FASTDDS_DDS_CONFIG_HPP

#include <cstdint>
#include <string>

namespace newsys
{

enum class DdsCommType
{
    Udp,
    Shm,
    Tcp,
    Default
};

enum class DdsTcpRole
{
    Server,
    Client
};

struct DdsTcpConfig
{
    DdsTcpRole role{DdsTcpRole::Server};
    std::string ip;
    uint32_t listen_port{0};
    std::string peer_ip;
    uint32_t peer_port{0};
};

struct DdsReaderQosConfig
{
    uint32_t history_depth{3};
    uint32_t max_samples{10};
    bool reliable{true};
    bool transient_local{true};
};

struct DdsWriterQosConfig
{
    uint32_t history_depth{3};
    uint32_t max_samples{10};
    bool reliable{true};
    bool transient_local{true};
    bool async_publish{true};
};

struct DdsConfig
{
    std::string node_name;
    uint32_t domain_id{0};
    DdsCommType comm_type{DdsCommType::Default};
    uint32_t segment_size{100 * 1024 * 1024};
    std::string white_list;
    DdsTcpConfig tcp;
    DdsReaderQosConfig reader_qos;
    DdsWriterQosConfig writer_qos;
};

}  // namespace newsys

#endif
