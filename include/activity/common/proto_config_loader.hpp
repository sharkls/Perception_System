#ifndef NEW_SYSTEM_ACTIVITY_COMMON_PROTO_CONFIG_LOADER_HPP
#define NEW_SYSTEM_ACTIVITY_COMMON_PROTO_CONFIG_LOADER_HPP

#include <fstream>
#include <sstream>
#include <string>

#include <google/protobuf/text_format.h>

#include "core/fastdds/dds_config.hpp"
#include "CommonConfig.pb.h"

namespace newsys
{

template <typename ProtoT>
bool LoadTextProtoFile(const std::string& path, ProtoT* message)
{
    std::ifstream in(path);
    if (!in.is_open())
    {
        return false;
    }

    std::ostringstream buffer;
    buffer << in.rdbuf();
    return google::protobuf::TextFormat::ParseFromString(buffer.str(), message);
}

inline DdsCommType ParseCommType(const std::string& comm_type)
{
    if (comm_type == "udp")
    {
        return DdsCommType::Udp;
    }
    if (comm_type == "shm")
    {
        return DdsCommType::Shm;
    }
    if (comm_type == "tcp")
    {
        return DdsCommType::Tcp;
    }
    return DdsCommType::Default;
}

inline DdsTcpRole ParseTcpRole(const std::string& role)
{
    return role == "client" ? DdsTcpRole::Client : DdsTcpRole::Server;
}

inline void FillDdsConfig(const newsys::config::DdsConfig& proto, DdsConfig* runtime)
{
    runtime->domain_id = proto.domain_id();
    if (!proto.comm_type().empty())
    {
        runtime->comm_type = ParseCommType(proto.comm_type());
    }
    if (proto.segment_size() > 0)
    {
        runtime->segment_size = proto.segment_size();
    }
    if (!proto.white_list().empty())
    {
        runtime->white_list = proto.white_list();
    }

    if (!proto.tcp().role().empty())
    {
        runtime->tcp.role = ParseTcpRole(proto.tcp().role());
    }
    if (!proto.tcp().ip().empty())
    {
        runtime->tcp.ip = proto.tcp().ip();
    }
    if (proto.tcp().listen_port() > 0)
    {
        runtime->tcp.listen_port = proto.tcp().listen_port();
    }
    if (!proto.tcp().peer_ip().empty())
    {
        runtime->tcp.peer_ip = proto.tcp().peer_ip();
    }
    if (proto.tcp().peer_port() > 0)
    {
        runtime->tcp.peer_port = proto.tcp().peer_port();
    }

    const bool reader_qos_present =
        proto.reader_qos().history_depth() > 0 ||
        proto.reader_qos().max_samples() > 0 ||
        proto.reader_qos().reliable() ||
        proto.reader_qos().transient_local();
    if (reader_qos_present)
    {
        if (proto.reader_qos().history_depth() > 0)
        {
            runtime->reader_qos.history_depth = proto.reader_qos().history_depth();
        }
        if (proto.reader_qos().max_samples() > 0)
        {
            runtime->reader_qos.max_samples = proto.reader_qos().max_samples();
        }
        runtime->reader_qos.reliable = proto.reader_qos().reliable();
        runtime->reader_qos.transient_local = proto.reader_qos().transient_local();
    }

    const bool writer_qos_present =
        proto.writer_qos().history_depth() > 0 ||
        proto.writer_qos().max_samples() > 0 ||
        proto.writer_qos().reliable() ||
        proto.writer_qos().transient_local() ||
        proto.writer_qos().async_publish();
    if (writer_qos_present)
    {
        if (proto.writer_qos().history_depth() > 0)
        {
            runtime->writer_qos.history_depth = proto.writer_qos().history_depth();
        }
        if (proto.writer_qos().max_samples() > 0)
        {
            runtime->writer_qos.max_samples = proto.writer_qos().max_samples();
        }
        runtime->writer_qos.reliable = proto.writer_qos().reliable();
        runtime->writer_qos.transient_local = proto.writer_qos().transient_local();
        runtime->writer_qos.async_publish = proto.writer_qos().async_publish();
    }
}

}  // namespace newsys

#endif
