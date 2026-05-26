#ifndef NEW_SYSTEM_CORE_FASTDDS_DDS_MESSAGE_INFO_HPP
#define NEW_SYSTEM_CORE_FASTDDS_DDS_MESSAGE_INFO_HPP

#include <string>

namespace newsys
{

struct DdsMessageInfo
{
    std::string node_name;
    std::string topic_name;
};

}  // namespace newsys

#endif
