#include "core/fastdds/dds_writer.hpp"

#include <iostream>

namespace newsys
{

using eprosima::fastdds::dds::DataWriter;
using eprosima::fastdds::dds::PublicationMatchedStatus;

void DdsWriter::WriterListener::on_publication_matched(
    DataWriter*,
    const PublicationMatchedStatus& info)
{
    matched_count = info.current_count;
    std::cout << "[dds][writer] match topic=" << topic_name_
              << " type=" << type_name_
              << " current_count=" << info.current_count
              << " delta=" << info.current_count_change << "\n";
}

DdsWriter::DdsWriter(eprosima::fastdds::dds::Publisher* publisher,
                     eprosima::fastdds::dds::Topic* topic,
                     const eprosima::fastdds::dds::DataWriterQos& qos)
    : publisher_(publisher),
      topic_(topic),
      qos_(qos),
      listener_(topic != nullptr ? topic->get_name() : "",
                topic != nullptr ? topic->get_type_name() : "")
{
}

DdsWriter::~DdsWriter()
{
    if (writer_ != nullptr)
    {
        publisher_->delete_datawriter(writer_);
        writer_ = nullptr;
    }
}

bool DdsWriter::Init()
{
    if (writer_ == nullptr)
    {
        writer_ = publisher_->create_datawriter(topic_, qos_, &listener_);
    }
    if (writer_ != nullptr)
    {
        std::cout << "[dds][writer] init ok topic=" << topic_->get_name()
                  << " type=" << topic_->get_type_name()
                  << " history_depth=" << qos_.history().depth
                  << " max_samples=" << qos_.resource_limits().max_samples
                  << " reliable=" << (qos_.reliability().kind == eprosima::fastdds::dds::RELIABLE_RELIABILITY_QOS)
                  << " transient_local=" << (qos_.durability().kind == eprosima::fastdds::dds::TRANSIENT_LOCAL_DURABILITY_QOS)
                  << " async_publish=" << (qos_.publish_mode().kind == eprosima::fastdds::dds::ASYNCHRONOUS_PUBLISH_MODE)
                  << "\n";
    }
    else
    {
        std::cerr << "[dds][writer] init failed topic="
                  << (topic_ != nullptr ? topic_->get_name() : "<null>")
                  << " type=" << (topic_ != nullptr ? topic_->get_type_name() : "<null>") << "\n";
    }
    return writer_ != nullptr;
}

void* DdsWriter::LoanSample()
{
    if (listener_.matched_count <= 0)
    {
        return nullptr;
    }

    void* sample = nullptr;
    if (eprosima::fastrtps::types::ReturnCode_t::RETCODE_OK == writer_->loan_sample(sample))
    {
        return sample;
    }
    return nullptr;
}

int DdsWriter::SendMessage(void* msg, bool zero_copy)
{
    if (listener_.matched_count <= 0)
    {
        std::cerr << "[dds][writer] send blocked: no matched readers topic="
                  << (topic_ != nullptr ? topic_->get_name() : "<null>")
                  << " type=" << (topic_ != nullptr ? topic_->get_type_name() : "<null>") << "\n";
        return -1;
    }

    if (writer_->write(msg))
    {
        return 0;
    }

    if (zero_copy)
    {
        writer_->discard_loan(msg);
    }
    std::cerr << "[dds][writer] write failed topic="
              << (topic_ != nullptr ? topic_->get_name() : "<null>")
              << " type=" << (topic_ != nullptr ? topic_->get_type_name() : "<null>") << "\n";
    return -2;
}

}  // namespace newsys
