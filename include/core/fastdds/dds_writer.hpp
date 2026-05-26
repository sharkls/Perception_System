#ifndef NEW_SYSTEM_CORE_FASTDDS_DDS_WRITER_HPP
#define NEW_SYSTEM_CORE_FASTDDS_DDS_WRITER_HPP

#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/publisher/DataWriter.hpp>
#include <fastdds/dds/publisher/DataWriterListener.hpp>
#include <fastdds/dds/publisher/Publisher.hpp>
#include <fastdds/dds/topic/Topic.hpp>

#include <chrono>
#include <string>
#include <thread>

namespace newsys
{

class DdsWriter
{
public:
    DdsWriter(eprosima::fastdds::dds::Publisher* publisher,
              eprosima::fastdds::dds::Topic* topic,
              const eprosima::fastdds::dds::DataWriterQos& qos);
    ~DdsWriter();

    bool Init();
    void* LoanSample();
    int SendMessage(void* msg, bool zero_copy = false);
    int matched_count() const { return listener_.matched_count; }
    bool WaitForMatch(uint32_t timeout_ms) const
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (std::chrono::steady_clock::now() < deadline)
        {
            if (listener_.matched_count > 0)
            {
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        return listener_.matched_count > 0;
    }

private:
    class WriterListener : public eprosima::fastdds::dds::DataWriterListener
    {
    public:
        WriterListener() = default;
        WriterListener(std::string topic_name, std::string type_name)
            : topic_name_(std::move(topic_name)), type_name_(std::move(type_name))
        {
        }

        void on_publication_matched(
            eprosima::fastdds::dds::DataWriter* writer,
            const eprosima::fastdds::dds::PublicationMatchedStatus& info) override;

        int matched_count{0};

    private:
        std::string topic_name_;
        std::string type_name_;
    };

    eprosima::fastdds::dds::Publisher* publisher_{nullptr};
    eprosima::fastdds::dds::DataWriter* writer_{nullptr};
    eprosima::fastdds::dds::Topic* topic_{nullptr};
    eprosima::fastdds::dds::DataWriterQos qos_;
    WriterListener listener_;
};

}  // namespace newsys

#endif
