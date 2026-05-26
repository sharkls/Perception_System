#ifndef NEW_SYSTEM_CORE_FASTDDS_DDS_READER_HPP
#define NEW_SYSTEM_CORE_FASTDDS_DDS_READER_HPP

#include <functional>
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include <fastdds/dds/subscriber/DataReader.hpp>
#include <fastdds/dds/subscriber/DataReaderListener.hpp>
#include <fastdds/dds/subscriber/Subscriber.hpp>
#include <fastdds/dds/topic/Topic.hpp>
#include <fastrtps/types/TypesBase.h>

#include "core/fastdds/dds_message_info.hpp"

namespace newsys
{

template <typename MessageT>
class DdsReader
{
public:
    using CallbackFunc = std::function<void(const MessageT&, const DdsMessageInfo&, void*)>;

    DdsReader(eprosima::fastdds::dds::Subscriber* subscriber,
              eprosima::fastdds::dds::Topic* topic,
              const eprosima::fastdds::dds::DataReaderQos& qos,
              const CallbackFunc& callback,
              void* data_handle)
        : subscriber_(subscriber),
          topic_(topic),
          reader_(nullptr),
          qos_(qos),
          listener_(topic != nullptr ? topic->get_name() : "",
                    topic != nullptr ? topic->get_type_name() : "",
                    callback,
                    data_handle)
    {
    }

    ~DdsReader()
    {
        if (reader_ != nullptr)
        {
            subscriber_->delete_datareader(reader_);
            reader_ = nullptr;
        }
    }

    bool Init()
    {
        if (reader_ == nullptr)
        {
            reader_ = subscriber_->create_datareader(topic_, qos_, &listener_);
        }
        if (reader_ != nullptr)
        {
            std::cout << "[dds][reader] init ok topic=" << topic_->get_name()
                      << " type=" << topic_->get_type_name()
                      << " history_depth=" << qos_.history().depth
                      << " max_samples=" << qos_.resource_limits().max_samples
                      << " reliable=" << (qos_.reliability().kind == eprosima::fastdds::dds::RELIABLE_RELIABILITY_QOS)
                      << " transient_local=" << (qos_.durability().kind == eprosima::fastdds::dds::TRANSIENT_LOCAL_DURABILITY_QOS)
                      << "\n";
        }
        else
        {
            std::cerr << "[dds][reader] init failed topic="
                      << (topic_ != nullptr ? topic_->get_name() : "<null>")
                      << " type=" << (topic_ != nullptr ? topic_->get_type_name() : "<null>") << "\n";
        }
        return reader_ != nullptr;
    }

    int matched_count() const
    {
        return listener_.matched_count;
    }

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
    class ReaderListener : public eprosima::fastdds::dds::DataReaderListener
    {
    public:
        ReaderListener(std::string topic_name,
                       std::string type_name,
                       const CallbackFunc& callback,
                       void* data_handle)
            : topic_name_(std::move(topic_name)),
              type_name_(std::move(type_name)),
              callback_(callback),
              data_handle_(data_handle)
        {
        }

        void on_subscription_matched(
            eprosima::fastdds::dds::DataReader*,
            const eprosima::fastdds::dds::SubscriptionMatchedStatus& info) override
        {
            matched_count = info.current_count;
            std::cout << "[dds][reader] match topic=" << topic_name_
                      << " type=" << type_name_
                      << " current_count=" << info.current_count
                      << " delta=" << info.current_count_change << "\n";
        }

        void on_data_available(eprosima::fastdds::dds::DataReader* reader) override
        {
            if (!callback_)
            {
                return;
            }

            DdsMessageInfo info;
            info.node_name = reader->get_subscriber()->get_participant()->get_qos().name().to_string();
            info.topic_name = reader->get_topicdescription()->get_name();

            FASTDDS_CONST_SEQUENCE(DataSeq, MessageT);
            DataSeq data;
            eprosima::fastdds::dds::SampleInfoSeq sample_infos;

            try
            {
                while (eprosima::fastrtps::types::ReturnCode_t::RETCODE_OK == reader->take(data, sample_infos))
                {
                    for (int i = 0; i < sample_infos.length(); ++i)
                    {
                        if (sample_infos[i].valid_data)
                        {
                            callback_(data[i], info, data_handle_);
                        }
                    }
                    reader->return_loan(data, sample_infos);
                }
            }
            catch (const std::exception& ex)
            {
                std::cerr << "[dds][reader] exception topic=" << topic_name_
                          << " type=" << type_name_
                          << " what=" << ex.what() << "\n";
            }
            catch (...)
            {
                std::cerr << "[dds][reader] unknown exception topic=" << topic_name_
                          << " type=" << type_name_ << "\n";
            }
        }

        int matched_count{0};

    private:
        std::string topic_name_;
        std::string type_name_;
        CallbackFunc callback_;
        void* data_handle_{nullptr};
    };

    eprosima::fastdds::dds::Subscriber* subscriber_;
    eprosima::fastdds::dds::Topic* topic_;
    eprosima::fastdds::dds::DataReader* reader_;
    eprosima::fastdds::dds::DataReaderQos qos_;
    ReaderListener listener_;
};

}  // namespace newsys

#endif
