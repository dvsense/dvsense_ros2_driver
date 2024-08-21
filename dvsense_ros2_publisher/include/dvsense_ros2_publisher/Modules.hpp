#include "EventTopicModule.hpp"
#include <event_msgs/msg/time_surface_memory.hpp>
#include <event_msgs/msg/histogram_memory.hpp>
#include <event_msgs/msg/event_memory.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <deque>

/// @brief The module for event memory
class EventMemoryModule : public EventTopicModule<event_msgs::msg::EventMemory>
{
public:
    EventMemoryModule(
        rclcpp::Node *node,
        const std::string identifier,
        const std::string topic_name,
        const size_t history_depth,
        double lifetime);
    ~EventMemoryModule() override;
    void setupModule(
        ROI roi,
        double spatial_sample_rate,
        int temporal_sample_rate_min,
        size_t target_num_events_per_sec,
        int timespan);
    void reset() override;
    void processEvent(const Event *event_ptr) override;
    void processEvents(const Event *begin, const Event *end) override;

    void recordEventCount(size_t n_events);
    void setTimespan(int timespan);

private:
    Event *event_ptr_;
    int timespan_;
    ROI roi_;
    double spatial_sample_rate_;
    int temporal_sample_rate_;
    int temporal_sample_rate_min_;
    size_t target_num_events_per_sec_;
    long long accumulate_time_start_;
    rclcpp::TimerBase::SharedPtr timer_adjust_;
    std::deque<std::size_t> events_num_list_;
    uint reserved_data_multiple_;

private:
    void setupMessage() override;

    void adjust();
};

/// @brief The module for time surface memory
class TimeSurfaceMemoryModule : public EventTopicModule<event_msgs::msg::TimeSurfaceMemory>
{
public:
    TimeSurfaceMemoryModule(
        rclcpp::Node *node,
        const std::string identifier,
        const std::string topic_name,
        const size_t history_depth,
        double lifetime);

    ~TimeSurfaceMemoryModule() override;

    void reset() override;
    void setupModule(ROI roi, int channel, double keep_fraction, int timespan);
    void processEvent(const Event *event_ptr) override;
    void processEvents(const Event *begin, const Event *end) override;

    void recordTimeStamp(long long time_stamp);
    void setTimespan(int timespan);

private:
    uint8_t *time_surface_ptr_;
    int channel_;
    int width_;
    int height_;
    ROI roi_;
    double keep_fraction_;
    int timespan_;
    dvsense::TimeStamp start_time_stamp_;

private:
    void setupMessage() override;
};

/// @brief The module for histogram memory
class HistogramMemoryModule : public EventTopicModule<event_msgs::msg::HistogramMemory>
{
public:
    HistogramMemoryModule(
        rclcpp::Node *node,
        const std::string identifier,
        const std::string topic_name,
        const size_t history_depth,
        double lifetime);

    ~HistogramMemoryModule() override;

    void reset() override;
    void setupModule(ROI roi, int channel, double keep_fraction, int timespan);
    void processEvent(const Event *event_ptr) override;
    void processEvents(const Event *begin, const Event *end) override;

    void recordTimeStamp(long long time_stamp);
    void setTimespan(int timespan);

private:
    uint8_t *histogram_ptr_;
    int channel_;
    int width_;
    int height_;
    ROI roi_;
    double keep_fraction_;
    int timespan_;
    dvsense::TimeStamp start_time_stamp_;

private:
    void setupMessage() override;
};

class Event2ImageModule
{
public:
    Event2ImageModule(
        rclcpp::Node *node,
        const std::string identifier,
        const std::string topic_name,
        const size_t history_depth);
    ~Event2ImageModule();

    void reset();
    void setupModule(std::string image_type, ROI roi, int channel, double keep_fraction, int timespan);
    void processEvent(const Event *event_ptr);
    void processEvents(const Event *begin, const Event *end);

    void publish();
    void recordTimeStamp(long long time_stamp);
    void setTimespan(int timespan);

private:
    void stackTimeSurface(const Event *event_ptr);
    void stackHistogram(const Event *event_ptr);
    void setupMessage();

private:
    rclcpp::Node *node_;
    bool initialized_;
    std::string image_type_;
    std::string identifier_;
    std::string topic_name_;
    ROI roi_;
    double keep_fraction_;
    int timespan_;
    dvsense::TimeStamp start_time_stamp_;

    int width_;
    int height_;
    int channel_;
    
    std::unique_ptr<sensor_msgs::msg::Image> image_msg_ptr_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;

};