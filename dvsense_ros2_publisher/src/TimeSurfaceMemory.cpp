#include "dvsense_ros2_publisher/Modules.hpp"

TimeSurfaceMemoryModule::TimeSurfaceMemoryModule(
    rclcpp::Node *node,
    const std::string identifier,
    const std::string topic_name,
    const size_t history_depth,
    double lifetime) : EventTopicModule(node, identifier, topic_name, history_depth, lifetime),
                       time_surface_ptr_(nullptr),
                       channel_(0),
                       width_(0),
                       height_(0),
                       keep_fraction_(1),
                       timespan_(10000),
                       start_time_stamp_(0)
{
}

TimeSurfaceMemoryModule::~TimeSurfaceMemoryModule()
{
    std::lock_guard<std::shared_mutex> lock(shm_mutex_);

    auto data_size = sizeof(uint8_t) * width_ * height_ * channel_;
    if (time_surface_ptr_ != nullptr)
    {
        if (munmap((void *)time_surface_ptr_, data_size) == -1)
        {
            RCLCPP_WARN(node_->get_logger(), "Unmap the data pointer has failed.");
        }
    }

    RCLCPP_INFO(node_->get_logger(), "Cleaning the shared memory of time surface memory module");
}

void TimeSurfaceMemoryModule::reset()
{
    std::lock_guard<std::shared_mutex> lock(shm_mutex_);

    if(channel_ == 1)
    {
        memset(time_surface_ptr_, BG_COLOR, sizeof(uint8_t) * width_ * height_ * channel_);
    }
    else if(channel_ == 3)
    {
        memset(time_surface_ptr_, 0, sizeof(uint8_t) * width_ * height_ * channel_);
    }
    event_count_ = 0;
    start_time_stamp_ = 0;
}

void TimeSurfaceMemoryModule::setupModule(
    ROI roi,
    int channel,
    double keep_fraction,
    int timespan)
{
    roi_ = roi;
    width_ = roi.x_end - roi.x_start;
    height_ = roi.y_end - roi.y_start;
    channel_ = channel;
    if(channel_ != 1 && channel_ != 3) {
        throw std::invalid_argument("The channel of the histogram memory module must be 1 or 3");
    }
    keep_fraction_ = keep_fraction;
    if(keep_fraction_ < 0 || keep_fraction_ > 1)
    {
        throw std::invalid_argument("The keep fraction must be between 0 and 1");
    }
    timespan_ = timespan;

    message_.width = width_;
    message_.height = height_;
    message_.channel = channel_;

    std::lock_guard<std::shared_mutex> lock(shm_mutex_);

    auto data_size = sizeof(uint8_t) * width_ * height_ * channel_;
    if(channel_ == 1)
    {
        time_surface_ptr_ = static_cast<uint8_t *>(createShm(data_size, BG_COLOR));
    }
    else if(channel_ == 3)
    {
        time_surface_ptr_ = static_cast<uint8_t *>(createShm(data_size, 0));
    }

    initialized_ = true;
}

void TimeSurfaceMemoryModule::processEvent(const Event *event_ptr)
{
    if (!initialized_ || event_ptr->timestamp < start_time_stamp_ ||
        event_ptr->x < roi_.x_start || event_ptr->x >= roi_.x_end ||
        event_ptr->y < roi_.y_start || event_ptr->y >= roi_.y_end)
    {
        return;
    }


    int index = ((event_ptr->y - roi_.y_start) * width_ + (event_ptr->x - roi_.x_start)) * channel_;
    auto ptr = time_surface_ptr_ + index;
    switch (channel_)
    {
    case 1:
    {
        ptr[0] = event_ptr->polarity ? POSITIVE_COLOR : NEGATIVE_COLOR;
        break;
    }
    case 3:
    {
        ptr[(3 - int(event_ptr->polarity)) % 3] = POSITIVE_COLOR;
        ptr[(3 - int(!event_ptr->polarity)) % 3] = 0;
        break;
    }
    default:
        break;
    }

    event_count_++;
}

void TimeSurfaceMemoryModule::processEvents(const Event *begin, const Event *end)
{
    std::lock_guard<std::shared_mutex> lock(shm_mutex_);

    for (auto it = begin; it != end; it++)
    {
        processEvent(it);
    }
}

void TimeSurfaceMemoryModule::recordTimeStamp(long long time_stamp)
{
    start_time_stamp_ = time_stamp + timespan_ * (1 - keep_fraction_);
}

void TimeSurfaceMemoryModule::setTimespan(int timespan)
{
    timespan_ = timespan;
}

void TimeSurfaceMemoryModule::setupMessage()
{
    message_.identifier = shm_file_;
    message_.header.frame_id = identifier_;
    message_.header.stamp = node_->now();

    std::lock_guard<std::shared_mutex> lock(shm_mutex_);

    auto data_size = sizeof(uint8_t) * width_ * height_ * channel_;
    if (time_surface_ptr_ != nullptr)
    {
        if (munmap((void *)time_surface_ptr_, data_size) == -1)
        {
            RCLCPP_WARN(node_->get_logger(), "Unmap the data pointer has failed.");
        }
    }

    if(channel_ == 1)
    {
        time_surface_ptr_ = static_cast<uint8_t *>(createShm(data_size, BG_COLOR));
    }
    else if(channel_ == 3)
    {
        time_surface_ptr_ = static_cast<uint8_t *>(createShm(data_size, 0));
    }
}