#include "dvsense_ros2_publisher/Modules.hpp"
#include <fstream>
#include <sys/stat.h>

static constexpr size_t DATA_SIZE = 1'500'000;        // An assumed number of events in each event array to start with

EventMemoryModule::EventMemoryModule(
    rclcpp::Node *node,
    const std::string identifier,
    const std::string topic_name,
    const size_t history_depth,
    double lifetime) : EventTopicModule(node, identifier, topic_name, history_depth, lifetime),
                       event_ptr_(nullptr),
                       accumulate_time_start_(0),
                       reserved_data_multiple_(1)
{
    timer_adjust_ = node_->create_wall_timer(std::chrono::milliseconds(33), std::bind(&EventMemoryModule::adjust, this));
}

EventMemoryModule::~EventMemoryModule()
{
    std::lock_guard<std::shared_mutex> lock(shm_mutex_);

    // 使用正确的映射大小进行解映射
    auto data_size = sizeof(Event) * DATA_SIZE * reserved_data_multiple_;
    if (event_ptr_ != nullptr)
    {
        if (munmap((void *)event_ptr_, data_size) == -1)
        {
            RCLCPP_WARN(node_->get_logger(), "Unmap the data pointer has failed.");
        }
    }

    RCLCPP_INFO(node_->get_logger(), "Cleaning the shared memory of event memory module");
}

void EventMemoryModule::setupModule(
    ROI roi,
    double spatial_sample_rate,
    int temporal_sample_rate_min,
    size_t target_num_events_per_sec,
    int timespan)
{
    roi_ = roi;
    spatial_sample_rate_ = spatial_sample_rate;
    temporal_sample_rate_min_ = temporal_sample_rate_min;
    temporal_sample_rate_ = temporal_sample_rate_min;
    target_num_events_per_sec_ = target_num_events_per_sec;
    timespan_ = timespan;

    std::lock_guard<std::shared_mutex> lock(shm_mutex_);

    initialized_ = true;
    auto data_size = sizeof(Event) * DATA_SIZE;
    event_ptr_ = static_cast<Event *>(createShm(data_size, -1));
}

void EventMemoryModule::reset()
{
    std::lock_guard<std::shared_mutex> lock(shm_mutex_);

    event_count_ = 0;
    message_count_ = 0;
    accumulate_time_start_ = 0;
    events_num_list_.clear();
}

void EventMemoryModule::processEvent(const Event *it)
{
    if (!initialized_ ||
        it->x < roi_.x_start || it->x >= roi_.x_end ||
        it->y < roi_.y_start || it->y >= roi_.y_end)
    {
        return;
    }

    if (event_count_ >= DATA_SIZE * reserved_data_multiple_)
    {
        struct stat shm_stat;
        if (fstat(shm_fd_, &shm_stat) == -1) {
            RCLCPP_ERROR(node_->get_logger(), "Failed to get shared memory size: %s", strerror(errno));
            return;
        }
        
        // 解映射当前内存
        auto current_data_size = sizeof(Event) * DATA_SIZE * reserved_data_multiple_;
        if (munmap((void *)event_ptr_, current_data_size) == -1) {
            RCLCPP_ERROR(node_->get_logger(), "Failed to unmap shared memory: %s", strerror(errno));
            return;
        }
        
        // 扩展共享内存
        reserved_data_multiple_++;
        auto new_data_size = sizeof(Event) * DATA_SIZE * reserved_data_multiple_;
        int ret = ftruncate(shm_fd_, new_data_size);
        if (ret == -1) {
            RCLCPP_ERROR(node_->get_logger(), "Failed to resize shared memory: %s", strerror(errno));
            return;
        }
        
        // 重新映射内存
        void *new_ptr = mmap(0, new_data_size, PROT_WRITE, MAP_SHARED, shm_fd_, 0);
        if (new_ptr == MAP_FAILED) {
            RCLCPP_ERROR(node_->get_logger(), "Failed to remap shared memory: %s", strerror(errno));
            return;
        }
        
        event_ptr_ = static_cast<Event *>(new_ptr);
        RCLCPP_DEBUG(node_->get_logger(), "Resized shared memory from %ld to %ld, success: %d", shm_stat.st_size, new_data_size, ret);
    }
    
    // 边界检查
    if (event_count_ >= DATA_SIZE * reserved_data_multiple_) {
        RCLCPP_WARN(node_->get_logger(), "Event count exceeds allocated memory, skipping event");
        return;
    }
    
    accumulate_time_start_ = accumulate_time_start_ == 0 ? it->timestamp : accumulate_time_start_;

    if (temporal_sample_rate_ > 1)
    {
        long long time_diff = it->timestamp - accumulate_time_start_;
        if (time_diff != 0)
        { // Only process when time matches exactly
            while (time_diff > 0)
            {
                accumulate_time_start_ += static_cast<int64_t>(temporal_sample_rate_);
                time_diff = it->timestamp - accumulate_time_start_;
            }
            return;
        }

        int x = (it->x - roi_.x_start) / spatial_sample_rate_;
        int y = (it->y - roi_.y_start) / spatial_sample_rate_;

        event_ptr_[event_count_].x = static_cast<uint16_t>(x);
        event_ptr_[event_count_].y = static_cast<uint16_t>(y);
        event_ptr_[event_count_].timestamp = it->timestamp;
        event_ptr_[event_count_].polarity = it->polarity;

        event_count_++;
    }
    else
    {
        int x = (it->x - roi_.x_start) / spatial_sample_rate_;
        int y = (it->y - roi_.y_start) / spatial_sample_rate_;

        event_ptr_[event_count_].x = static_cast<uint16_t>(x);
        event_ptr_[event_count_].y = static_cast<uint16_t>(y);
        event_ptr_[event_count_].timestamp = it->timestamp;
        event_ptr_[event_count_].polarity = it->polarity;

        event_count_++;
    }
}

void EventMemoryModule::processEvents(const Event *begin, const Event *end)
{
    std::lock_guard<std::shared_mutex> lock(shm_mutex_);

    for (const Event *it = begin; it != end; it++)
    {
        processEvent(it);
    }
    message_.header.stamp = node_->now();
}

void EventMemoryModule::recordEventCount(size_t n_events)
{
    if (!initialized_ || target_num_events_per_sec_ == 0)
    {
        return;
    }

    events_num_list_.push_front(n_events);
}

void EventMemoryModule::setTimespan(int timespan)
{
    timespan_ = timespan;
}

void EventMemoryModule::setupMessage()
{
    if (!initialized_)
    {
        return;
    }

    std::lock_guard<std::shared_mutex> lock(shm_mutex_);

    message_.identifier = shm_file_;
    message_.length = event_count_;
    message_.header.frame_id = identifier_;
    message_.spatial_sample_rate = spatial_sample_rate_;
    ftruncate(shm_fd_, sizeof(Event) * event_count_);

    // 使用正确的映射大小进行解映射
    auto current_data_size = sizeof(Event) * DATA_SIZE * reserved_data_multiple_;
    if (event_ptr_ != nullptr)
    {
        if (munmap((void *)event_ptr_, current_data_size) == -1)
        {
            RCLCPP_WARN(node_->get_logger(), "Unmap the data pointer has failed.");
        }
    }

    auto data_size = sizeof(Event) * DATA_SIZE;
    event_ptr_ = static_cast<Event *>(createShm(data_size, -1));
    reserved_data_multiple_ = 1;
}

void EventMemoryModule::adjust()
{
    // adjust the temporal sample rate
    // RCLCPP_INFO(node_->get_logger(), "Adjusting the temporal sample rate, the size of events_num_list_ is %lu", events_num_list_.size());
    if (!initialized_)
    {
        return;
    }

    if (target_num_events_per_sec_ != 0)
    {
        int num_targets = SEC_TO_MICROSEC / timespan_;
        if (events_num_list_.size() >= static_cast<size_t>(num_targets))
        {
            double num_sum = 0.0;
            size_t group_size = events_num_list_.size() / 3; // Split into 3 groups
            
            // Recent third
            double recent_sum = std::accumulate(events_num_list_.begin(), 
                                              events_num_list_.begin() + group_size, 0.0);
            num_sum += recent_sum * 1.5;  // 60% weight to recent events
            
            // Middle third
            double mid_sum = std::accumulate(events_num_list_.begin() + group_size,
                                           events_num_list_.begin() + 2 * group_size, 0.0);
            num_sum += mid_sum * 1.2;     // 30% weight to middle events
            
            // Oldest third
            double old_sum = std::accumulate(events_num_list_.begin() + 2 * group_size,
                                           events_num_list_.end(), 0.0);
            num_sum += old_sum * 0.3;     // 10% weight to oldest events
            
            double average_num = num_sum / events_num_list_.size();
            double frac = average_num / ((double)target_num_events_per_sec_ / (double)num_targets);
            temporal_sample_rate_ = std::max(temporal_sample_rate_min_, (int)frac);
            RCLCPP_DEBUG(node_->get_logger(), "Adjusted the temporal_sample_rate to %d", temporal_sample_rate_);

            if (events_num_list_.size() >= num_targets) 
            {
                events_num_list_.erase(events_num_list_.begin() + num_targets, events_num_list_.end());
            }
        }
    }
}