#include "dvsense_ros2_publisher/Modules.hpp"
#include <sensor_msgs/image_encodings.hpp>

Event2ImageModule::Event2ImageModule(
    rclcpp::Node *node,
    const std::string identifier,
    const std::string topic_name,
    const size_t history_depth) 
    : node_(node), 
      initialized_(false),
      identifier_(identifier), 
      topic_name_(topic_name), 
      image_type_("time_surface"),
      keep_fraction_(1.0),
      timespan_(10000),
      start_time_stamp_(0),
      width_(0),
      height_(0),
      channel_(1)
{
    publisher_ = node_->create_publisher<sensor_msgs::msg::Image>(
        identifier + "/" + topic_name, rclcpp::QoS(rclcpp::KeepLast(history_depth)));
}

Event2ImageModule::~Event2ImageModule()
{
    
}

void Event2ImageModule::reset()
{
    if(image_msg_ptr_)
    {
        image_msg_ptr_->data.clear();
    }
    start_time_stamp_ = 0;
}

void Event2ImageModule::setupModule(std::string image_type, ROI roi, int channel, double keep_fraction, int timespan)
{
    image_type_ = image_type;
    if(image_type_ != "time_surface" && image_type_ != "histogram")
    {
        throw std::invalid_argument("The image type must be time_surface or histogram");
    }
    roi_ = roi;
    keep_fraction_ = keep_fraction;
    timespan_ = timespan;

    width_ = roi.x_end - roi.x_start;
    height_ = roi.y_end - roi.y_start;
    channel_ = channel;
    if(channel_ != 1 && channel_ != 3)
    {
        throw std::invalid_argument("The channel must be 1 or 3");
    }

    image_msg_ptr_ = std::make_unique<sensor_msgs::msg::Image>();
    if(channel_ == 1)
    {
        image_msg_ptr_->data.resize(width_ * height_ * channel_, BG_COLOR);
    }
    else if(channel_ == 3)
    {
        image_msg_ptr_->data.resize(width_ * height_ * channel_, 0);
    }

    initialized_ = true;
}

void Event2ImageModule::processEvent(const Event *event_ptr)
{
    if(image_type_ == "time_surface")
    {
        stackTimeSurface(event_ptr);
    }
    else if(image_type_ == "histogram")
    {
        stackHistogram(event_ptr);
    }
}

void Event2ImageModule::processEvents(const Event *begin, const Event *end)
{
    for(auto it = begin; it != end; it++)
    {
        processEvent(it);
    }
    image_msg_ptr_->header.stamp = node_->now();
}

void Event2ImageModule::publish()
{
    if(image_msg_ptr_ && initialized_)
    {
        setupMessage();
        
        publisher_->publish(std::move(image_msg_ptr_));

        image_msg_ptr_ = std::make_unique<sensor_msgs::msg::Image>();
        if(channel_ == 1)
        {
            image_msg_ptr_->data.resize(width_ * height_ * channel_, BG_COLOR);
        }
        else if(channel_ == 3)
        {
            image_msg_ptr_->data.resize(width_ * height_ * channel_, 0);
        }
    }
}

void Event2ImageModule::recordTimeStamp(long long time_stamp)
{
    start_time_stamp_ = time_stamp + timespan_ * (1 - keep_fraction_);
}

void Event2ImageModule::setTimespan(int timespan)
{
    timespan_ = timespan;
}

void Event2ImageModule::stackTimeSurface(const Event *event_ptr)
{
    if (!initialized_ || event_ptr->timestamp < start_time_stamp_ ||
        event_ptr->x < roi_.x_start || event_ptr->x >= roi_.x_end ||
        event_ptr->y < roi_.y_start || event_ptr->y >= roi_.y_end)
    {
        return;
    }


    int index = ((event_ptr->y - roi_.y_start) * width_ + (event_ptr->x - roi_.x_start)) * channel_;
    auto ptr = image_msg_ptr_->data.data() + index;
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
}

void Event2ImageModule::stackHistogram(const Event *event_ptr)
{
    if (!initialized_ || event_ptr->timestamp < start_time_stamp_ ||
        event_ptr->x < roi_.x_start || event_ptr->x >= roi_.x_end ||
        event_ptr->y < roi_.y_start || event_ptr->y >= roi_.y_end)
    {
        return;
    }

    int index = ((event_ptr->y - roi_.y_start) * width_ + (event_ptr->x - roi_.x_start)) * channel_;
    auto ptr = image_msg_ptr_->data.data() + index;
    switch (channel_)
    {
    case 1:
    {
        ptr[0] += ptr[0] < 255 ? 1 : 0;
        break;
    }
    case 3:
    {
        int channel = (3 - int(event_ptr->polarity)) % 3;
        ptr[channel] += ptr[channel] < 255 ? 1 : 0;
        break;
    }
    default:
        break;
    }
}

void Event2ImageModule::setupMessage()
{
    image_msg_ptr_->header.frame_id = identifier_;
    image_msg_ptr_->width = width_;
    image_msg_ptr_->height = height_;
    image_msg_ptr_->step = width_ * channel_;
    image_msg_ptr_->encoding = (channel_ == 1) ? sensor_msgs::image_encodings::MONO8 : sensor_msgs::image_encodings::BGR8;
}