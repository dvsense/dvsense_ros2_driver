#include <dvsense_ros2_publisher/DvsenseRos2Publisher.h>
#include <DvsenseDriver/FileReader/DvsFileReader.h>

template <class T>
void DvsenseRos2Publisher::declareParam(const std::string &name,
                                         const T &default_value,
                                         const std::string &description)
{
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.description = description;
    this->declare_parameter(name, default_value, desc);
}

void DvsenseRos2Publisher::setGeneralParams()
{
    declareParam<int64_t>("timespan", 10000, "The timespan for accumulating the events per event array, the unit is us");
    timespan_ = get_parameter("timespan").as_int();
    ts_cutoff_ = timespan_;

    declareParam<std::string>("identifier", "", "A string as an identifier, which helps distinguish from others");
    identifier_ = get_parameter("identifier").as_string();

    declareParam<std::string>("raw_file", "", "The path of .raw file, then the camera will be read from the .raw file");
    raw_file_ = get_parameter("raw_file").as_string();
}

void DvsenseRos2Publisher::setCameraParams() {
    declareParam<double>("roi.width_fraction", 1.0, "The fraction of the width of the ROI");
    width_fraction_ = get_parameter("roi.width_fraction").as_double();

    declareParam<double>("roi.height_fraction", 1.0, "The fraction of the height of the ROI");
    height_fraction_ = get_parameter("roi.height_fraction").as_double();
    assert(width_fraction_ > 0 && width_fraction_ <= 1.0 && height_fraction_ > 0 && height_fraction_ <= 1.0);

    // Show basic config info of the camera
    dvsense::CameraDescription config = camera_ptr_->getDvsDesc();
    uint16_t camera_height = camera_ptr_->getHeight();
    uint16_t camera_width = camera_ptr_->getWidth();

    unsigned short x_start = (1-width_fraction_)/2*camera_width;
    unsigned short y_start = (1-height_fraction_)/2*camera_height;
    unsigned short x_end = x_start + width_fraction_*camera_width;
    unsigned short y_end = y_start + height_fraction_*camera_height;
    roi_.x_start = x_start;
    roi_.x_end = x_end;
    roi_.y_start = y_start;
    roi_.y_end = y_end;

    RCLCPP_INFO(this->get_logger(), "[CONF] Width:%i, Height:%i",
            x_end - x_start, y_end - y_start);
    RCLCPP_INFO(this->get_logger(), "[CONF] Serial number: %s", config.serial.c_str());

    camera_info_.width = uint32_t(x_end - x_start);
    camera_info_.height = uint32_t(y_end - y_start);
    camera_info_.header.frame_id = identifier_;

    declareParam<std::string>("camera.trail_filter_type", "STC_CUT_TRAIL", "The trail filter mode");
    std::string trail_filter_type = get_parameter("camera.trail_filter_type").as_string();

    declareParam<int>("camera.trail_filter_threshold", 50, "The trail filter threshold");
    int trail_filter_threshold = get_parameter("camera.trail_filter_threshold").as_int();
    if (trail_filter_threshold < 1 || trail_filter_threshold > 100)
    {
        trail_filter_threshold = 50;
    }

    declareParam<bool>("camera.trail_filter_enabled", false, "Whether to enable trail filter");
    bool trail_filter_enabled = get_parameter("camera.trail_filter_enabled").as_bool();
    if (raw_file_.compare("") != 0)
    {
        trail_filter_enabled = false;
    }

    camera_settings_.trail_filter.setParams(trail_filter_enabled, trail_filter_threshold, trail_filter_type);

    declareParam<bool>("camera.erc_enabled", false, "Whether to enable event rate control");
    bool erc_enabled = get_parameter("camera.erc_enabled").as_bool();

    declareParam<int>("camera.erc_rate", 45000000, "The maximum event rate");
    int erc_rate = get_parameter("camera.erc_rate").as_int();

    if(erc_enabled) {
        RCLCPP_INFO(this->get_logger(), "[CONF] ERC: %d", erc_rate);
    }
    camera_settings_.erc.setParams(erc_enabled, erc_rate);

    declareParam<int>("camera.bias_diff", 0, "The difference of bias for the diff");
    int bias_diff = get_parameter("camera.bias_diff").as_int();

    declareParam<int>("camera.bias_diff_on", 0, "The difference of bias for the diff on");
    int bias_diff_on = get_parameter("camera.bias_diff_on").as_int();

    declareParam<int>("camera.bias_diff_off", 0, "The difference of bias for the diff off");
    int bias_diff_off = get_parameter("camera.bias_diff_off").as_int();

    declareParam<int>("camera.bias_fo", 0, "The difference of bias for the fo");
    int bias_fo = get_parameter("camera.bias_fo").as_int();

    declareParam<int>("camera.bias_hpf", 0, "The difference of bias for the hpf");
    int bias_hpf = get_parameter("camera.bias_hpf").as_int();

    declareParam<int>("camera.bias_refr", 0, "The difference of bias for the refr");
    int bias_refr = get_parameter("camera.bias_refr").as_int();

    camera_settings_.biases.setParams(bias_diff, bias_diff_on, bias_diff_off, bias_fo, bias_hpf, bias_refr);
}

void DvsenseRos2Publisher::setEventMemoryParams()
{
    declareParam<bool>("event_memory_module.on_off", true, "Whether to enable the event memory module");
    bool event_memory_on = get_parameter("event_memory_module.on_off").as_bool();

    if (!event_memory_on)
    {
        return;
    }

    declareParam<std::string>("event_memory_module.topic_name", "event_memory", "The topic name for the event memory");
    std::string topic_event_memory = get_parameter("event_memory_module.topic_name").as_string();

    declareParam<double>("event_memory_module.spatial_sample_rate", 1, "The sub-sample rate for obtaining events in spatial domain");
    double spatial_sample_rate = get_parameter("event_memory_module.spatial_sample_rate").as_double();

    declareParam<int>("event_memory_module.temporal_sample_rate_min", 1, "The sub-sample rate for obtaining events in temporal domain");
    int temporal_sample_rate_min = get_parameter("event_memory_module.temporal_sample_rate_min").as_int();

    declareParam<int>("event_memory_module.target_num_events_per_sec", 360000, "This number controls the final target number of events written in shared memory");
    int target_num_events_per_sec = get_parameter("event_memory_module.target_num_events_per_sec").as_int();

    event_memory_module_ = std::make_unique<EventMemoryModule>(this, identifier_, topic_event_memory, QOS_QUEUE, CLEAN_TIME_SPAN_SEC);
    event_memory_module_->setupModule(roi_, spatial_sample_rate, temporal_sample_rate_min, target_num_events_per_sec, timespan_);
}

void DvsenseRos2Publisher::setHistogramMemoryParams()
{
    declareParam<bool>("histogram_memory_module.on_off", true, "Whether to enable the histogram memory module");
    bool histogram_memory_on = get_parameter("histogram_memory_module.on_off").as_bool();

    if (!histogram_memory_on)
    {
        return;
    }

    declareParam<std::string>("histogram_memory_module.topic_name", "histogram_memory", "The topic name for the histogram memory");
    std::string topic_histogram_memory = get_parameter("histogram_memory_module.topic_name").as_string();

    declareParam<int>("histogram_memory_module.channel", 1, "The number of channel for histogram, only support 1 to 3");
    int channel = get_parameter("histogram_memory_module.channel").as_int();

    declareParam<double>("histogram_memory_module.keep_fraction", 0.5, "The fraction of the time surface memory to keep");
    double keep_fraction = get_parameter("histogram_memory_module.keep_fraction").as_double();

    histogram_memory_module_ = std::make_unique<HistogramMemoryModule>(this, identifier_, topic_histogram_memory, QOS_QUEUE, CLEAN_TIME_SPAN_SEC);
    histogram_memory_module_->setupModule(roi_, channel, keep_fraction, timespan_);
}

void DvsenseRos2Publisher::setTimeSurfaceMemoryParams()
{
    declareParam<bool>("time_surface_memory_module.on_off", true, "Whether to enable the time surface memory module");
    bool time_surface_memory_on = get_parameter("time_surface_memory_module.on_off").as_bool();

    if (!time_surface_memory_on)
    {
        return;
    }

    declareParam<std::string>("time_surface_memory_module.topic_name", "time_surface_memory", "The topic name for the time surface memory");
    std::string topic_time_surface_memory = get_parameter("time_surface_memory_module.topic_name").as_string();

    declareParam<int>("time_surface_memory_module.channel", 1, "The number of channel for time surface, only support 1 to 3");
    int channel = get_parameter("time_surface_memory_module.channel").as_int();

    declareParam<double>("time_surface_memory_module.keep_fraction", 0.5, "The fraction of the time surface memory to keep");
    double keep_fraction = get_parameter("time_surface_memory_module.keep_fraction").as_double();

    time_surface_memory_module_ = std::make_unique<TimeSurfaceMemoryModule>(this, identifier_, topic_time_surface_memory, QOS_QUEUE, CLEAN_TIME_SPAN_SEC);
    time_surface_memory_module_->setupModule(roi_, channel, keep_fraction, timespan_);
}

void DvsenseRos2Publisher::setEventToImageParams()
{
    declareParam<bool>("event_to_image_module.on_off", false, "Whether to enable the event to image module");
    bool event_to_image_on = get_parameter("event_to_image_module.on_off").as_bool();

    if(!event_to_image_on)
    {
        return;
    }

    declareParam<std::string>("event_to_image_module.topic_name", "event_frame", "The topic name for the event frame");
    std::string topic_event_to_image = get_parameter("event_to_image_module.topic_name").as_string();

    declareParam<std::string>("event_to_image_module.image_type", "time_surface", "The type of the image");
    std::string image_type = get_parameter("event_to_image_module.image_type").as_string();

    declareParam<int>("event_to_image_module.channel", 1, "The number of channel for the image");
    int channel = get_parameter("event_to_image_module.channel").as_int();

    declareParam<double>("event_to_image_module.keep_fraction", 1.0, "The fraction of the image to keep");
    double keep_fraction = get_parameter("event_to_image_module.keep_fraction").as_double();

    event_to_image_module_ = std::make_unique<Event2ImageModule>(this, identifier_, topic_event_to_image, QOS_QUEUE);
    event_to_image_module_->setupModule(image_type, roi_, channel, keep_fraction, timespan_);
}

// set up all the parameters
void DvsenseRos2Publisher::setParams()
{
    setCameraParams();
    setCamera();
    setEventMemoryParams();
    setHistogramMemoryParams();
    setTimeSurfaceMemoryParams();
    setEventToImageParams();
}

// initialize the node
DvsenseRos2Publisher::DvsenseRos2Publisher(const rclcpp::NodeOptions &options) : Node("dvsense_ros2_publisher_node", options),
                                               timespan_(0),
                                               ts_cutoff_(0),
                                               write_flag_(true),
                                               cd_callback_id_(0)
{
    // read parameters from the parameter server
    setGeneralParams();


    while (!openCamera())
    {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        RCLCPP_INFO(this->get_logger(), "Trying to open the camera");
    }

    // set up the params
    setParams();

    // set up the camera info publisher
    const std::string topic_camera_info = identifier_ + "/camera_info";

    camera_info_publisher_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(
        topic_camera_info, rclcpp::QoS(rclcpp::KeepLast(QOS_QUEUE)).best_effort().durability_volatile());

    camera_info_service_ = this->create_service<camera_interfaces::srv::CameraInfo>(
        identifier_ + "/camera_info_srv", std::bind(&DvsenseRos2Publisher::cameraInfoServiceCallback, this, std::placeholders::_1, std::placeholders::_2));

    set_biases_service_ = this->create_service<camera_interfaces::srv::SetBiases>(
        identifier_ + "/set_biases_srv", std::bind(&DvsenseRos2Publisher::setBiasesServiceCallback, this, std::placeholders::_1, std::placeholders::_2));

    set_erc_service_ = this->create_service<camera_interfaces::srv::SetErc>(
        identifier_ + "/set_erc_srv", std::bind(&DvsenseRos2Publisher::setErcServiceCallback, this, std::placeholders::_1, std::placeholders::_2));

    set_trail_filter_service_ = this->create_service<camera_interfaces::srv::SetTrailFilter>(
        identifier_ + "/set_trail_filter_srv", std::bind(&DvsenseRos2Publisher::setTrailFilterServiceCallback, this, std::placeholders::_1, std::placeholders::_2));
    
    set_time_span_service_ = this->create_service<camera_interfaces::srv::SetTimeSpan>(
        identifier_ + "/set_time_span_srv", std::bind(&DvsenseRos2Publisher::setTimeSpanServiceCallback, this, std::placeholders::_1, std::placeholders::_2));

    int ret = camera_ptr_->start();
    if (ret < 0)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to start the camera, error code: %d", ret);
        throw std::runtime_error("Failed to start the camera");
    }

    timer_publish_ = create_wall_timer(std::chrono::milliseconds(33), std::bind(&DvsenseRos2Publisher::publishCameraInfo, this));
}

DvsenseRos2Publisher::~DvsenseRos2Publisher()
{
    if (camera_ptr_)
    {
        camera_ptr_->stop();
        camera_ptr_.reset();
    }
}

void DvsenseRos2Publisher::publishCameraInfo()
{
    if (camera_ptr_ && !camera_ptr_->isConnected())
    {
        write_flag_ = false;
        try
        {
            reopenCamera();
        }
        catch (...)
        {
            RCLCPP_WARN(this->get_logger(), "Reopen failed, try again");
            std::this_thread::sleep_for(std::chrono::seconds(1));
            return;
        }
    }

    if (camera_info_publisher_->get_subscription_count() > 0)
    {
        camera_info_.header.stamp = this->now();
        camera_info_publisher_->publish(camera_info_);
    }
}

void DvsenseRos2Publisher::publishData()
{
    if (event_memory_module_)
    {
        event_memory_module_->recordEventCount(event_count_);
        event_memory_module_->publish();
    }
    if (histogram_memory_module_)
    {
        histogram_memory_module_->recordTimeStamp(ts_cutoff_);
        histogram_memory_module_->publish();
    }
    if (time_surface_memory_module_)
    {
        time_surface_memory_module_->recordTimeStamp(ts_cutoff_);
        time_surface_memory_module_->publish();
    }
    if (event_to_image_module_)
    {
        event_to_image_module_->recordTimeStamp(ts_cutoff_);
        event_to_image_module_->publish();
    }
}

bool DvsenseRos2Publisher::openCamera()
{
    bool is_opened = false;

    // Initialize the camera instance
    try
    {
        if (raw_file_.empty())
        {
            dvsense::DvsCameraManager camera_manager;
            std::vector<dvsense::CameraDescription> camera_descs = camera_manager.getCameraDescs();

            if(camera_descs.empty())
            {
                RCLCPP_ERROR(this->get_logger(), "No camera found");
                return false;
            }

            camera_ptr_ = camera_manager.openCamera(camera_descs[0].serial);
        }
        else
        {
            throw std::runtime_error("Raw file playback is not supported yet");
        }

        // Add a callback function to accumulate the events in the timespan
        cd_callback_id_ = camera_ptr_->addEventsStreamHandleCallback([&](Event* begin, Event* end)
        {
            if(begin->timestamp > ts_cutoff_) 
            {
                publishData();
                event_count_ = 0;

                while(begin->timestamp > ts_cutoff_)
                {
                    ts_cutoff_ += timespan_;
                    RCLCPP_DEBUG(this->get_logger(), "CONDITION 1: ts_cutoff_ %ld", ts_cutoff_);
                }
            }

            if(std::prev(end)->timestamp < ts_cutoff_)
            {
                accumulateEvents(begin, end);
            }
            else if(begin->timestamp < ts_cutoff_ && std::prev(end)->timestamp >= ts_cutoff_)
            {
                auto tmp_begin = begin;
                
                auto end_ts = std::prev(end)->timestamp;
                while(ts_cutoff_ < end_ts)
                {
                    auto it = std::upper_bound(tmp_begin, end, ts_cutoff_, [&](const dvsense::TimeStamp& ts, const Event& event) 
                    {
                        return ts < event.timestamp;
                    });
                    accumulateEvents(tmp_begin, it);
                    publishData();
                    event_count_ = 0;
                    ts_cutoff_ += timespan_;
                    tmp_begin = it;

                    RCLCPP_DEBUG(this->get_logger(), "CONDITION 2: ts_cutoff_ %ld", ts_cutoff_);
                }

                accumulateEvents(tmp_begin, end);
            }
        });

        is_opened = true;
    }
    catch (...)
    {
        RCLCPP_WARN(this->get_logger(), "Failed to open the camera");
    }
    return is_opened;
}

void DvsenseRos2Publisher::reopenCamera()
{
    // re-assign the camera and reset the reslicer
    camera_ptr_->stop();
    camera_ptr_.reset();
    while (!openCamera())
    {
        RCLCPP_INFO(this->get_logger(), "Trying to open the camera");
        std::this_thread::sleep_for(std::chrono::milliseconds(REST_TIME_SPAN));
    }

    setCamera();

    if(event_memory_module_)
    {
        event_memory_module_->reset();
    }

    if(histogram_memory_module_)
    {
        histogram_memory_module_->reset();
    }

    if(time_surface_memory_module_)
    {
        time_surface_memory_module_->reset();
    }

    if(event_to_image_module_)
    {
        event_to_image_module_->reset();
    }

    event_count_ = 0;
    ts_cutoff_ = 0;

    camera_ptr_->start();

    // reset flags and counters
    write_flag_ = true;
}

// when the events arrive, accumulate them into the array
template <typename InputIt>
void DvsenseRos2Publisher::accumulateEvents(InputIt iter_start, InputIt iter_end)
{
    // prevent memory leak when replugging the camera
    if (!write_flag_)
    {
        RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 100, "Banned from writing and current size is: %lu", iter_end - iter_start);
        return;
    }

    if (iter_start == iter_end)
    {
        return;
    }

    try
    {
        if (event_memory_module_)
        {
            event_memory_module_->processEvents(iter_start, iter_end);
        }
        if (histogram_memory_module_)
        {
            histogram_memory_module_->processEvents(iter_start, iter_end);
        }
        if (time_surface_memory_module_)
        {
            time_surface_memory_module_->processEvents(iter_start, iter_end);
        }
        if (event_to_image_module_)
        {
            event_to_image_module_->processEvents(iter_start, iter_end);
        }

        event_count_ += iter_end - iter_start;
    }
    catch (std::exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to write to shared memory, the error is %s", e.what());
    }
}

void DvsenseRos2Publisher::cameraInfoServiceCallback(const camera_interfaces::srv::CameraInfo::Request::SharedPtr request,
                                                        camera_interfaces::srv::CameraInfo::Response::SharedPtr response) {
    response->width = camera_info_.width;
    response->height = camera_info_.height;
}

void DvsenseRos2Publisher::setBiasesServiceCallback(const camera_interfaces::srv::SetBiases::Request::SharedPtr request,
                                                        camera_interfaces::srv::SetBiases::Response::SharedPtr response) {
    camera_settings_.biases.setParams(request->bias_diff, 
                                       request->bias_diff_on, 
                                       request->bias_diff_off, 
                                       request->bias_fo, 
                                       request->bias_hpf, 
                                       request->bias_refr);
    response->success = setBiases();
}

void DvsenseRos2Publisher::setErcServiceCallback(const camera_interfaces::srv::SetErc::Request::SharedPtr request,
                                                    camera_interfaces::srv::SetErc::Response::SharedPtr response) {
    camera_settings_.erc.setParams(request->enabled, request->rate);
    response->success = setErc();
}

void DvsenseRos2Publisher::setTrailFilterServiceCallback(const camera_interfaces::srv::SetTrailFilter::Request::SharedPtr request,
                                                            camera_interfaces::srv::SetTrailFilter::Response::SharedPtr response) {
    camera_settings_.trail_filter.setParams(request->enabled, request->threshold, request->filter_type);
    response->success = setTrailFilter();
}

void DvsenseRos2Publisher::setTimeSpanServiceCallback(const camera_interfaces::srv::SetTimeSpan::Request::SharedPtr request,
                                                          camera_interfaces::srv::SetTimeSpan::Response::SharedPtr response) {
    if(request->timespan < 10 || request->timespan > 1000000) {
        RCLCPP_WARN(this->get_logger(), "The timespan is out of range, please set it between 10 and 1000000");
        response->success = false;
        return;
    }

    
    timespan_ = request->timespan;


    if(event_memory_module_) {
        event_memory_module_->setTimespan(timespan_);
    }

    if(histogram_memory_module_) {
        histogram_memory_module_->setTimespan(timespan_);
    }

    if(time_surface_memory_module_) {
        time_surface_memory_module_->setTimespan(timespan_);
    }

    camera_ptr_->start();

    response->success = true;
}

bool DvsenseRos2Publisher::setBiases()
{
    auto tool = camera_ptr_->getTool(dvsense::ToolType::TOOL_BIAS);

    bool ret = tool->setParam("bias_diff", camera_settings_.biases.bias_diff);
    ret &= tool->setParam("bias_diff_on", camera_settings_.biases.bias_diff_on);
    ret &= tool->setParam("bias_diff_off", camera_settings_.biases.bias_diff_off);
    ret &= tool->setParam("bias_fo", camera_settings_.biases.bias_fo);
    ret &= tool->setParam("bias_hpf", camera_settings_.biases.bias_hpf);
    ret &= tool->setParam("bias_refr", camera_settings_.biases.bias_refr);

    return ret;
}

bool DvsenseRos2Publisher::setErc()
{
    auto tool = camera_ptr_->getTool(dvsense::ToolType::TOOL_EVENT_RATE_CONTROL);

    bool ret = tool->setParam("max_event_rate", camera_settings_.erc.rate);
    ret &= tool->setParam("enable", camera_settings_.erc.enable);

    return ret;
}

bool DvsenseRos2Publisher::setTrailFilter()
{
    auto tool = camera_ptr_->getTool(dvsense::ToolType::TOOL_EVENT_TRAIL_FILTER);
    bool ret = tool->setParam("threshold", camera_settings_.trail_filter.threshold);
    ret &= tool->setParam("type", camera_settings_.trail_filter.type);
    ret &= tool->setParam("enable", camera_settings_.trail_filter.enable);

    return ret;
}

void DvsenseRos2Publisher::setCamera()
{
    try
    {
        if(raw_file_.empty()) 
        {
            setTrailFilter();
        }
    }
    catch (...)
    {
        RCLCPP_WARN(this->get_logger(), "Failed to set the trail filter");
    }


    try
    {
        if(raw_file_.empty()) 
        {
            setErc();
        }
    }
    catch (...)
    {
        RCLCPP_WARN(this->get_logger(), "Failed to set the erc");
    }
    

    try
    {
        if(raw_file_.empty()) 
        {
            setBiases();
        }
    }
    catch (...)
    {
        RCLCPP_WARN(this->get_logger(), "Failed to set the biases");
    }
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true);
    auto node = std::make_shared<DvsenseRos2Publisher>(options);

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);

    executor.spin();

    // Ensure proper cleanup
    node.reset();
    rclcpp::shutdown();
    return 0;
}