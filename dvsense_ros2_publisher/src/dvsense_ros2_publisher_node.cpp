#include <dvsense_ros2_publisher/dvsense_ros2_publisher.h>

template <class T>
void DvsenseRos2Publisher::declare_param(const std::string &name,
                                         const T &default_value,
                                         const std::string &description)
{
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.description = description;
    this->declare_parameter(name, default_value, desc);
}

// set up all the parameters
void DvsenseRos2Publisher::set_params() {
    declare_param<int64_t>("timespan", 1000, "The timespan for accumulating the events per event array, the unit is us");
    int64_t ts = get_parameter("timespan").as_int();
    timespan_ = ts;

    declare_param<std::string>("identifier", "", "A string as an identifier, which helps distinguish from others");
    identifier_ = get_parameter("identifier").as_string();

    declare_param<std::string>("raw_file", "", "The path of .raw file, then the camera will be read from the .raw file");
    raw_file_ = get_parameter("raw_file").as_string();

    declare_param<std::string>("bias_file", "", "The path of .bias file, then the bias settings of the camera will be read from it");
    biases_file_ = get_parameter("bias_file").as_string();

    declare_param<bool>("use_shared_memory", false, "A flag indicating whether we use shared memory to publish data");
    use_shared_memory_ = get_parameter("use_shared_memory").as_bool();
}

// initialize the node
DvsenseRos2Publisher::DvsenseRos2Publisher() : Node("DvsenseRos2Publisher"), event_count_(0), message_count_(0)
{
    // set up the params
    set_params();

    // if we use shared memory, then we should first create a shared memory file
    if(use_shared_memory_) {
        RCLCPP_INFO(this->get_logger(), "Memory size is %lu bytes, each event takes up %lu bytes", 
                                        sizeof(event_msgs::msg::Event) * DATA_SIZE, sizeof(event_msgs::msg::Event));
        create_shared_memory();
    }

    // set up the publishers
    const std::string topic_event_array     = identifier_ + "/event_array";
    const std::string topic_camera_info     = identifier_ + "/camera_info";
    const std::string topic_event_memory    = identifier_ + "/event_memory";
    if(use_shared_memory_) {
        event_memory_publisher_ = this->create_publisher<event_msgs::msg::EventMemory>(
                topic_event_memory, rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile());
    } else {
        event_array_publisher_ = this->create_publisher<event_msgs::msg::EventArray>(
                topic_event_array, rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile());
    }
    
    camera_info_publisher_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(
            topic_camera_info, rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile());

    while(!open_camera()) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        RCLCPP_INFO(this->get_logger(), "Trying to open the camera");
    }

    // Add camera runtime error callback
    camera_.add_runtime_error_callback([&](const Metavision::CameraException &e) { RCLCPP_WARN(this->get_logger(), "%s", e.what()); });
    
    // Show basic config info of the camera
    auto config = camera_.get_camera_configuration();
    auto &geometry = camera_.geometry();
    RCLCPP_INFO(this->get_logger(), "[CONF] Width:%i, Height:%i", geometry.width(), geometry.height());
    RCLCPP_INFO(this->get_logger(), "[CONF] Serial number: %s", config.serial_number.c_str());

    // set up the camera info message
    camera_info_.width = geometry.width();
    camera_info_.height = geometry.height();
    camera_info_.header.frame_id = identifier_;

    // set up the reslicer which helps with accumulating the events into the event_array
    auto condition = Metavision::EventBufferReslicerAlgorithm::Condition::make_n_us(timespan_);
    reslicer_ = Metavision::EventBufferReslicerAlgorithmT<false>(
                [&](__attribute__((unused)) Metavision::EventBufferReslicerAlgorithm::ConditionStatus status,
                    __attribute__((unused)) Metavision::timestamp ts, 
                    __attribute__((unused)) std::size_t nevents) {
                        publish_events();
                        if(use_shared_memory_) {
                            auto data_size = sizeof(event_msgs::msg::Event) * DATA_SIZE;
                            if(munmap(events_ptr_, data_size) == -1) {
                                RCLCPP_WARN(this->get_logger(), "Unmap the data pointer has failed.");
                            }

                            // Queue in line the removal and then create new shared memory file
                            create_shared_memory();
                        } else {
                            event_array_ = event_msgs::msg::EventArray();
                            event_array_.events.reserve(RESERVE_CAPACITY);
                        }
                        
                    }, condition);
}

DvsenseRos2Publisher::~DvsenseRos2Publisher() {
    camera_.stop();
    clean_shared_memory(true);
}

void DvsenseRos2Publisher::create_shared_memory() {
    try {
        // open the shared memory file
        shared_memory_identifier_ = identifier_ + "_idx" + std::to_string(message_count_);
        shm_fd_ = shm_open(shared_memory_identifier_.c_str(), O_CREAT | O_RDWR, S_IRUSR | S_IWUSR);
        shm_queue_.push(SharedMemory(shm_fd_, shared_memory_identifier_, this->now()));

        // truncate the file size to fit the need
        auto data_size = sizeof(event_msgs::msg::Event) * DATA_SIZE;
        ftruncate(shm_fd_, data_size);
        void* tmp_ptr = mmap(0, data_size, PROT_WRITE, MAP_SHARED, shm_fd_, 0);
        events_ptr_ = static_cast<event_msgs::msg::Event*>(tmp_ptr);
        // RCLCPP_DEBUG(this->get_logger(), "Shared memory created");
        RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 100, "Shared memory created");
    } catch(std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to create shared memory, the error is %s", e.what());
    }
}

void DvsenseRos2Publisher::clean_shared_memory(bool clean_all) {
    rclcpp::Time cur_time = this->now();
    RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "current opened shared memory %lu", shm_queue_.size());

    try {
        while(!shm_queue_.empty() && (clean_all || cur_time - shm_queue_.front().t > CLEAN_TIME)) {
            close(shm_queue_.front().shm_fd);
            shm_unlink(shm_queue_.front().file_name.c_str());
            shm_queue_.pop();
        }
    } catch(std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to clean shared memory, the error is %s", e.what());
    }
}

void DvsenseRos2Publisher::publish() {
    // Add a callback function to accumulate the events in the timespan
    camera_.cd().add_callback([&](const Metavision::EventCD* begin, const Metavision::EventCD* end) {
        reslicer_.process_events(begin, end, [&](const Metavision::EventCD* begin, const Metavision::EventCD* end) {
            try {
                accumulate_events(begin, end);
            } catch(...) {
                RCLCPP_ERROR(this->get_logger(), "something went wrong");
            }
        });
    });
    camera_.start();

    rclcpp::Rate loop_rate(10000);
    while(rclcpp::ok()) {
        if(camera_info_publisher_->get_subscription_count() > 0) {
            camera_info_.header.stamp = this->now();
            camera_info_publisher_->publish(camera_info_);
        }

        clean_shared_memory();

        loop_rate.sleep();
    }
}

bool DvsenseRos2Publisher::open_camera() {
    bool is_opened = false;

    // Initialize the camera instance
    try {
        if (raw_file_.empty()) {
            camera_ = Metavision::Camera::from_first_available();

            RCLCPP_DEBUG(this->get_logger(), "[CONF] Loading file from %s", raw_file_.c_str());

            if (!biases_file_.empty()) {
                RCLCPP_INFO(this->get_logger(), "[CONF] Loading bias file: %s", biases_file_.c_str());
                camera_.biases().set_from_file(biases_file_);
            }
        } else {
            camera_ = Metavision::Camera::from_file(raw_file_);
            RCLCPP_INFO(this->get_logger(), "[CONF] Reading from raw file: %s", raw_file_.c_str());
        }

        is_opened = true;
    } catch (Metavision::CameraException &e) { RCLCPP_WARN(this->get_logger(), "%s", e.what()); }
    return is_opened;
}

void DvsenseRos2Publisher::publish_events() {
    if(use_shared_memory_) {
        // configure the event memory info
        event_memory_.identifier = shared_memory_identifier_;
        event_memory_.length = event_count_;
        event_memory_.header.frame_id = identifier_;
        event_memory_.header.stamp = this->now();

        event_memory_publisher_->publish(event_memory_);

        RCLCPP_DEBUG(this->get_logger(), "Cur-message num is %lu", message_count_);
    } else {
        // configure the event array info 
        event_array_.width = camera_info_.width;
        event_array_.height = camera_info_.height;
        event_array_.header.frame_id = identifier_;
        if(event_array_.events.empty()) {
            event_array_.header.stamp = this->now();
        } else {
            event_array_.header.stamp = event_array_.events.back().t;
        }

        event_array_publisher_->publish(event_array_);
        auto timestamp = event_array_.header.stamp;
        RCLCPP_DEBUG(this->get_logger(), "Event array has been published %lu. Curtime: %d.%09d", 
                            event_array_.events.size(), timestamp.sec, timestamp.nanosec % 1000000000);
    }
    message_count_++;
    event_count_ = 0;
}

// when the events arrive, accumulate them into the array
template<typename InputIt>
void DvsenseRos2Publisher::accumulate_events(InputIt iter_start, InputIt iter_end) {
    rclcpp::Time timestamp = this->now();
    auto increase_size = iter_end - iter_start;

    if(use_shared_memory_) {
        // if the shared memory is used, the data will be saved into the shared memory file
        try {
            for(InputIt it = iter_start; it != iter_end; it++, event_count_++) {
                events_ptr_[event_count_].x = reinterpret_cast<uint16_t>(it->x);
                events_ptr_[event_count_].y = reinterpret_cast<uint16_t>(it->y);
                events_ptr_[event_count_].t = timestamp;
                events_ptr_[event_count_].p = it->p;
            }
            RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 100, "Cur-event count is %lu, in message %lu", event_count_, message_count_);
        } catch(std::exception& e) {
            clean_shared_memory(true);
            RCLCPP_ERROR(this->get_logger(), "Failed to write to shared memory, the error is %s", e.what());
        } 
    } else {
        // or the data will be directly saved into the private variable
        event_array_.events.resize(event_count_ + increase_size);
        
        for(InputIt it = iter_start; it != iter_end; it++, event_count_++) {
            event_array_.events[event_count_].x = reinterpret_cast<uint16_t>(it->x);
            event_array_.events[event_count_].y = reinterpret_cast<uint16_t>(it->y);
            event_array_.events[event_count_].t = timestamp;
            event_array_.events[event_count_].p = it->p;
        }
    }
    
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DvsenseRos2Publisher>();
    node->publish();
    rclcpp::shutdown();
    return 0;
}