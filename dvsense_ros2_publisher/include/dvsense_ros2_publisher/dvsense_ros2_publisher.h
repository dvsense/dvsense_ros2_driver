#pragma once

#include <rclcpp/rclcpp.hpp>
#include <event_msgs/msg/event.hpp>
#include <event_msgs/msg/event_array.hpp>
#include <event_msgs/msg/event_memory.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <metavision/sdk/driver/camera_exception.h>
#include <metavision/sdk/driver/camera.h>
#include <metavision/sdk/core/algorithms/event_buffer_reslicer_algorithm.h>
#include <memory>
#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>
#include <queue>
#include <chrono>

#define RESERVE_CAPACITY 1'000'000 // Reserving space for event arrays for better efficiency
#define DATA_SIZE 500'000 // Assume there are at most 800,000 events in each event array
#define CLEAN_TIME_SPAN 0.2 // The time span for cleaning the shared memory file, the unit is seconds

static rclcpp::Duration CLEAN_TIME = rclcpp::Duration::from_seconds(CLEAN_TIME_SPAN);

class DvsenseRos2Publisher : public rclcpp::Node
{
public:
    DvsenseRos2Publisher();
    ~DvsenseRos2Publisher();

    /// @brief publish event array and camera_info
    void publish();

private:
    /// @brief A helper struct to save the necessary information of shared memory
    struct SharedMemory {
        int shm_fd;
        std::string file_name;
        rclcpp::Time t;
    public:
        SharedMemory(
            int shm_fd,
            std::string file_name,
            rclcpp::Time t
        ): shm_fd(shm_fd), file_name(file_name), t(t) {}
    };

    event_msgs::msg::EventArray event_array_;   // event array message 
    rclcpp::Publisher<event_msgs::msg::EventArray>::SharedPtr event_array_publisher_;   // event array publisher pointer
    event_msgs::msg::EventMemory event_memory_; // event memory message 
    rclcpp::Publisher<event_msgs::msg::EventMemory>::SharedPtr event_memory_publisher_; // event memory publisher pointer
    sensor_msgs::msg::CameraInfo camera_info_; // camera info message 
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_publisher_;  // camera info publisher pointer

    std::string biases_file_;   // Path to the file with the camera settings (biases)
    std::string raw_file_;  // the path of the .raw file if the camera will be read from it
    int64_t timespan_;  // the timespan is required to set the buffer of the events (all the events located inside the timespan)
    std::string identifier_;    // the identifier will determine the final topic name and frame_id of the publication
    bool use_shared_memory_;    // the flag indicating whether we use the shared memory to publish data

    Metavision::Camera camera_; // camera instance
    Metavision::EventBufferReslicerAlgorithmT<false> reslicer_; // reslicer to accumulate frames

    uint64_t event_count_;  // the number of the event per message
    uint64_t message_count_;    // the number of message, which could be appended to shared memory file as part of identifier 
    event_msgs::msg::Event* events_ptr_;   // the data pointer used for assigning data
    std::string shared_memory_identifier_;   // the shared memory file identifier
    int shm_fd_;    // shared memory descriptor
    std::queue<SharedMemory> shm_queue_;    // this queue records all the shared memory files that could be alive

    /// @brief set up the parameters in the ros2 node
    void set_params();

    /// @brief open the camera
    bool open_camera();

    /// @brief publish current event array messages
    void publish_events();

    /// @brief accumulate the events into the event array
    template<typename InputIt>
    void accumulate_events(InputIt iter_start, InputIt iter_end);

    /// @brief create shared memory file according to identifiers
    void create_shared_memory();

    /// @brief clean created shared memory file, it will first wait for a while so that the subscriber has enough time to deal with it.
    void clean_shared_memory(bool clean_all = false);

    /// @brief a helper function to declare parameter in ros2
    template<typename T>
    void declare_param(const std::string &name, 
                       const T &default_value, 
                       const std::string &description);
};