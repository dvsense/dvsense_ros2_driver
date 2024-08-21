#pragma once

#include <rclcpp/rclcpp.hpp>
#include <camera_interfaces/srv/camera_info.hpp>
#include <camera_interfaces/srv/set_biases.hpp>
#include <camera_interfaces/srv/set_erc.hpp>
#include <camera_interfaces/srv/set_trail_filter.hpp>
#include <camera_interfaces/srv/set_time_span.hpp>

#include <sensor_msgs/msg/camera_info.hpp>
#include <DvsenseDriver/camera/DvsCameraManager.hpp>
#include <memory>
#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>
#include <queue>
#include <chrono>
#include <unordered_set>
#include "PublisherConstant.h"
#include "CameraSettings.hpp"
#include "Modules.hpp"

using Event = dvsense::Event2D;

class DvsenseRos2Publisher : public rclcpp::Node
{
public:
    DvsenseRos2Publisher(const rclcpp::NodeOptions &options);
    ~DvsenseRos2Publisher();

private:
    // Set up the parameters
    void setGeneralParams();
    void setCameraParams();
    void setEventMemoryParams();
    void setHistogramMemoryParams();
    void setTimeSurfaceMemoryParams();
    void setEventToImageParams();

    /// @brief publish camera_info
    void publishCameraInfo();

    /// @brief publish the data
    void publishData();

    /// @brief set up the parameters in the ros2 node
    void setParams();

    /// @brief open the camera
    bool openCamera();

    /// @brief reopen the camera, will be called when the connection is not secured
    void reopenCamera();

    /// @brief accumulate the events into the event array
    template <typename InputIt>
    void accumulateEvents(InputIt iter_start, InputIt iter_end);

    /// @brief a helper function to declare parameter in ros2
    template <typename T>
    void declareParam(const std::string &name,
                       const T &default_value,
                       const std::string &description);

    void cameraInfoServiceCallback(const camera_interfaces::srv::CameraInfo::Request::SharedPtr request,
                                      camera_interfaces::srv::CameraInfo::Response::SharedPtr response);

    void setBiasesServiceCallback(const camera_interfaces::srv::SetBiases::Request::SharedPtr request,
                                    camera_interfaces::srv::SetBiases::Response::SharedPtr response);

    void setErcServiceCallback(const camera_interfaces::srv::SetErc::Request::SharedPtr request,
                                   camera_interfaces::srv::SetErc::Response::SharedPtr response);

    void setTrailFilterServiceCallback(const camera_interfaces::srv::SetTrailFilter::Request::SharedPtr request,
                                           camera_interfaces::srv::SetTrailFilter::Response::SharedPtr response);

    void setTimeSpanServiceCallback(const camera_interfaces::srv::SetTimeSpan::Request::SharedPtr request,
                                        camera_interfaces::srv::SetTimeSpan::Response::SharedPtr response);

    /// @brief set the biases
    /// @return true if success, false otherwise
    bool setBiases();

    /// @brief set the erc
    /// @return true if success, false otherwise
    bool setErc();

    /// @brief set the trail filter
    /// @return true if success, false otherwise
    bool setTrailFilter();

    /// @brief set the camera including its bias, erc and trail filter
    void setCamera();

private:
    sensor_msgs::msg::CameraInfo camera_info_;                                         // camera info message
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_publisher_; // camera info publisher pointer
    rclcpp::TimerBase::SharedPtr timer_publish_;

    // services for camera
    rclcpp::Service<camera_interfaces::srv::CameraInfo>::SharedPtr camera_info_service_;
    rclcpp::Service<camera_interfaces::srv::SetBiases>::SharedPtr set_biases_service_;
    rclcpp::Service<camera_interfaces::srv::SetErc>::SharedPtr set_erc_service_;
    rclcpp::Service<camera_interfaces::srv::SetTrailFilter>::SharedPtr set_trail_filter_service_;
    rclcpp::Service<camera_interfaces::srv::SetTimeSpan>::SharedPtr set_time_span_service_;
    std::string raw_file_;    // the path of the .raw file if the camera will be read from it
    int64_t timespan_;        // the timespan is required to set the buffer of the events (all the events located inside the timespan)
    dvsense::TimeStamp ts_cutoff_;     // the timestamp cutoff for the events
    size_t event_count_;      // the number of events in the current timespan
    std::string identifier_;  // the identifier will determine the final topic name and frame_id of the publication

    CameraSettings camera_settings_;

    // ROI related
    double width_fraction_;
    double height_fraction_;
    ROI roi_;

    // camera related
    dvsense::CameraDevice camera_ptr_;            // camera instance
    std::atomic<bool> write_flag_;                                           // if the camera is under reopening, the memory writing is not allowed
    int cd_callback_id_;                                        // callback function id

    std::unique_ptr<EventMemoryModule> event_memory_module_;
    std::unique_ptr<HistogramMemoryModule> histogram_memory_module_;
    std::unique_ptr<TimeSurfaceMemoryModule> time_surface_memory_module_;
    std::unique_ptr<Event2ImageModule> event_to_image_module_;

};
