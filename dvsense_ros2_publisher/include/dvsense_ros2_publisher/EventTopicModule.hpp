#include <rclcpp/rclcpp.hpp>
#include <DvsenseBase/EventBase/EventTypes.hpp>
#include <sys/mman.h>
#include <fcntl.h>
#include <cstring>
#include <queue>
#include <dvsense_ros2_publisher/PublisherConstant.h>
#include <shared_mutex>
#include <unistd.h>

typedef dvsense::Event2D Event;

typedef void (*EventCallback)(const Event *begin, const Event *end);

struct SharedMemory
{
    int shm_fd;
    std::string file_name;
    SharedMemory(
        int shm_fd,
        std::string file_name) : shm_fd(shm_fd), file_name(file_name) {}
};

struct ROI
{
    unsigned short x_start;
    unsigned short x_end;
    unsigned short y_start;
    unsigned short y_end;
};

/// @brief The base class for the event topic module
/// @tparam MsgType the type of the message
template <typename MsgType>
class EventTopicModule
{
public:
    /// @brief The constructor of the event topic module
    /// @param node the pointer to the node
    /// @param identifier the identifier of the module
    /// @param topic_name the topic name of the module
    /// @param history_depth the history depth of the module
    /// @param lifetime the lifetime of the module, in seconds
    EventTopicModule(
        rclcpp::Node *node,
        const std::string identifier,
        const std::string topic_name,
        const size_t history_depth,
        double lifetime) : message_count_(0),
                           lifetime_(rclcpp::Duration::from_seconds(lifetime)),
                           initialized_(false)
    {
        node_ = node;
        publisher_ = node->create_publisher<MsgType>(identifier + "/" + topic_name, rclcpp::QoS(rclcpp::KeepLast(history_depth)));
        identifier_ = identifier;
        topic_name_ = topic_name;
    }

    /// @brief The destructor of the event topic module
    virtual ~EventTopicModule()
    {
        cleanShm(true);
    }

    /// @brief The function to publish the message
    void publish()
    {
        shm_time_queue_.push(node_->now());

        setupMessage();
        publisher_->publish(message_);
        message_count_++;
        event_count_ = 0;
        cleanShm(false);
    }

    /// @brief The function to process the events
    /// @param begin the pointer to the beginning of the events
    /// @param end the pointer to the end of the events
    /// @param cb the callback function
    void processEvents(const Event *begin, const Event *end, EventCallback cb)
    {
        cb(begin, end);
    }

    /// @brief clean the shared memory which reached its EOL
    /// @param clean_all
    void cleanShm(bool clean_all)
    {
        rclcpp::Time cur_time = node_->now();
        try
        {
            if (clean_all)
            {
                RCLCPP_INFO(node_->get_logger(), "Cleaning all the shared memory");
                while (!shm_queue_.empty())
                {
                    // RCLCPP_INFO(node_->get_logger(), "Cleaning the shared memory of %s", shm_queue_.front().file_name.c_str());
                    close(shm_queue_.front().shm_fd);
                    shm_unlink(shm_queue_.front().file_name.c_str());
                    shm_queue_.pop();
                }
                std::queue<rclcpp::Time>().swap(shm_time_queue_);
            }
            else
            {
                while (!shm_queue_.empty() && !shm_time_queue_.empty() && (cur_time - shm_time_queue_.front() > lifetime_))
                {
                    close(shm_queue_.front().shm_fd);
                    shm_unlink(shm_queue_.front().file_name.c_str());
                    shm_queue_.pop();
                    shm_time_queue_.pop();
                }
            }
        }
        catch (std::exception &e)
        {
            RCLCPP_ERROR(node_->get_logger(), "Failed to clean shared memory, the error is %s", e.what());
        }
    }

    /// @brief The pure virtual function to reset the shared memory, clean everything written in the shared memory
    virtual void reset() = 0;

    /// @brief The pure virtual function to process the events
    /// @param begin the pointer to the beginning of the events
    /// @param end the pointer to the end of the events
    virtual void processEvents(const Event *begin, const Event *end) = 0;

protected:
    std::string identifier_;
    std::string topic_name_;
    rclcpp::Node *node_;
    typename rclcpp::Publisher<MsgType>::SharedPtr publisher_;
    MsgType message_;
    size_t message_count_;
    size_t event_count_;

    std::string shm_file_;
    int shm_fd_;
    std::queue<SharedMemory> shm_queue_;
    std::queue<rclcpp::Time> shm_time_queue_;
    std::shared_mutex shm_mutex_;

    rclcpp::Duration lifetime_;
    bool initialized_;

protected:
    /// @brief create the shared memory
    /// @param data_size the size of the shared memory
    /// @param value the value to be set to the shared memory, 0 - 255, -1 for no value setting
    /// @return the pointer to the shared memory
    void *createShm(size_t data_size, int value)
    {
        shm_file_ = identifier_ + "_" + topic_name_ + "_idx" + std::to_string(message_count_);
        shm_fd_ = shm_open(shm_file_.c_str(), O_CREAT | O_RDWR, S_IRUSR | S_IWUSR);
        if (shm_fd_ == -1)
        {
            RCLCPP_ERROR(node_->get_logger(), "Failed to create shared memory: %s", strerror(errno));
            return nullptr;
        }

        ftruncate(shm_fd_, data_size);
        shm_queue_.push(SharedMemory(shm_fd_, shm_file_));

        void *tmp_ptr = mmap(0, data_size, PROT_WRITE, MAP_SHARED, shm_fd_, 0);
        if (tmp_ptr == MAP_FAILED)
        {
            RCLCPP_ERROR(node_->get_logger(), "Failed to map shared memory: %s", strerror(errno));
            return nullptr;
        }

        if (value >= 0 && value <= 255)
        {
            memset(tmp_ptr, value, data_size);
        }

        return tmp_ptr;
    }

    /// @brief The pure virtual function to setup the message
    virtual void setupMessage() = 0;

    /// @brief The pure virtual function to process the event
    /// @param event_ptr the pointer to the event
    virtual void processEvent(const Event *event_ptr) = 0;
};
