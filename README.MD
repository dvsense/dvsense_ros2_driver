# DvsenseROS2Driver

DvsenseROS2Driver 是由[动微视觉 - Dvsense](https://dvsense.com/)开发的在ROS2框架下驱动，用于高效发布与事件相关的数据如原始事件流、简单累帧图像。

事件流的原始数据或者是经过处理累帧得到的图像流具有带宽占用较高的特点；另外一般情况下，我们需要及时、高效地处理相关的数据，故该驱动主要聚焦于同主机环境下各节点的通信。在该驱动中，事件流或者累帧图像主要将写入共享内存，并将共享内存的文件地址发布；同时为了快速测试已有代码，增加了一个累帧后的图像以 `sensor_msgs::msg::Image` 的形式发送的话题，可参考 composable node 进行重组或者将发布与订阅整合至同一个节点以提高效率。

本开源库主要由以下几个部分组成：
* event_msgs: 自定义格式的事件消息
* camera_interfaces: 相机相关服务
* dvsense_ros2_publisher: 事件相关信息发布的主要驱动
* dvsense_ros2_viewer: 订阅事件相关信息并可视化的 Sample 

目前支持的发布格式为：
* `event_memory`: 将事件流写入共享内存之后发布其共享内存地址，在一定时间后自动清除
* `histogram_memory`: 将事件累帧为 `histogram` 写入共享内存之后发布其共享内存地址，在一定时间后自动清除
* `time_surface_memory`: 将事件累帧为 `time surface` 写入共享内存之后发布其共享内存地址，在一定时间后自动清除
* `event_to_image`: 将事件累帧为 `histogram` / `time surface` 并以 `sensor_msgs::msg::Image` 格式发布

---

## 依赖

* OpenCV
* [DvsenseDriver](https://sdk.dvsense.com/zh/html/install_zh.html)

## 支持平台

* ROS2 foxy 及之后
* Ubuntu 20.04, 22.04 LTS

## 安装

将该开源库下各文件夹放置于 `${workspace}/src` 目录下，运行 `colcon build` 即可。

## 驱动参数设置

该部分将介绍 dvsense_ros2_publisher 使用的相关参数

### 1. 宏定义参数

这部分参数位于 dvsense_ros2_publisher/include/dvsense_ros2_publisher/PublisherConstant.h 中，为基础参数

* `QOS_QUEUE`: 队列深度
* `CLEAN_TIME_SPAN_SEC`: 写入共享内存的数据经过多少时间之后清除
* `BG_COLOR`: 只针对通道数设置为1的 `time surface` 图像，没有事件触发的像素将呈现该像素值
* `POSITIVE_COLOR`: 只针对通道数设置为1的 `time surface` 图像，有极性为正的事件触发的像素将呈现该像素值
* `NEGATIVE_COLOR`: 只针对通道数设置为1的 `time surface` 图像，有极性为负的事件触发的像素将呈现该像素值

### 2. params.yaml 文件

这部分参数位于 dvsense_ros2_publisher/params/param.yaml 中，控制发布话题、相机设置等。

* `raw_file`: 如果为空，则启动相机发布数据，若有多个相机则会启动序列号最小的相机，不为空则会使用指定的.raw文件发布数据（文件发布尚未实现）
* `time_span`: 话题发布的间隔，每一个间隔时间段内的事件对应一次发布
* `identifier`: 话题发布前缀，最终话题名 由 identifier 与其具体的 topic name 共同决定
* `roi.width_fraction`: 以原画面中心为中心进行 crop 时使用的宽度比例
* `roi.height_fraction`: 以原画面中心为中心进行 crop 时使用的高度比例
* `camera.trail_filter_enabled`: 相机 trail_filter 开关
* `camera.trail_filter_type`: 相机 trail_filter 类型
* `camera.trail_filter_threshold`: 相机 trail_filter 阈值
* `camera.erc_enabled`: 相机 event_rate_control 开关
* `camera.erc_rate`: 相机 event_rate_control 阈值，最大事件量 [events/s]
* `camera.bias_diff`: 相机 bias_diff 参数
* `camera.bias_diff_off`: 相机 bias_diff_off 参数
* `camera.bias_diff_on`: 相机 bias_diff_on 参数
* `camera.bias_fo`: 相机 bias_fo 参数
* `camera.bias_hpf`: 相机 bias_hpf 参数
* `camera.bias_refr`: 相机 bias_refr 参数
* `event_memory_module.on_off`: 是否发布事件流内存数据
* `event_memory_module.topic_name`: 事件流内存数据话题名，最终由 `$identifier/$topic_name`决定
* `event_memory_module.spatial_sample_rate`: 事件流空间下采样，需大于等于1
* `event_memory_module.temporal_sample_rate_min`: 事件流时间下采样最小下采样率，整数且需大于等于1
* `event_memory_module.target_num_events_per_sec`: 事件流时间下采样目标值，会动态调整下采样率
* `time_surface_memory_module.on_off`: 是否发布`time surface` 内存数据
* `time_surface_memory_module.topic_name`: `time surface `内存数据话题名
* `time_surface_memory_module.channel`: `time surface` 图像的通道数，若通道数为3，则图像将以BGR的格式组织，若在对应间隔内，某一像素没有被事件触发，则三通道均为0，若有正事件，则R通道设置为 `POSITIVE_COLOR`，若有负事件，则B通道设置为`POSITIVE_COLOR`。若通道数为1，则图像以灰度图的格式组织，若在对应间隔内，某一像素没有被事件触发，像素值为`BG_COLOR`，若有正事件，则设置为 `POSITIVE_COLOR`，若有负事件，则设置为`NEGATIVE_COLOR`
* `time_surface_memory_module.keep_fraction`: 在该段时间间隔内，哪一部分的数据需要使用，例如某时间间隔为从 10000 us 至 20000 us，该值设为 0.3 则从 20000 - (20000-10000) * 0.3 = 17000 us 至 20000 us 内的这一段数据将被使用以生成图像
* `histogram_memory_module.on_off`: 是否发布`histogram` 内存数据
* `histogram_memory_module.topic_name`: `histogram`内存数据话题名
* `histogram_memory_module.channel`: `histogram` 图像的通道数，若通道数为3，则图像将以BGR的格式组织，若在对应间隔内，某一像素没有被事件触发，则三通道均为0，若有正事件，则R通道将累加1，若有负事件，则B通道将累加1
* `histogram_memory_module.keep_fraction`: 在该段时间间隔内，哪一部分的数据需要使用，例如某时间间隔为从 10000 us 至 20000 us，该值设为 0.3 则从 20000 - (20000-10000) * 0.3 = 17000 us 至 20000 us 内的这一段数据将被使用以生成图像
* `event_to_image_module.on_off`: 是否发布 `event_to_image` 数据
* `event_to_image_module.topic_name`: `event_to_image` 数据话题名
* `event_to_image_module.image_type`: `event_to_image` 数据累帧类型，支持 "histogram" 与 "time_surface"，即与上述两个模块相同
* `event_to_image_module.channel`: 图像的通道数，相应累帧方式参见 `image_type` 对应的模块
* `event_to_image_module.keep_fraction`: 在该段时间间隔内，哪一部分的数据需要使用，例如某时间间隔为从 10000 us 至 20000 us，该值设为 0.3 则从 20000 - (20000-10000) * 0.3 = 17000 us 至 20000 us 内的这一段数据将被使用以生成图像

## 服务 Service

本驱动支持动态设置相机参数，可设置范围请参考 [dvsense相机工具](https://sdk.dvsense.com/zh/html/tools_zh.html)或者 param.yaml 文件中的注释。

具体服务包括：
* 请求相机宽高
* 设置相机 Bias
* 设置相机 Event Rate Control (erc)
* 设置相机 Trail Filter
* 设置发布时间间隔

可根据需求自行更改