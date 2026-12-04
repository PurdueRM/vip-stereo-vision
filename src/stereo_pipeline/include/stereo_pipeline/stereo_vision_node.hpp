
#pragma once

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>

class StereoVisionNode : public rclcpp::Node
{
public:
    StereoVisionNode();

private:
    using Image = sensor_msgs::msg::Image;
    using SyncPolicy =
        message_filters::sync_policies::ApproximateTime<Image, Image>;

    void image_callback(
        const Image::ConstSharedPtr & left,
        const Image::ConstSharedPtr & right);

    message_filters::Subscriber<Image> left_sub_;
    message_filters::Subscriber<Image> right_sub_;

    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>>
        synchronizer_;

    rclcpp::Publisher<Image>::SharedPtr heatmap_pub_;
    rclcpp::Publisher<Image>::SharedPtr disparity_pub_;

    cv::Ptr<cv::StereoSGBM> stereo_;
};
