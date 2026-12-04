
#include "stereo_pipeline/stereo_vision_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>

StereoVisionNode::StereoVisionNode()
    : Node("stereo_vision_node")
{
    const auto left_topic = declare_parameter<std::string>(
        "left_topic", "/stereo/left/image_raw");

    const auto right_topic = declare_parameter<std::string>(
        "right_topic", "/stereo/right/image_raw");

    const auto heatmap_topic = declare_parameter<std::string>(
        "heatmap_topic", "/stereo/heatmap");

    const auto disparity_topic = declare_parameter<std::string>(
        "disparity_topic", "/stereo/disparity");

    heatmap_pub_ = create_publisher<Image>(heatmap_topic, 10);
    disparity_pub_ = create_publisher<Image>(disparity_topic, 10);

    stereo_ = cv::StereoSGBM::create(
        0,       // Minimum disparity
        128,     // Number of disparities (multiple of 16)
        5,       // Block size
        8 * 5 * 5,
        32 * 5 * 5,
        1,
        31,
        10,
        100,
        2,
        cv::StereoSGBM::MODE_SGBM
    );

    left_sub_.subscribe(this, left_topic);
    right_sub_.subscribe(this, right_topic);

    synchronizer_ =
        std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
            SyncPolicy(10),
            left_sub_,
            right_sub_);

    synchronizer_->registerCallback(
        std::bind(
            &StereoVisionNode::image_callback,
            this,
            std::placeholders::_1,
            std::placeholders::_2));

    RCLCPP_INFO(
        get_logger(),
        "StereoSGBM initialized. Listening to %s and %s",
        left_topic.c_str(),
        right_topic.c_str());
}

void StereoVisionNode::image_callback(
    const Image::ConstSharedPtr & left,
    const Image::ConstSharedPtr & right)
{
    try
    {
        auto left_cv = cv_bridge::toCvCopy(left, "bgr8");
        auto right_cv = cv_bridge::toCvCopy(right, "bgr8");

        if (left_cv->image.size() != right_cv->image.size())
        {
            RCLCPP_WARN(
                get_logger(),
                "Left/right image dimensions do not match.");
            return;
        }

        cv::Mat left_gray;
        cv::Mat right_gray;

        cv::cvtColor(left_cv->image, left_gray, cv::COLOR_BGR2GRAY);
        cv::cvtColor(right_cv->image, right_gray, cv::COLOR_BGR2GRAY);

        cv::Mat disparity_fixed;
        stereo_->compute(left_gray, right_gray, disparity_fixed);

        // OpenCV StereoSGBM outputs disparity multiplied by 16.
        cv::Mat disparity;
        disparity_fixed.convertTo(
            disparity,
            CV_32FC1,
            1.0 / 16.0);

        // Publish raw disparity.
        auto disparity_msg = cv_bridge::CvImage(
            left->header,
            "32FC1",
            disparity).toImageMsg();

        disparity_pub_->publish(*disparity_msg);

        // Create valid disparity mask.
        cv::Mat valid_mask = disparity > 0.0f;

        if (cv::countNonZero(valid_mask) == 0)
        {
            RCLCPP_WARN(get_logger(), "No valid disparity pixels.");
            return;
        }

        // Extract valid values.
        cv::Mat valid_values;
        disparity.copyTo(valid_values, valid_mask);

        valid_values = valid_values.reshape(1, 1);
        cv::sort(valid_values, valid_values, cv::SORT_ASCENDING);

        // Percentile clipping.
        const int count = valid_values.cols;

        float min_value = valid_values.at<float>(
            0, static_cast<int>(count * 0.05));

        float max_value = valid_values.at<float>(
            0, static_cast<int>(count * 0.95));

        if (max_value <= min_value)
            return;

        // Normalize.
        cv::Mat normalized;
        disparity.convertTo(
            normalized,
            CV_8UC1,
            255.0 / (max_value - min_value),
            -min_value * 255.0 / (max_value - min_value)
        );

        // Clamp values.
        cv::threshold(normalized, normalized, 255, 255, cv::THRESH_TRUNC);
        normalized.setTo(0, ~valid_mask);

        // Reduce noise.
        cv::medianBlur(normalized, normalized, 5);

        // Restore invalid pixels.
        normalized.setTo(0, ~valid_mask);

        // Generate heatmap.
        cv::Mat heatmap;
        cv::applyColorMap(
            normalized,
            heatmap,
            cv::COLORMAP_TURBO
        );

        auto heatmap_msg = cv_bridge::CvImage(
            left->header,
            "bgr8",
            heatmap
        ).toImageMsg();

        heatmap_pub_->publish(*heatmap_msg);
    }
    catch (const cv_bridge::Exception & e)
    {
        RCLCPP_ERROR(
            get_logger(),
            "Image conversion failed: %s",
            e.what());
    }
    catch (const cv::Exception & e)
    {
        RCLCPP_ERROR(
            get_logger(),
            "Stereo processing failed: %s",
            e.what());
    }
}

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<StereoVisionNode>());
    rclcpp::shutdown();

    return 0;
}
