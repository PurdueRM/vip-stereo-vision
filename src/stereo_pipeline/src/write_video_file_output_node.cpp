
#include <memory>
#include <string>
#include <filesystem>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "cv_bridge/cv_bridge.h"

#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

class WriteVideoFileOutputNode : public rclcpp::Node
{
public:
    WriteVideoFileOutputNode()
        : Node("write_video_file_output_node")
    {
        output_dir_ = this->declare_parameter<std::string>(
            "output_dir", "output");

        fps_ = this->declare_parameter<double>("fps", 30.0);

        std::filesystem::create_directories(output_dir_);

        disparity_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/stereo/disparity", 10,
            std::bind(&WriteVideoFileOutputNode::disparity_callback,
                      this, std::placeholders::_1));

        heatmap_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/stereo/heatmap", 10,
            std::bind(&WriteVideoFileOutputNode::heatmap_callback,
                      this, std::placeholders::_1));

        RCLCPP_INFO(
            get_logger(),
            "Video output initialized. Saving to %s",
            output_dir_.c_str()
        );
    }

    ~WriteVideoFileOutputNode()
    {
        disparity_writer_.release();
        heatmap_writer_.release();

        RCLCPP_INFO(get_logger(), "Video files closed.");
    }

private:

    void open_writer(
        cv::VideoWriter & writer,
        const std::string & filename,
        const cv::Size & size)
    {
        if (writer.isOpened())
        {
            writer.release();
        }

        const std::string path =
            output_dir_ + "/" + filename;

        writer.open(
            path,
            cv::VideoWriter::fourcc('m', 'p', '4', 'v'),
            fps_,
            size,
            true
        );

        if (writer.isOpened())
        {
            RCLCPP_INFO(
                get_logger(),
                "Writing video: %s",
                path.c_str()
            );
        }
        else
        {
            RCLCPP_ERROR(
                get_logger(),
                "Failed to open video: %s",
                path.c_str()
            );
        }
    }

    void disparity_callback(
        const sensor_msgs::msg::Image::SharedPtr msg)
    {
        try
        {
            auto image = cv_bridge::toCvCopy(
                msg,
                sensor_msgs::image_encodings::TYPE_32FC1
            );

            cv::Mat disparity = image->image;

            cv::Mat valid_mask = disparity > 0.0f;

            if (cv::countNonZero(valid_mask) == 0)
                return;

            double min_value, max_value;

            cv::minMaxLoc(
                disparity,
                &min_value,
                &max_value,
                nullptr,
                nullptr,
                valid_mask
            );

            if (max_value <= min_value)
                return;

            cv::Mat normalized;

            disparity.convertTo(
                normalized,
                CV_8UC1,
                255.0 / (max_value - min_value),
                -min_value * 255.0 / (max_value - min_value)
            );

            normalized.setTo(0, ~valid_mask);

            cv::Mat heatmap;

            cv::applyColorMap(
                normalized,
                heatmap,
                cv::COLORMAP_TURBO
            );

            if (!disparity_writer_.isOpened())
            {
                open_writer(
                    disparity_writer_,
                    "disparity.mp4",
                    heatmap.size()
                );
            }

            if (disparity_writer_.isOpened())
                disparity_writer_.write(heatmap);
        }
        catch (const cv_bridge::Exception & e)
        {
            RCLCPP_ERROR(
                get_logger(),
                "Disparity conversion failed: %s",
                e.what()
            );
        }
    }

    void heatmap_callback(
        const sensor_msgs::msg::Image::SharedPtr msg)
    {
        try
        {
            auto image = cv_bridge::toCvCopy(
                msg,
                sensor_msgs::image_encodings::BGR8
            );

            if (!heatmap_writer_.isOpened())
            {
                open_writer(
                    heatmap_writer_,
                    "heatmap.mp4",
                    image->image.size()
                );
            }

            if (heatmap_writer_.isOpened())
                heatmap_writer_.write(image->image);
        }
        catch (const cv_bridge::Exception & e)
        {
            RCLCPP_ERROR(
                get_logger(),
                "Heatmap conversion failed: %s",
                e.what()
            );
        }
    }

    std::string output_dir_;
    double fps_;

    cv::VideoWriter disparity_writer_;
    cv::VideoWriter heatmap_writer_;

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr disparity_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr heatmap_sub_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::spin(
        std::make_shared<WriteVideoFileOutputNode>()
    );

    rclcpp::shutdown();

    return 0;
}
