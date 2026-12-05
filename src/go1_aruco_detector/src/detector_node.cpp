#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <go1_interfaces/msg/marker_detections.hpp>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/aruco.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

using Image = sensor_msgs::msg::CompressedImage;
using Detection = go1_interfaces::msg::MarkerDetections;
using Clock = std::chrono::steady_clock;


class ArucoDetector : public rclcpp::Node
{
public:
    ArucoDetector() : Node("aruco_detector")
    {
        const auto dictionary_name =
            declare_parameter<std::string>("dictionary", "");

        mode_ = declare_parameter<std::string>(
            "mode", "single");

        const double process_fps =
            declare_parameter<double>("process_fps", 10.0);

        max_pending_age_ms_ =
            declare_parameter<int>("max_pending_age_ms", 350);

        const int opencv_threads =
            declare_parameter<int>("opencv_threads", 1);

        if (mode_ != "single" &&
            mode_ != "dual" &&
            mode_ != "adaptive") {
            throw std::invalid_argument("Invalid detection mode");
        }

        if (!(process_fps > 0.0 && process_fps <= 30.0) ||
            max_pending_age_ms_ < 0 ||
            opencv_threads < 1) {
            throw std::invalid_argument("Invalid processing parameters");
        }

        dictionary_ = load_dictionary(dictionary_name);
        params_ = cv::aruco::DetectorParameters::create();

        cv::setNumThreads(opencv_threads);

        publisher_ = create_publisher<Detection>(
            "/perception/aruco/detections",
            rclcpp::QoS(10).reliable().durability_volatile()
        );

        auto qos = rclcpp::SensorDataQoS();
        qos.keep_last(1);

        for (std::size_t i = 0; i < cameras_.size(); ++i) {
            const std::string topic =
                "/camera/" + cameras_[i] +
                "/image_raw/compressed";

            subscriptions_[i] = create_subscription<Image>(
                topic,
                qos,
                [this, i](Image::ConstSharedPtr msg) {
                    auto &slot = slots_[i];

                    ++slot.received;

                    if (slot.frame) {
                        ++slot.overwritten;
                    }

                    slot.frame = msg;
                    slot.received_at = Clock::now();
                }
            );

            RCLCPP_INFO(
                get_logger(),
                "Subscribed: %s",
                topic.c_str()
            );
        }

        const auto period =
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::duration<double>(
                    1.0 / (3.0 * process_fps)
                )
            );

        timer_ = create_wall_timer(
            period,
            [this]() { process_next(); }
        );

        stats_timer_ = create_wall_timer(
            std::chrono::seconds(2),
            [this]() { print_stats(); }
        );

        RCLCPP_INFO(
            get_logger(),
            "ArUco ready: dictionary=%s mode=%s",
            dictionary_name.c_str(),
            mode_.c_str()
        );
    }

private:
    struct FrameSlot
    {
        Image::ConstSharedPtr frame;
        Clock::time_point received_at;

        uint64_t received = 0;
        uint64_t processed = 0;
        uint64_t overwritten = 0;
        uint64_t stale = 0;
        uint64_t errors = 0;
        uint64_t detected_frames = 0;
    };

    cv::Ptr<cv::aruco::Dictionary>
    load_dictionary(const std::string &name)
    {
        using namespace cv::aruco;

        const std::map<std::string, int> dictionaries = {
            {"DICT_4X4_50", DICT_4X4_50},
            {"DICT_4X4_100", DICT_4X4_100},
            {"DICT_4X4_250", DICT_4X4_250},
            {"DICT_4X4_1000", DICT_4X4_1000},

            {"DICT_5X5_50", DICT_5X5_50},
            {"DICT_5X5_100", DICT_5X5_100},
            {"DICT_5X5_250", DICT_5X5_250},
            {"DICT_5X5_1000", DICT_5X5_1000},

            {"DICT_6X6_50", DICT_6X6_50},
            {"DICT_6X6_100", DICT_6X6_100},
            {"DICT_6X6_250", DICT_6X6_250},
            {"DICT_6X6_1000", DICT_6X6_1000},

            {"DICT_7X7_50", DICT_7X7_50},
            {"DICT_7X7_100", DICT_7X7_100},
            {"DICT_7X7_250", DICT_7X7_250},
            {"DICT_7X7_1000", DICT_7X7_1000},

            {"DICT_ARUCO_ORIGINAL", DICT_ARUCO_ORIGINAL}
        };

        const auto it = dictionaries.find(name);

        if (it == dictionaries.end()) {
            throw std::invalid_argument(
                "Set a supported ArUco dictionary explicitly"
            );
        }

        return getPredefinedDictionary(
            static_cast<PREDEFINED_DICTIONARY_NAME>(
                it->second
            )
        );
    }

    std::vector<int> detect(const cv::Mat &gray)
    {
        std::vector<int> ids;
        std::vector<std::vector<cv::Point2f>> corners;

        cv::aruco::detectMarkers(
            gray,
            dictionary_,
            corners,
            ids,
            params_
        );

        return ids;
    }

    void process_next()
    {
        // Each camera gets its own processing slot.
        const std::size_t i = next_camera_;

        next_camera_ =
            (next_camera_ + 1) % cameras_.size();

        auto &slot = slots_[i];

        if (!slot.frame) {
            return;
        }

        const auto msg = slot.frame;
        slot.frame.reset();

        const auto age =
            std::chrono::duration_cast<
                std::chrono::milliseconds
            >(Clock::now() - slot.received_at).count();

        if (max_pending_age_ms_ > 0 &&
            age > max_pending_age_ms_) {
            ++slot.stale;
            return;
        }

        try {
            if (msg->data.empty()) {
                ++slot.errors;
                return;
            }

            // JPEG -> grayscale directly.
            const cv::Mat gray = cv::imdecode(
                msg->data,
                cv::IMREAD_GRAYSCALE
            );

            if (gray.empty()) {
                ++slot.errors;
                return;
            }

            auto ids = detect(gray);

            if (mode_ == "dual" ||
                (mode_ == "adaptive" && ids.empty())) {

                cv::Mat enlarged;

                cv::resize(
                    gray,
                    enlarged,
                    cv::Size(),
                    2.0,
                    2.0,
                    cv::INTER_CUBIC
                );

                const auto extra_ids = detect(enlarged);

                ids.insert(
                    ids.end(),
                    extra_ids.begin(),
                    extra_ids.end()
                );
            }

            const std::set<int> unique(
                ids.begin(),
                ids.end()
            );

            Detection result;

            // Preserve the original image timestamp and frame.
            result.header = msg->header;
            result.camera = cameras_[i];

            result.ids.assign(
                unique.begin(),
                unique.end()
            );

            publisher_->publish(result);

            ++slot.processed;

            if (!unique.empty()) {
                ++slot.detected_frames;

                std::string id_string;

                for (const int id : unique) {
                    id_string += std::to_string(id) + " ";
                }

                RCLCPP_DEBUG(
                    get_logger(),
                    "%s: detected %s",
                    cameras_[i].c_str(),
                    id_string.c_str()
                );
            }

        } catch (const std::exception &e) {
            ++slot.errors;

            RCLCPP_WARN(
                get_logger(),
                "%s: %s",
                cameras_[i].c_str(),
                e.what()
            );
        }
    }

    void print_stats()
    {
        for (std::size_t i = 0; i < cameras_.size(); ++i) {
            const auto &s = slots_[i];

            RCLCPP_INFO_STREAM(
                get_logger(),
                cameras_[i]
                << " rx=" << s.received
                << " processed=" << s.processed
                << " overwritten=" << s.overwritten
                << " stale=" << s.stale
                << " errors=" << s.errors
                << " detected_frames=" << s.detected_frames
            );
        }
    }

    const std::array<std::string, 3> cameras_ = {
        "left", "front", "right"
    };

    std::array<FrameSlot, 3> slots_;

    std::array<
        rclcpp::Subscription<Image>::SharedPtr, 3
    > subscriptions_;

    rclcpp::Publisher<Detection>::SharedPtr publisher_;

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr stats_timer_;

    cv::Ptr<cv::aruco::Dictionary> dictionary_;
    cv::Ptr<cv::aruco::DetectorParameters> params_;

    std::size_t next_camera_ = 0;

    std::string mode_;
    int max_pending_age_ms_ = 350;
};


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    int result = 0;

    try {
        auto node = std::make_shared<ArucoDetector>();
        rclcpp::spin(node);
    } catch (const std::exception &e) {
        RCLCPP_FATAL(
            rclcpp::get_logger("aruco_detector"),
            "%s",
            e.what()
        );

        result = 1;
    }

    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }

    return result;
}
