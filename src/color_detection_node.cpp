#include <memory>
#include <string>
#include <vector>
#include <sstream>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/opencv.hpp>

class ColorDetectionNode : public rclcpp::Node {
public:
    ColorDetectionNode() : Node("color_detection_node") {
        // Parameter deklarieren
        this->declare_parameter("orange_h_min", 5);
        this->declare_parameter("orange_s_min", 120);
        this->declare_parameter("orange_v_min", 100);
        this->declare_parameter("orange_h_max", 15);
        this->declare_parameter("orange_s_max", 255);
        this->declare_parameter("orange_v_max", 255);

        this->declare_parameter("green_h_min", 40);
        this->declare_parameter("green_s_min", 120);
        this->declare_parameter("green_v_min", 100);
        this->declare_parameter("green_h_max", 80);
        this->declare_parameter("green_s_max", 255);
        this->declare_parameter("green_v_max", 255);

        this->declare_parameter("min_area", 100.0);
        this->declare_parameter("confidence_threshold", 0.6);

        // Publisher & Subscriber
        coords_publisher_ = this->create_publisher<std_msgs::msg::String>("color_coordinates", 10);
        image_subscriber_ = this->create_subscription<sensor_msgs::msg::Image>(
            "input_image", 10, std::bind(&ColorDetectionNode::image_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Color Detection Node (C++) gestartet.");
    }

private:
    struct DetectionResult {
        cv::Point coords;
        double confidence;
        bool found = false;
    };

    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
            return;
        }

        cv::Mat frame = cv_ptr->image;
        cv::resize(frame, frame, cv::Size(640, 480));
        cv::Mat hsv;
        cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);

        // HSV Bereiche aus Parametern lesen
        cv::Scalar orange_lower(get_parameter("orange_h_min").as_int(), get_parameter("orange_s_min").as_int(), get_parameter("orange_v_min").as_int());
        cv::Scalar orange_upper(get_parameter("orange_h_max").as_int(), get_parameter("orange_s_max").as_int(), get_parameter("orange_v_max").as_int());

        cv::Scalar green_lower(get_parameter("green_h_min").as_int(), get_parameter("green_s_min").as_int(), get_parameter("green_v_min").as_int());
        cv::Scalar green_upper(get_parameter("green_h_max").as_int(), get_parameter("green_s_max").as_int(), get_parameter("green_v_max").as_int());

        // Masken erstellen & Rauschen entfernen
        cv::Mat orange_mask, green_mask;
        cv::inRange(hsv, orange_lower, orange_upper, orange_mask);
        cv::inRange(hsv, green_lower, green_upper, green_mask);

        auto kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(7, 7));
        cv::morphologyEx(orange_mask, orange_mask, cv::MORPH_CLOSE, kernel);
        cv::morphologyEx(orange_mask, orange_mask, cv::MORPH_OPEN, kernel);
        cv::morphologyEx(green_mask, green_mask, cv::MORPH_CLOSE, kernel);
        cv::morphologyEx(green_mask, green_mask, cv::MORPH_OPEN, kernel);

        // Konturen finden
        DetectionResult orange_res = get_best_contour(orange_mask, hsv);
        DetectionResult green_res = get_best_contour(green_mask, hsv);

        // Resultat publizieren (JSON String)
        publish_data(orange_res, green_res);

        // Visualisierung
        visualize(frame, orange_res, green_res);
    }

    DetectionResult get_best_contour(const cv::Mat& mask, const cv::Mat& hsv) {
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        DetectionResult best;
        double best_score = -1.0;
        double min_area = get_parameter("min_area").as_double();
        double conf_thresh = get_parameter("confidence_threshold").as_double();

        for (const auto& contour : contours) {
            double area = cv::contourArea(contour);
            if (area < min_area) continue;

            // Mittlere Sättigung und Helligkeit in der Kontur berechnen
            cv::Mat contour_mask = cv::Mat::zeros(mask.size(), CV_8UC1);
            cv::drawContours(contour_mask, std::vector<std::vector<cv::Point>>{contour}, 0, 255, -1);
            cv::Scalar mean_val = cv::mean(hsv, contour_mask);

            double avg_sat = mean_val[1];
            double avg_val = mean_val[2];

            double confidence = (avg_sat / 255.0) * 0.8 + (avg_val / 255.0) * 0.2;
            double score = avg_sat * 0.7 + avg_val * 0.2 + (area / 1000.0) * 0.1;

            if (confidence >= conf_thresh && score > best_score) {
                cv::Moments m = cv::moments(contour);
                if (m.m00 != 0) {
                    best.coords = cv::Point(static_cast<int>(m.m10 / m.m00), static_cast<int>(m.m01 / m.m00));
                    best.confidence = confidence;
                    best.found = true;
                    best_score = score;
                }
            }
        }
        return best;
    }

    void publish_data(const DetectionResult& o, const DetectionResult& g) {
        std::stringstream ss;
        ss << "{\"orange\": " << (o.found ? "[" + std::to_string(o.coords.x) + "," + std::to_string(o.coords.y) + "]" : "null")
        << ", \"green\": " << (g.found ? "[" + std::to_string(g.coords.x) + "," + std::to_string(g.coords.y) + "]" : "null")
        << ", \"orange_conf\": " << o.confidence << ", \"green_conf\": " << g.confidence << "}";

        auto msg = std_msgs::msg::String();
        msg.data = ss.str();
        coords_publisher_->publish(msg);
    }

    void visualize(cv::Mat frame, const DetectionResult& o, const DetectionResult& g) {
        if (o.found) {
            cv::circle(frame, o.coords, 15, cv::Scalar(0, 165, 255), 3);
            cv::putText(frame, "O: " + std::to_string(o.coords.x), o.coords - cv::Point(20, 20), 1, 1.2, cv::Scalar(0, 165, 255), 2);
        }
        if (g.found) {
            cv::circle(frame, g.coords, 15, cv::Scalar(0, 255, 0), 3);
            cv::putText(frame, "G: " + std::to_string(g.coords.x), g.coords + cv::Point(-20, 40), 1, 1.2, cv::Scalar(0, 255, 0), 2);
        }
        cv::imshow("Detection C++", frame);
        cv::waitKey(1);
    }

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr coords_publisher_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscriber_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ColorDetectionNode>());
    rclcpp::shutdown();
    return 0;
}
