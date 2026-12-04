#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

using namespace std::chrono_literals;

class ChargingDockNode : public rclcpp::Node
{
public:
    ChargingDockNode() : Node("charging_dock_node")
    {
        // --- Параметры (смягченные для стабильности) ---
        this->declare_parameter("camera_image_topic", "/back_camera/image");
        this->declare_parameter("camera_info_topic", "/back_camera/camera_info");
        this->declare_parameter("state_topic", "/charging_dock/state");
        this->declare_parameter("start_service_name", "/charging_dock/start");
        
        // Управление (движение ЗАДОМ)
        this->declare_parameter("docking_speed", -2.25);      // м/с (медленнее для лучшей детекции)
        this->declare_parameter("kp_lateral", 0.6);           // Коэфф. коррекции по X (бок)
        this->declare_parameter("kp_angular", 1.2);           // Коэфф. коррекции по Yaw (угол)
        this->declare_parameter("max_angular_speed", 0.4);    // рад/с
        
        // Допуски для перехода к прямому движению (выравниванию)
        this->declare_parameter("align_x_tol_m", 0.10);       // м (10 см, было 5 см)
        this->declare_parameter("align_yaw_tol_rad", 0.15);   // рад (~8.5 град, было 5.7)
        this->declare_parameter("target_distance_m", 0.65);   // м (увеличено, чтобы маркер не вылезал из кадра)
        
        // Параметры IMU для детекции пандуса
        this->declare_parameter("imu_pitch_threshold", 0.08); // рад (~4.5 град)
        this->declare_parameter("imu_flat_tolerance", 0.03);  // рад
        this->declare_parameter("flat_time_required", 1.0);   // сек

        // --- Инициализация ArUco ---
        dictionary_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
        detector_params_ = cv::aruco::DetectorParameters::create();
        detector_params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;

        // --- Подписчики (синхронизация изображения и калибровки) ---
        image_sub_.subscribe(this, this->get_parameter("camera_image_topic").as_string());
        info_sub_.subscribe(this, this->get_parameter("camera_info_topic").as_string());
        
        using SyncPolicy = message_filters::sync_policies::ApproximateTime<
            sensor_msgs::msg::Image, sensor_msgs::msg::CameraInfo>;
        sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), image_sub_, info_sub_);
        sync_->registerCallback(&ChargingDockNode::syncCallback, this);

        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/imu/data", 10, std::bind(&ChargingDockNode::imuCallback, this, std::placeholders::_1));

        // --- Публикации ---
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        debug_img_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/charging_dock/debug_image", 10);
        state_pub_ = this->create_publisher<std_msgs::msg::String>(
            this->get_parameter("state_topic").as_string(),
            rclcpp::QoS(1).transient_local().reliable());

        // --- Сервис старта ---
        start_srv_ = this->create_service<std_srvs::srv::Trigger>(
            this->get_parameter("start_service_name").as_string(),
            std::bind(&ChargingDockNode::startCallback, this, std::placeholders::_1, std::placeholders::_2));

        // --- Таймер управления (20 Hz) ---
        control_timer_ = this->create_wall_timer(50ms, std::bind(&ChargingDockNode::controlLoop, this));

        setState(State::IDLE);
        RCLCPP_INFO(this->get_logger(), "Charging Dock Node initialized. State: %s", stateName(current_state_).c_str());
    }

    ~ChargingDockNode() {
        stopRobot();
    }

private:
    enum class State { IDLE, SEARCHING, ALIGNING, DOCKING, DONE };
    State current_state_ = State::IDLE;

    message_filters::Subscriber<sensor_msgs::msg::Image> image_sub_;
    message_filters::Subscriber<sensor_msgs::msg::CameraInfo> info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    std::shared_ptr<message_filters::Synchronizer<
        message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, sensor_msgs::msg::CameraInfo>>> sync_;
        
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_img_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    cv::Ptr<cv::aruco::Dictionary> dictionary_;
    cv::Ptr<cv::aruco::DetectorParameters> detector_params_;
    cv::Mat camera_matrix_;
    cv::Mat dist_coeffs_;

    std::mutex data_mutex_;
    
    // Данные IMU
    double current_pitch_ = 0.0;
    double start_pitch_ = 0.0;
    bool ramp_detected_ = false;
    rclcpp::Time ramp_start_time_;
    rclcpp::Time last_flat_time_;

    // Данные ArUco
    bool marker_detected_ = false;
    double marker_x_ = 0.0;      // Боковое смещение (м)
    double marker_z_ = 0.0;      // Расстояние до маркера (м)
    double marker_yaw_ = 0.0;    // Угол отклонения (рад)
    
    // Защита от потери маркера (гистерезис)
    int missed_frames_count_ = 0;
    const int MAX_MISSED_FRAMES = 10; // ~0.25 секунды при 20 Hz

    static std::string stateName(State s) {
        switch (s) {
            case State::IDLE: return "IDLE";
            case State::SEARCHING: return "SEARCHING";
            case State::ALIGNING: return "ALIGNING";
            case State::DOCKING: return "DOCKING";
            case State::DONE: return "DONE";
        }
        return "UNKNOWN";
    }

    void setState(State s) {
        if (s == current_state_) return;
        current_state_ = s;
        std_msgs::msg::String msg;
        msg.data = stateName(s);
        state_pub_->publish(msg);
        RCLCPP_INFO(this->get_logger(), "State -> %s", msg.data.c_str());

        if (s == State::DOCKING) {
            start_pitch_ = current_pitch_;
            ramp_detected_ = false;
            last_flat_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
            RCLCPP_INFO(this->get_logger(), "Docking started. Baseline pitch: %.3f rad", start_pitch_);
        }
    }

    void startCallback(const std_srvs::srv::Trigger::Request::SharedPtr /*req*/,
                       std_srvs::srv::Trigger::Response::SharedPtr res) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (current_state_ == State::ALIGNING || current_state_ == State::DOCKING) {
            res->success = true;
            res->message = "Docking already in progress: " + stateName(current_state_);
            return;
        }
        
        marker_detected_ = false;
        ramp_detected_ = false;
        missed_frames_count_ = 0;
        last_flat_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
        setState(State::SEARCHING);
        res->success = true;
        res->message = "Docking sequence started";
    }

    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
        tf2::Quaternion q(msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        
        std::lock_guard<std::mutex> lock(data_mutex_);
        current_pitch_ = pitch;
    }

    void syncCallback(const sensor_msgs::msg::Image::ConstSharedPtr& rgb_msg,
                      const sensor_msgs::msg::CameraInfo::ConstSharedPtr& info_msg)
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (current_state_ == State::DONE) return;

        if (camera_matrix_.empty()) {
            camera_matrix_ = cv::Mat(3, 3, CV_64F, const_cast<double*>(info_msg->k.data()));
            dist_coeffs_ = cv::Mat(1, 5, CV_64F, const_cast<double*>(info_msg->d.data()));
        }

        try {
            cv_bridge::CvImagePtr cv_rgb = cv_bridge::toCvCopy(rgb_msg, sensor_msgs::image_encodings::BGR8);
            cv::Mat debug_img = cv_rgb->image.clone();

            std::vector<int> markerIds;
            std::vector<std::vector<cv::Point2f>> markerCorners;
            
            // 1. Детекция маркеров
            cv::aruco::detectMarkers(debug_img, dictionary_, markerCorners, markerIds, detector_params_);

            marker_detected_ = false;

            // 2. Если маркеры найдены, ищем наш (ID 0)
            if (!markerIds.empty()) {
                for (size_t i = 0; i < markerIds.size(); i++) {
                    if (markerIds[i] == 0) { // Ищем именно ID 0, как в SDF
                        std::vector<cv::Vec3d> rvecs, tvecs;
                        // 3. Оценка позы (размер маркера 0.2 м, как в SDF)
                        cv::aruco::estimatePoseSingleMarkers(markerCorners, 0.2, camera_matrix_, dist_coeffs_, rvecs, tvecs);
                        
                        // Отрисовка маркеров для отладки (безопасно для всех версий OpenCV 4.x)
                        cv::aruco::drawDetectedMarkers(debug_img, markerCorners, markerIds);

                        // tvec[0] = X (влево/вправо), tvec[2] = Z (вглубь камеры)
                        marker_x_ = tvecs[i][0];
                        marker_z_ = tvecs[i][2];
                        
                        // Вычисление Yaw из вектора вращения
                        cv::Mat rot_mat;
                        cv::Rodrigues(rvecs[i], rot_mat);
                        tf2::Matrix3x3 tf_rot_mat(
                            rot_mat.at<double>(0,0), rot_mat.at<double>(0,1), rot_mat.at<double>(0,2),
                            rot_mat.at<double>(1,0), rot_mat.at<double>(1,1), rot_mat.at<double>(1,2),
                            rot_mat.at<double>(2,0), rot_mat.at<double>(2,1), rot_mat.at<double>(2,2)
                        );
                        double roll, pitch, yaw;
                        tf_rot_mat.getRPY(roll, pitch, yaw);
                        marker_yaw_ = yaw;
                        
                        marker_detected_ = true;
                        break; 
                    }
                }
            }

            // Публикация отладочного изображения
            if (marker_detected_) {
                cv::putText(debug_img, "Marker ID: 0", cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 0), 2);
                cv::putText(debug_img, "X: " + std::to_string(marker_x_).substr(0,4) + " Z: " + std::to_string(marker_z_).substr(0,4), 
                            cv::Point(20, 70), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);
            }

            auto debug_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", debug_img).toImageMsg();
            debug_msg->header = rgb_msg->header;
            debug_img_pub_->publish(*debug_msg);

        } catch (const cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        }
    }

    void controlLoop() {
        std::lock_guard<std::mutex> lock(data_mutex_);
        geometry_msgs::msg::Twist cmd;
        
        double docking_speed = this->get_parameter("docking_speed").as_double();
        double kp_x = this->get_parameter("kp_lateral").as_double();
        double kp_yaw = this->get_parameter("kp_angular").as_double();
        double max_w = this->get_parameter("max_angular_speed").as_double();
        double x_tol = this->get_parameter("align_x_tol_m").as_double();
        double yaw_tol = this->get_parameter("align_yaw_tol_rad").as_double();
        double target_dist = this->get_parameter("target_distance_m").as_double();
        
        double pitch_thresh = this->get_parameter("imu_pitch_threshold").as_double();
        double flat_tol = this->get_parameter("imu_flat_tolerance").as_double();
        double flat_time_req = this->get_parameter("flat_time_required").as_double();

        switch (current_state_) {
            case State::IDLE:
                return;
                
            case State::SEARCHING: {
                if (marker_detected_ && marker_z_ > 0.0) {
                    setState(State::ALIGNING);
                }
                break;
            }
                
            case State::ALIGNING: {
                if (!marker_detected_ || marker_z_ <= 0.0) {
                    missed_frames_count_++;
                    if (missed_frames_count_ > MAX_MISSED_FRAMES) {
                        RCLCPP_WARN(this->get_logger(), "Marker lost for %d frames. Aborting alignment.", missed_frames_count_);
                        stopRobot();
                        setState(State::SEARCHING);
                        missed_frames_count_ = 0;
                    }
                    break; // Не прерываем цикл полностью, даем шанс на восстановление (cmd останется 0)
                }
                
                // Если маркер виден, сбрасываем счетчик
                missed_frames_count_ = 0;
                
                cmd.linear.x = docking_speed;
                cmd.angular.z = kp_x * marker_x_ + kp_yaw * marker_yaw_;
                
                if (cmd.angular.z > max_w) cmd.angular.z = max_w;
                if (cmd.angular.z < -max_w) cmd.angular.z = -max_w;
                
                if (std::abs(marker_x_) < x_tol && std::abs(marker_yaw_) < yaw_tol && marker_z_ < target_dist) {
                    setState(State::DOCKING);
                }
                break;
            }
                
            case State::DOCKING: { // ФИГУРНЫЕ СКОБКИ ОБЯЗАТЕЛЬНЫ для объявления переменных внутри case
                cmd.linear.x = docking_speed;
                if (marker_detected_ && marker_z_ > 0.0) {
                    cmd.angular.z = kp_yaw * marker_yaw_ * 0.5; // Очень мягкая коррекция
                } else {
                    cmd.angular.z = 0.0;
                }
                
                double pitch_diff = current_pitch_ - start_pitch_;
                
                if (!ramp_detected_ && std::abs(pitch_diff) > pitch_thresh) {
                    ramp_detected_ = true;
                    ramp_start_time_ = this->now();
                    RCLCPP_INFO(this->get_logger(), "IMU: Ramp detected! Pitch diff: %.3f rad", pitch_diff);
                }
                
                if (ramp_detected_) {
                    if (std::abs(pitch_diff) < flat_tol) {
                        if (last_flat_time_.seconds() == 0) {
                            last_flat_time_ = this->now();
                            RCLCPP_INFO(this->get_logger(), "IMU: Pitch returned to baseline, starting flat timer...");
                        }
                        
                        double time_flat = (this->now() - last_flat_time_).seconds();
                        if (time_flat > flat_time_req) {
                            setState(State::DONE);
                            RCLCPP_INFO(this->get_logger(), "IMU: Reached the top! Pitch stable at %.3f rad for %.1f sec",
                                        current_pitch_, time_flat);
                        }
                    } else {
                        if (last_flat_time_.seconds() != 0) {
                            RCLCPP_INFO(this->get_logger(), "IMU: Pitch deviated (%.3f rad), resetting flat timer", pitch_diff);
                        }
                        last_flat_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
                    }
                }
                break;
            } // КОНЕЦ БЛОКА DOCKING
                
            case State::DONE:
                break;
        }

        if (current_state_ == State::DONE) {
            stopRobot();
        } else {
            cmd_vel_pub_->publish(cmd);
        }
    }

    void stopRobot() {
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = 0.0;
        cmd.angular.z = 0.0;
        cmd_vel_pub_->publish(cmd);
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ChargingDockNode>());
    rclcpp::shutdown();
    return 0;
}