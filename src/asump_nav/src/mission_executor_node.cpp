#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <asump_localization/srv/get_waypoint.hpp>
#include <asump_localization/srv/set_floor.hpp>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

using namespace std::placeholders;
using namespace std::chrono_literals;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;
using Trigger = std_srvs::srv::Trigger;
using GetWaypoint = asump_localization::srv::GetWaypoint;
using SetFloor = asump_localization::srv::SetFloor;

class MissionExecutor : public rclcpp::Node
{
public:
    MissionExecutor() : Node("mission_executor")
    {
        // ==================== Параметры ====================
        action_name_ = declare_parameter<std::string>("action_name", "navigate_to_pose");
        start_service_name_ = declare_parameter<std::string>("start_service_name", "/mission/start");
        waypoint_service_name_ = declare_parameter<std::string>("waypoint_service_name", "/mission/get_waypoint");
        estop_topic_ = declare_parameter<std::string>("estop_topic", "/estop");
        mission_status_topic_ = declare_parameter<std::string>("mission_status_topic", "/mission/status");
        retry_limit_ = declare_parameter<int>("retry_limit", 2);
        retry_delay_sec_ = declare_parameter<double>("retry_delay_sec", 2.0);
        skip_unreachable_ = declare_parameter<bool>("skip_unreachable", true);
        auto_start_ = declare_parameter<bool>("auto_start", false);  // ← ПО УМОЛЧАНИЮ FALSE!

        // ==================== Многоэтажность ====================
        // Список этажей в порядке уборки ("floor_1", "floor_2", ...).
        // Пустой список = одноэтажный режим (старое поведение).
        floors_ = declare_parameter<std::vector<std::string>>("floors", std::vector<std::string>{});
        stairs_pose_topic_ = declare_parameter<std::string>("stairs_pose_topic", "/zones/stairs_pose");
        set_floor_service_name_ = declare_parameter<std::string>("set_floor_service_name", "/floor_manager/set_floor");
        climb_start_service_name_ = declare_parameter<std::string>("climb_start_service_name", "/stair_climber/start");
        climb_state_topic_ = declare_parameter<std::string>("climb_state_topic", "/stair_climber/state");
        climb_timeout_sec_ = declare_parameter<double>("climb_timeout_sec", 180.0);
        // Пауза после смены этажа: ждём перезапуск локализации
        // (rtabmap + авто-инициализация pose_initializer у лестницы)
        post_switch_delay_sec_ = declare_parameter<double>("post_switch_delay_sec", 20.0);

        floor_switch_enabled_ = !floors_.empty();

        // ==================== Publishers / Subscribers ====================
        mission_status_pub_ = create_publisher<std_msgs::msg::String>(mission_status_topic_, 10);
        estop_sub_ = create_subscription<std_msgs::msg::Bool>(
            estop_topic_, 10, std::bind(&MissionExecutor::estopCallback, this, _1));

        if (floor_switch_enabled_) {
            // zones_publisher публикует latched + 1 Гц, надёжно ловим оба случая
            auto latched_qos = rclcpp::QoS(1).transient_local().reliable();
            stairs_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
                stairs_pose_topic_, latched_qos,
                [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
                    stairs_pose_ = *msg;
                    has_stairs_pose_ = true;
                });
            climb_state_sub_ = create_subscription<std_msgs::msg::String>(
                climb_state_topic_, latched_qos,
                std::bind(&MissionExecutor::climbStateCallback, this, _1));
        }

        // ==================== Сервис для ручного старта ====================
        start_mission_srv_ = create_service<Trigger>(
            "/start_coverage_mission",
            [this](const std::shared_ptr<Trigger::Request>,
                   std::shared_ptr<Trigger::Response> res) {
                RCLCPP_INFO(get_logger(), "Manual mission start requested");
                res->success = true;
                res->message = "Mission starting";
                state_ = State::IDLE;
                tryStartMission();
            });

        // ==================== Clients ====================
        nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, action_name_);
        start_client_ = create_client<Trigger>(start_service_name_);
        waypoint_client_ = create_client<GetWaypoint>(waypoint_service_name_);
        if (floor_switch_enabled_) {
            set_floor_client_ = create_client<SetFloor>(set_floor_service_name_);
            climb_start_client_ = create_client<Trigger>(climb_start_service_name_);
            RCLCPP_INFO(get_logger(), "Multi-floor mode: %zu floors, first: %s",
                        floors_.size(), floors_.front().c_str());
        }

        // ==================== Init timer ====================
        init_timer_ = create_wall_timer(1s, std::bind(&MissionExecutor::initTimerCallback, this));

        RCLCPP_INFO(get_logger(), "Mission executor initialized (auto_start=%s)",
                    auto_start_ ? "true" : "false");
    }

private:
    enum class State {
        IDLE, STARTING, EXECUTING, WAITING_RETRY, PAUSED_ESTOP,
        FLOOR_TRANSIT,      // едем к лестнице текущего этажа
        CLIMBING,           // stair_climber везёт робота на новый этаж
        SWITCHING_FLOOR,    // вызван set_floor, локализация перезапускается
        WAITING_LOCALIZATION,  // пауза на авто-инициализацию позы
        DONE, FAILED
    };

    void initTimerCallback()
    {
        if (!auto_start_ || estop_active_ || state_ != State::IDLE) return;
        tryStartMission();
    }

    void tryStartMission()
    {
        if (state_ != State::IDLE) return;

        if (!start_client_->wait_for_service(2s) || !waypoint_client_->wait_for_service(2s)) {
            publishMissionStatus("WAITING_FOR_MISSION_SERVICES");
            startRetryTimer(2.0);
            return;
        }

        state_ = State::STARTING;
        publishMissionStatus("REQUESTING_MISSION_START");

        auto request = std::make_shared<Trigger::Request>();
        start_client_->async_send_request(
            request,
            [this](rclcpp::Client<Trigger>::SharedFuture future) {
                try {
                    auto response = future.get();
                    if (!response->success) {
                        RCLCPP_WARN(get_logger(), "Mission start failed: %s", response->message.c_str());
                        state_ = State::IDLE;
                        publishMissionStatus("MISSION_START_FAILED");
                        return;
                    }
                    RCLCPP_INFO(get_logger(), "Mission started: %s", response->message.c_str());
                    publishMissionStatus("MISSION_STARTED");
                    requestWaypoint(true);
                } catch (const std::exception & e) {
                    RCLCPP_ERROR(get_logger(), "Exception in start callback: %s", e.what());
                    state_ = State::IDLE;
                    publishMissionStatus("START_EXCEPTION");
                }
            });
    }

    void requestWaypoint(bool advance)
    {
        if (estop_active_) return;
        if (!waypoint_client_->wait_for_service(2s)) {
            publishMissionStatus("WAITING_FOR_WAYPOINT_SERVICE");
            startRetryTimer(1.0);
            return;
        }

        auto request = std::make_shared<GetWaypoint::Request>();
        request->advance = advance;
        waypoint_client_->async_send_request(
            request,
            [this, advance](rclcpp::Client<GetWaypoint>::SharedFuture future) {
                try {
                    auto response = future.get();
                    if (!response->success) {
                        if (response->finished) {
                            missionCompleted();
                        } else {
                            handleFailure("WAYPOINT_SERVICE_ERROR");
                        }
                        return;
                    }
                    current_index_ = response->index;
                    total_waypoints_ = response->total;
                    current_goal_pose_ = response->pose.pose;
                    frame_id_ = response->pose.header.frame_id.empty() ? "map" : response->pose.header.frame_id;
                    retry_count_ = 0;
                    RCLCPP_INFO(get_logger(), "Waypoint %d/%d: (%.2f, %.2f)",
                                current_index_ + 1, total_waypoints_,
                                current_goal_pose_.position.x, current_goal_pose_.position.y);
                    publishMissionStatus("RECEIVED_WAYPOINT_" + std::to_string(current_index_ + 1));
                    sendCurrentGoal();
                } catch (const std::exception & e) {
                    RCLCPP_ERROR(get_logger(), "Exception in waypoint callback: %s", e.what());
                    handleFailure("WAYPOINT_EXCEPTION");
                }
            });
    }

    void sendCurrentGoal()
    {
        if (estop_active_) { state_ = State::PAUSED_ESTOP; return; }
        if (current_index_ < 0) { requestWaypoint(true); return; }

        if (!nav_client_->wait_for_action_server(5s)) {
            RCLCPP_WARN(get_logger(), "Action server %s not available", action_name_.c_str());
            publishMissionStatus("WAITING_FOR_ACTION_SERVER");
            startRetryTimer(2.0);
            return;
        }

        NavigateToPose::Goal goal_msg;
        goal_msg.pose.header.frame_id = frame_id_;
        goal_msg.pose.header.stamp = now();
        goal_msg.pose.pose = current_goal_pose_;

        auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        send_goal_options.goal_response_callback =
            [this](const GoalHandleNav::SharedPtr & goal_handle) {
                current_goal_handle_ = goal_handle;
                if (!goal_handle) {
                    RCLCPP_ERROR(get_logger(), "Goal rejected by action server");
                    goal_active_ = false;
                    handleFailure("GOAL_REJECTED");
                }
            };
        send_goal_options.result_callback =
            [this](const GoalHandleNav::WrappedResult & result) {
                goal_active_ = false;
                current_goal_handle_ = nullptr;
                if (estop_active_ || state_ == State::PAUSED_ESTOP || state_ == State::WAITING_RETRY) return;

                switch (result.code) {
                    case rclcpp_action::ResultCode::SUCCEEDED:
                        RCLCPP_INFO(get_logger(), "Waypoint %d/%d reached", current_index_ + 1, total_waypoints_);
                        publishMissionStatus("WAYPOINT_REACHED_" + std::to_string(current_index_ + 1));
                        requestWaypoint(true);
                        break;
                    case rclcpp_action::ResultCode::CANCELED:
                        handleFailure("CANCELED");
                        break;
                    case rclcpp_action::ResultCode::ABORTED:
                        handleFailure("ABORTED");
                        break;
                    default:
                        handleFailure("UNKNOWN");
                        break;
                }
            };

        state_ = State::EXECUTING;
        goal_active_ = true;
        nav_client_->async_send_goal(goal_msg, send_goal_options);
    }

    void handleFailure(const std::string & reason)
    {
        if (estop_active_) return;
        if (retry_count_ < retry_limit_) {
            retry_count_++;
            RCLCPP_WARN(get_logger(), "Retry %d/%d. Reason: %s", retry_count_, retry_limit_, reason.c_str());
            state_ = State::WAITING_RETRY;
            startRetryTimer(retry_delay_sec_);
            return;
        }
        if (skip_unreachable_) {
            RCLCPP_WARN(get_logger(), "Skipping waypoint %d", current_index_ + 1);
            requestWaypoint(true);
            return;
        }
        state_ = State::FAILED;
        publishMissionStatus("FAILED_" + reason);
    }

    void missionCompleted()
    {
        // Многоэтажный режим: после уборки этажа едем к лестнице
        if (floor_switch_enabled_ && current_floor_idx_ + 1 < floors_.size()) {
            RCLCPP_INFO(get_logger(), "Floor %s coverage done, heading to stairs",
                        floors_[current_floor_idx_].c_str());
            publishMissionStatus("FLOOR_DONE_" + floors_[current_floor_idx_]);
            current_goal_handle_ = nullptr;
            goToStairs();
            return;
        }
        state_ = State::DONE;
        RCLCPP_INFO(get_logger(), "=== MISSION COMPLETED ===");
        publishMissionStatus("MISSION_COMPLETED");
    }

    // ==================== Переключение этажей ====================
    // Цепочка: уборка этажа завершена -> NavigateToPose к лестнице ->
    // сервис stair_climber/start -> ждём состояние DONE ->
    // сервис floor_manager/set_floor -> пауза на локализацию ->
    // новая миссия на новом этаже.

    void goToStairs()
    {
        if (estop_active_) return;
        state_ = State::FLOOR_TRANSIT;

        if (!has_stairs_pose_) {
            publishMissionStatus("WAITING_FOR_STAIRS_POSE");
            startDelayTimer(1.0, [this]() { goToStairs(); });
            return;
        }

        if (!nav_client_->wait_for_action_server(5s)) {
            publishMissionStatus("WAITING_FOR_ACTION_SERVER");
            startDelayTimer(2.0, [this]() { goToStairs(); });
            return;
        }

        publishMissionStatus("GOING_TO_STAIRS");

        NavigateToPose::Goal goal_msg;
        goal_msg.pose.header.frame_id =
            stairs_pose_.header.frame_id.empty() ? "map" : stairs_pose_.header.frame_id;
        goal_msg.pose.header.stamp = now();
        goal_msg.pose.pose = stairs_pose_.pose;

        auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        send_goal_options.goal_response_callback =
            [this](const GoalHandleNav::SharedPtr & goal_handle) {
                current_goal_handle_ = goal_handle;
                if (!goal_handle) {
                    RCLCPP_ERROR(get_logger(), "Stairs goal rejected by action server");
                    retryFloorStep("STAIRS_GOAL_REJECTED",
                                   [this]() { goToStairs(); }, "FAILED_STAIRS");
                }
            };
        send_goal_options.result_callback =
            [this](const GoalHandleNav::WrappedResult & result) {
                current_goal_handle_ = nullptr;
                if (estop_active_ || state_ == State::PAUSED_ESTOP) return;
                if (state_ != State::FLOOR_TRANSIT) return;

                if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
                    RCLCPP_INFO(get_logger(), "Stairs reached, starting climb");
                    publishMissionStatus("STAIRS_REACHED");
                    retry_count_ = 0;
                    startClimb();
                } else {
                    retryFloorStep("STAIRS_GOAL_FAILED",
                                   [this]() { goToStairs(); }, "FAILED_STAIRS");
                }
            };

        nav_client_->async_send_goal(goal_msg, send_goal_options);
    }

    void startClimb()
    {
        if (estop_active_) return;

        if (!climb_start_client_->wait_for_service(2s)) {
            publishMissionStatus("WAITING_FOR_CLIMB_SERVICE");
            startDelayTimer(2.0, [this]() { startClimb(); });
            return;
        }

        state_ = State::CLIMBING;
        publishMissionStatus("CLIMBING_STAIRS");

        // Страховочный таймаут на случай зависания stair_climber
        climb_timeout_timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(climb_timeout_sec_ * 1000.0)),
            [this]() {
                climb_timeout_timer_.reset();
                if (state_ == State::CLIMBING) {
                    RCLCPP_ERROR(get_logger(), "Stair climb timed out");
                    state_ = State::FAILED;
                    publishMissionStatus("FAILED_CLIMB_TIMEOUT");
                }
            });

        auto request = std::make_shared<Trigger::Request>();
        climb_start_client_->async_send_request(
            request,
            [this](rclcpp::Client<Trigger>::SharedFuture future) {
                try {
                    auto response = future.get();
                    if (!response->success) {
                        RCLCPP_WARN(get_logger(), "Climb start failed: %s",
                                    response->message.c_str());
                        if (climb_timeout_timer_) climb_timeout_timer_->cancel();
                        retryFloorStep("CLIMB_START_FAILED",
                                       [this]() { startClimb(); }, "FAILED_CLIMB");
                    }
                } catch (const std::exception & e) {
                    RCLCPP_ERROR(get_logger(), "Exception in climb start: %s", e.what());
                }
            });
    }

    void climbStateCallback(const std_msgs::msg::String::SharedPtr msg)
    {
        if (state_ != State::CLIMBING) return;
        if (msg->data == "DONE") {
            if (climb_timeout_timer_) climb_timeout_timer_->cancel();
            RCLCPP_INFO(get_logger(), "Climb done, switching floor");
            publishMissionStatus("CLIMB_DONE");
            switchFloor();
        }
    }

    void switchFloor()
    {
        if (estop_active_) return;
        state_ = State::SWITCHING_FLOOR;

        const std::string next_floor = floors_[current_floor_idx_ + 1];
        publishMissionStatus("SWITCHING_FLOOR_" + next_floor);

        if (!set_floor_client_->wait_for_service(5s)) {
            retryFloorStep("SET_FLOOR_SERVICE_UNAVAILABLE",
                           [this]() { switchFloor(); }, "FAILED_FLOOR_SWITCH");
            return;
        }

        auto request = std::make_shared<SetFloor::Request>();
        request->floor_id = next_floor;
        // Ответ может идти десятки секунд: floor_manager перезапускает
        // лаунч локализации (загрузка БД rtabmap нового этажа)
        set_floor_client_->async_send_request(
            request,
            [this, next_floor](rclcpp::Client<SetFloor>::SharedFuture future) {
                try {
                    auto response = future.get();
                    if (!response->success) {
                        RCLCPP_ERROR(get_logger(), "SetFloor failed: %s",
                                     response->message.c_str());
                        retryFloorStep("SET_FLOOR_FAILED",
                                       [this]() { switchFloor(); }, "FAILED_FLOOR_SWITCH");
                        return;
                    }
                    current_floor_idx_++;
                    has_stairs_pose_ = false;  // лестница нового этажа придёт от zones_publisher
                    retry_count_ = 0;
                    RCLCPP_INFO(get_logger(), "Now on floor %s", next_floor.c_str());
                    publishMissionStatus("FLOOR_SWITCHED_" + next_floor);

                    // Ждём локализацию на новом этаже (pose_initializer
                    // выстрелит сам по зоне stairs), затем новая миссия
                    state_ = State::WAITING_LOCALIZATION;
                    publishMissionStatus("WAITING_FOR_LOCALIZATION");
                    startDelayTimer(post_switch_delay_sec_, [this]() {
                        current_index_ = -1;
                        state_ = State::IDLE;
                        tryStartMission();
                    });
                } catch (const std::exception & e) {
                    RCLCPP_ERROR(get_logger(), "Exception in set_floor: %s", e.what());
                    retryFloorStep("SET_FLOOR_EXCEPTION",
                                   [this]() { switchFloor(); }, "FAILED_FLOOR_SWITCH");
                }
            });
    }

    // Повтор шага смены этажа с тем же лимитом, что и waypoints
    void retryFloorStep(const std::string & reason,
                        std::function<void()> retry_fn,
                        const std::string & fail_status)
    {
        if (estop_active_) return;
        if (retry_count_ < retry_limit_) {
            retry_count_++;
            RCLCPP_WARN(get_logger(), "Retry %d/%d. Reason: %s",
                        retry_count_, retry_limit_, reason.c_str());
            startDelayTimer(retry_delay_sec_, retry_fn);
            return;
        }
        state_ = State::FAILED;
        publishMissionStatus(fail_status);
    }

    void startDelayTimer(double delay_sec, std::function<void()> callback)
    {
        if (delay_timer_) delay_timer_->cancel();
        auto delay = std::chrono::milliseconds(static_cast<int>(delay_sec * 1000.0));
        delay_timer_ = create_wall_timer(delay, [this, callback]() {
            delay_timer_.reset();
            if (!estop_active_) callback();
        });
    }

    void estopCallback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        estop_active_ = msg->data;
        if (estop_active_) {
            paused_from_ = state_;
            state_ = State::PAUSED_ESTOP;
            if (current_goal_handle_) nav_client_->async_cancel_goal(current_goal_handle_);
        } else if (state_ == State::PAUSED_ESTOP) {
            if (paused_from_ == State::FLOOR_TRANSIT) {
                goToStairs();
            } else if (paused_from_ == State::CLIMBING ||
                       paused_from_ == State::SWITCHING_FLOOR ||
                       paused_from_ == State::WAITING_LOCALIZATION) {
                // Подъём и перезапуск локализации не прерываются estop'ом
                // исполнителя (stair_climber/floor_manager живут отдельно)
                state_ = paused_from_;
            } else if (current_index_ >= 0) {
                sendCurrentGoal();
            } else {
                state_ = State::IDLE;
                tryStartMission();
            }
        }
    }

    void startRetryTimer(double delay_sec)
    {
        if (retry_timer_) retry_timer_->cancel();
        auto delay = std::chrono::milliseconds(static_cast<int>(delay_sec * 1000.0));
        retry_timer_ = create_wall_timer(delay, [this]() {
            retry_timer_.reset();
            if (state_ == State::WAITING_RETRY && !estop_active_) {
                if (current_index_ >= 0) sendCurrentGoal();
                else requestWaypoint(true);
            }
        });
    }

    void publishMissionStatus(const std::string & status)
    {
        std_msgs::msg::String msg;
        msg.data = status;
        mission_status_pub_->publish(msg);
        RCLCPP_INFO(get_logger(), "Status: %s", status.c_str());
    }

    // Members
    std::string action_name_, start_service_name_, waypoint_service_name_;
    std::string estop_topic_, mission_status_topic_;
    int retry_limit_;
    double retry_delay_sec_;
    bool skip_unreachable_, auto_start_;
    State state_ = State::IDLE;
    State paused_from_ = State::IDLE;
    std::string frame_id_ = "map";
    geometry_msgs::msg::Pose current_goal_pose_;
    int current_index_ = -1, total_waypoints_ = 0, retry_count_ = 0;
    bool estop_active_ = false, goal_active_ = false;

    // Многоэтажность
    std::vector<std::string> floors_;
    size_t current_floor_idx_ = 0;
    bool floor_switch_enabled_ = false;
    std::string stairs_pose_topic_, set_floor_service_name_;
    std::string climb_start_service_name_, climb_state_topic_;
    double climb_timeout_sec_, post_switch_delay_sec_;
    geometry_msgs::msg::PoseStamped stairs_pose_;
    bool has_stairs_pose_ = false;

    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
    GoalHandleNav::SharedPtr current_goal_handle_;
    rclcpp::Client<Trigger>::SharedPtr start_client_;
    rclcpp::Client<GetWaypoint>::SharedPtr waypoint_client_;
    rclcpp::Client<SetFloor>::SharedPtr set_floor_client_;
    rclcpp::Client<Trigger>::SharedPtr climb_start_client_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr stairs_pose_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr climb_state_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mission_status_pub_;
    rclcpp::Service<Trigger>::SharedPtr start_mission_srv_;
    rclcpp::TimerBase::SharedPtr init_timer_, retry_timer_;
    rclcpp::TimerBase::SharedPtr delay_timer_, climb_timeout_timer_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MissionExecutor>());
    rclcpp::shutdown();
    return 0;
}