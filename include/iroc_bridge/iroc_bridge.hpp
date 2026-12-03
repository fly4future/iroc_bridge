#pragma once

/**
 * \file iroc_bridge.hpp
 * \brief Bidirectional translator between the web frontend (HTTP/WebSocket) and ROS 2.
 *
 * IROCBridge is a ROS 2 composable component that exposes a Crow HTTP server
 * (default port 8080, configurable via the 'iroc_bridge/server_port' ROS parameter)
 * and WebSocket endpoints for real-time telemetry, mission feedback, and remote control.
 *
 * Key data flows:
 * - **Telemetry (ROS -> Web):** A main timer polls per-robot subscriber handlers and
 *   converts MRS diagnostic messages to JSON, broadcasting them via WebSocket.
 * - **Missions and commands (Web <-> ROS):** everything goes to the mission manager of the drone
 *   this bridge runs on (tasks, operator commands, safety area / world origin); the mission managers
 *   share it with the other drones. The bridge serves the whole fleet: it reads every drone's
 *   heartbeat and the leader's plan from the swarm topics (src/mission_api.cpp).
 * - **Remote control (Web -> ROS):** A WebSocket endpoint receives joystick-style velocity
 *   commands and forwards them to the per-robot velocity_reference service.
 *
 * See st_mission_manager/docs/ui_api.md for the API.
 */

/* ROS */
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

/* mrs_lib */
#include <mrs_lib/node.h>
#include <mrs_lib/service_client_handler.h>
#include <mrs_lib/subscriber_handler.h>
#include <mrs_lib/publisher_handler.h>
#include <mrs_lib/param_loader.h>

/* ROS messages */
#include <mrs_msgs/msg/path.hpp>
#include <mrs_msgs/msg/reference_stamped.hpp>
#include <mrs_msgs/msg/general_robot_info.hpp>
#include <mrs_msgs/msg/state_estimation_info.hpp>
#include <mrs_msgs/msg/control_info.hpp>
#include <mrs_msgs/msg/collision_avoidance_info.hpp>
#include <mrs_msgs/msg/uav_info.hpp>
#include <mrs_msgs/msg/system_health_info.hpp>
#include <mrs_msgs/msg/sensor_info.hpp>
#include <mrs_msgs/msg/safety_border.hpp>
#include <mrs_msgs/msg/point2_d.hpp>

/* ROS services */
#include <std_srvs/srv/trigger.hpp>
#include <mrs_msgs/srv/reference_stamped_srv.hpp>
#include <mrs_msgs/srv/set_safety_border_srv.hpp>
#include <mrs_msgs/srv/velocity_reference_stamped_srv.hpp>
#include <mrs_msgs/srv/set_obstacle_srv.hpp>

/* Mission manager interfaces */
#include <mission_manager_msgs/msg/environment.hpp>
#include <mission_manager_msgs/msg/heartbeat.hpp>
#include <mission_manager_msgs/msg/mission_command.hpp>
#include <mission_manager_msgs/msg/plan.hpp>
#include <mission_manager_msgs/msg/query.hpp>
#include <mission_manager_msgs/msg/query_reply.hpp>
#include <mission_manager_msgs/msg/roster.hpp>
#include <mission_manager_msgs/msg/task.hpp>
#include <mission_manager_msgs/srv/send_command.hpp>
#include <mission_manager_msgs/srv/set_environment.hpp>
#include <mission_manager_msgs/srv/set_roster.hpp>
#include <mission_manager_msgs/srv/submit_task.hpp>
#include <std_msgs/msg/bool.hpp>
#include <mrs_msgs/msg/safety_area_manager_diagnostics.hpp>
#include <condition_variable>

/* IROC */
#include <iroc_common/call_service.h>
#include <iroc_common/result.h>

/* Eigen */
#include <Eigen/Core>

/* Third party */
#include "crow.h"
#include "crow/middlewares/cors.h"

/* STL */
#include <map>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>
#include <string>
#include <memory>

namespace iroc_bridge
{

using json = crow::json::wvalue;

using vec3_t = Eigen::Vector3d;
using vec4_t = Eigen::Vector4d;

using HeartbeatMsg   = mission_manager_msgs::msg::Heartbeat;
using PlanMsg        = mission_manager_msgs::msg::Plan;
using TaskMsg        = mission_manager_msgs::msg::Task;
using EnvironmentMsg = mission_manager_msgs::msg::Environment;
using CommandMsg     = mission_manager_msgs::msg::MissionCommand;
using RosterMsg      = mission_manager_msgs::msg::Roster;
using QueryMsg       = mission_manager_msgs::msg::Query;
using QueryReplyMsg  = mission_manager_msgs::msg::QueryReply;
/**
 * \brief HTTP/WebSocket-to-ROS 2 bridge (ROS 2 composable component).
 *
 * Translates between the web frontend and the ROS 2 system. Hosts a Crow HTTP
 * server with REST endpoints and WebSocket channels for telemetry streaming,
 * mission feedback, and remote control. Communicates with robots and the fleet
 * manager via ROS service clients and an action client.
 */
class IROCBridge : public mrs_lib::Node {
public:
  IROCBridge(rclcpp::NodeOptions options);

private:
  rclcpp::Node::SharedPtr  node_;
  rclcpp::Clock::SharedPtr clock_;

  rclcpp::CallbackGroup::SharedPtr cbkgrp_subs_;   ///< Callback group for subscribers.
  rclcpp::CallbackGroup::SharedPtr cbkgrp_ss_;     ///< Callback group for service servers.
  rclcpp::CallbackGroup::SharedPtr cbkgrp_sc_;     ///< Callback group for service clients.
  rclcpp::CallbackGroup::SharedPtr cbkgrp_timers_; ///< Callback group for timers.

  /** \brief Loads config, creates HTTP server sets up subscribers, service clients, WebSocket endpoints, and timers. */
  void initialize(void);
  /** \brief Graceful shutdown handler. */
  void shutdown();

  // | ---------------------- HTTP server --------------------- |

  std::thread                  th_http_srv_; ///< Thread running the Crow HTTP server.
  crow::App<crow::CORSHandler> http_srv_;    ///< Crow HTTP server with CORS middleware (port 8080).

  using result_t = iroc_common::result_t;

  /**
   * \brief Return type for HTTP command actions.
   *
   * - `success`: Whether the underlying ROS service call(s) succeeded.
   * - `body`: Structured JSON response with per-robot results.
   * - `status_code`: HTTP status code to return to the client.
   */
  struct action_result_t
  {
    bool         success;
    json         body;
    crow::status status_code;
  };

  // | ---------------------- Command types --------------------- |

  /**
   * \brief Supported robot command types mapped from HTTP endpoint strings.
   */
  enum class CommandType
  {
    Takeoff,
    Land,
    Hover,
    Home,
    Set_Origin,
    Set_SafetyBorder,
    Set_Obstacle,
    Unknown
  };


  // | ---------------------- ROS parameters ------------------ |

  double max_linear_speed_; ///< Maximum linear velocity for remote control commands (m/s).
  double max_heading_rate_; ///< Maximum heading angular rate for remote control commands (rad/s).

  // | ---------------------- Per-robot handlers --------------------- |

  /**
   * \brief Per-robot ROS interface bundle: subscribers for telemetry topics and
   * service clients for control commands.
   *
   * One instance per robot. Subscribers poll diagnostic topics (GeneralRobotInfo,
   * StateEstimationInfo, ControlInfo, etc.) and service clients issue commands
   * (takeoff, land, hover, set_origin, set_safety_area, set_obstacle, velocity_reference).
   */
  struct robot_handler_t
  {
    std::string                                                       robot_name;
    mrs_lib::SubscriberHandler<mrs_msgs::msg::GeneralRobotInfo>       sh_general_robot_info;
    mrs_lib::SubscriberHandler<mrs_msgs::msg::StateEstimationInfo>    sh_state_estimation_info;
    mrs_lib::SubscriberHandler<mrs_msgs::msg::ControlInfo>            sh_control_info;
    mrs_lib::SubscriberHandler<mrs_msgs::msg::CollisionAvoidanceInfo> sh_collision_avoidance_info;
    mrs_lib::SubscriberHandler<mrs_msgs::msg::UavInfo>                sh_uav_info;
    mrs_lib::SubscriberHandler<mrs_msgs::msg::SystemHealthInfo>       sh_system_health_info;
    mrs_lib::SubscriberHandler<mrs_msgs::msg::SensorInfo>             sh_sensor_info;

    mrs_lib::ServiceClientHandler<std_srvs::srv::Trigger>                     sc_takeoff;
    mrs_lib::ServiceClientHandler<std_srvs::srv::Trigger>                     sc_hover;
    mrs_lib::ServiceClientHandler<std_srvs::srv::Trigger>                     sc_land;
    mrs_lib::ServiceClientHandler<std_srvs::srv::Trigger>                     sc_land_home;
    mrs_lib::ServiceClientHandler<mrs_msgs::srv::ReferenceStampedSrv>         sc_set_origin;
    mrs_lib::ServiceClientHandler<mrs_msgs::srv::SetSafetyBorderSrv>          sc_set_safety_area;
    mrs_lib::ServiceClientHandler<mrs_msgs::srv::SetObstacleSrv>              sc_set_obstacle;
    mrs_lib::ServiceClientHandler<mrs_msgs::srv::VelocityReferenceStampedSrv> sc_velocity_reference;

    mrs_lib::PublisherHandler<mrs_msgs::msg::Path> pub_path; ///< Path publisher for visualization.
  };

  /**
   * \brief Thread-safe container for all per-robot handler bundles.
   */
  struct robot_handlers_t
  {
    std::recursive_mutex         mtx; ///< Guards access to the handlers vector.
    std::vector<robot_handler_t> handlers;
  } robot_handlers_;

  /// Maps command name strings ("takeoff", "land", etc.) to the corresponding service client member pointer.
  std::map<std::string, mrs_lib::ServiceClientHandler<std_srvs::srv::Trigger> robot_handler_t::*> trigger_command_handlers_ = {
      {"takeoff", &robot_handler_t::sc_takeoff},
      {"land", &robot_handler_t::sc_land},
      {"hover", &robot_handler_t::sc_hover},
      {"home", &robot_handler_t::sc_land_home}};

  // | ----------------------- Main timer ----------------------- |

  std::shared_ptr<TimerType> timer_main_;
  /** \brief Polls all robot subscribers for new messages and triggers telemetry parsing/broadcasting. */
  void timerMain();

  // | ----------------------- Mission manager (src/mission_api.cpp) ----------------------- |

  std::string robot_name_;   ///< The drone this bridge runs on.
  double      plan_wait_s_;  ///< POST /mission waits this long for the leader's plan.
  double      approval_timeout_s_;  ///< The mission managers' approval_timeout (shown to the UI).
  double      query_timeout_s_;  ///< GET /robots/<other>/state waits this long for the other drone's bridge.

  mrs_lib::ServiceClientHandler<mission_manager_msgs::srv::SubmitTask>     sc_submit_task_;
  mrs_lib::ServiceClientHandler<mission_manager_msgs::srv::SendCommand>    sc_send_command_;
  mrs_lib::ServiceClientHandler<mission_manager_msgs::srv::SetEnvironment> sc_set_environment_;
  mrs_lib::ServiceClientHandler<mission_manager_msgs::srv::SetRoster>      sc_set_roster_;

  rclcpp::Subscription<HeartbeatMsg>::SharedPtr   sub_heartbeat_;
  rclcpp::Subscription<PlanMsg>::SharedPtr        sub_plan_;
  rclcpp::Subscription<TaskMsg>::SharedPtr        sub_task_;
  rclcpp::Subscription<EnvironmentMsg>::SharedPtr sub_environment_;
  rclcpp::Subscription<RosterMsg>::SharedPtr      sub_roster_;
  rclcpp::Subscription<QueryMsg>::SharedPtr       sub_query_;
  rclcpp::Subscription<QueryReplyMsg>::SharedPtr  sub_query_reply_;
  rclcpp::Subscription<mrs_msgs::msg::SafetyAreaManagerDiagnostics>::SharedPtr sub_safety_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_gs_connected_;
  rclcpp::Publisher<QueryMsg>::SharedPtr            pub_query_;
  rclcpp::Publisher<QueryReplyMsg>::SharedPtr       pub_query_reply_;

  struct peer_t
  {
    HeartbeatMsg msg;
    double       received = 0.0;  ///< steady clock [s]
  };
  /// One task of the fleet: several run at once (a cooperative one and single-drone ones), one per drone.
  struct task_t
  {
    std::optional<TaskMsg> task;      ///< What the drones hold (from /swarm/task): the parameters the UI shows.
    std::string            replaced_by;  ///< The task that replaced this one before its START ("" = none).
    std::optional<PlanMsg> plan;      ///< The plan its drones follow (newest non-proposal).
    std::optional<PlanMsg> proposal;  ///< An amendment waiting for approval.
    bool                   sent = false;  ///< sent on /telemetry since the last change
    double                 updated = 0.0; ///< steady clock [s]
    // legacy API only: the drones drop an ended task, so how it ended is taken from how it looked before
    std::string last_live;       ///< its state while drones still held it ("" = never seen held)
    double      ended_at = 0.0;  ///< steady clock [s] when nobody held it any more (0 = held)
    std::string ended_as;        ///< "finished", "aborted", "cancelled" (never started) or "failed"
  };
  std::map<std::string, peer_t> peers_;     ///< Every drone's last heartbeat (also this one's).
  std::map<std::string, task_t> tasks_;     ///< By task uuid.
  std::optional<EnvironmentMsg> environment_;  ///< What this drone was told (fleet-wide or for it), merged.
  std::optional<RosterMsg>      roster_;
  std::optional<mrs_msgs::msg::SafetyAreaManagerDiagnostics> own_safety_;  ///< What MRS on this drone has.
  std::map<std::string, std::string> own_telemetry_;  ///< Last /telemetry message per type about this drone.
  std::mutex                    mtx_mission_;  ///< Guards the members above.

  std::map<std::string, QueryReplyMsg> replies_;  ///< Answers to this bridge's queries, by request id.
  std::mutex                    mtx_replies_;
  std::condition_variable       cv_replies_;

  std::shared_ptr<TimerType> timer_status_;  ///< 2 Hz: MissionStatus, peer telemetry, feedback, gs link
  void                       initializeMissionApi(mrs_lib::ParamLoader &param_loader);
  void                       timerStatus();
  void                       onHeartbeat(const HeartbeatMsg &msg);
  void                       onPlan(const PlanMsg &msg);
  void                       onTask(const TaskMsg &msg);
  void                       forgetOldTasks();  ///< call with mtx_mission_ held
  void                       onEnvironment(const EnvironmentMsg &msg);
  void                       onQuery(const QueryMsg &msg);

  double steadyNow() const;
  bool   inFleet(const std::string &name) const;  ///< call with mtx_mission_ held
  json   planToJson(const PlanMsg &plan, bool proposal);
  /// The task the legacy /mission routes mean: this drone's, else the newest. Call with mtx_mission_ held.
  std::string currentTask();
  json   taskJson(const std::string &uuid);  ///< call with mtx_mission_ held
  /// The task as the upload body (POST /mission) would give it, so the UI can show and edit what the drones hold.
  json   taskToJson(const TaskMsg &task);
  /// What GET /tasks lists: every task still held by a drone, and the newest ended ones. Call with mtx_mission_ held.
  std::vector<std::string> listedTasks();
  bool   heldByAnyDrone(const std::string &uuid);  ///< call with mtx_mission_ held
  std::string taskState(const PlanMsg &plan);  ///< call with mtx_mission_ held
  // Legacy fleet-manager API (/mission, /mission/feedback) for the old waypoint page: FROZEN, bug fixes only; it goes
  // once waypoint missions are planned on the swarm page. Like the fleet manager it reports a mission while it runs and
  // an ended one for legacy_hold_s_ only, then "none".
  void        trackEndings(double now);                          ///< call with mtx_mission_ held
  std::string legacyState(const std::string &uuid, double now);  ///< call with mtx_mission_ held
  static constexpr double legacy_hold_s_ = 30.0;
  json        legacy_feedback_;  ///< the last /mission/feedback message (GET /mission repeats its progress)
  json   statusJson(const HeartbeatMsg &msg, double age);
  /// This drone as it is: safety area from MRS, telemetry, mission status (JSON text).
  std::string ownStateJson();
  /// Sends an operator command through the own mission manager.
  crow::response sendCommand(std::uint8_t type, const std::string &target, const std::string &plan_id,
                             const std::string &task_uuid = "", bool fleet = false);
  /// POST /fleet/{abort,pause,resume}: every drone of the fleet, whatever task it flies.
  crow::response fleetCommandCallback(const std::string &type);
  /// PUT /tasks/{uuid}: the upload body as a new task that replaces task uuid before its START.
  crow::response replaceTaskCallback(const crow::request &req, const std::string &uuid);
  crow::response taskCommand(const std::string &uuid, const std::string &type, const std::string &plan_id);
  crow::response setEnvironment(EnvironmentMsg env, const crow::json::rvalue &body);
  crow::response fleetCallback();
  crow::response setRosterCallback(const crow::request &req);
  crow::response robotInfoCallback(const std::string &robot, const std::string &what);

  // | ----------------------- Telemetry parsing ----------------------- |

  /** \brief Parses GeneralRobotInfo into JSON (battery, ready state, errors) and broadcasts via telemetry WebSocket. */
  void parseGeneralRobotInfo(mrs_msgs::msg::GeneralRobotInfo::ConstSharedPtr general_robot_info);

  /** \brief Parses StateEstimationInfo into JSON (pose, velocity, acceleration, estimators) and broadcasts. */
  void parseStateEstimationInfo(mrs_msgs::msg::StateEstimationInfo::ConstSharedPtr state_estimation_info, const std::string &robot_name);

  /** \brief Parses ControlInfo into JSON (controllers, trackers, thrust) and broadcasts. */
  void parseControlInfo(mrs_msgs::msg::ControlInfo::ConstSharedPtr control_info, const std::string &robot_name);

  /** \brief Parses CollisionAvoidanceInfo into JSON (enabled, avoiding, visible robots) and broadcasts. */
  void parseCollisionAvoidanceInfo(mrs_msgs::msg::CollisionAvoidanceInfo::ConstSharedPtr collision_avoidance_info, const std::string &robot_name);

  /** \brief Parses UavInfo into JSON (armed, offboard, flight state/duration, mass) and broadcasts. */
  void parseUavInfo(mrs_msgs::msg::UavInfo::ConstSharedPtr uav_info, const std::string &robot_name);

  /** \brief Parses SensorInfo (pre-formatted JSON details string) and broadcasts. */
  void parseSensorInfo(mrs_msgs::msg::SensorInfo::ConstSharedPtr sensor_info, const std::string &robot_name);

  /** \brief Parses SystemHealthInfo into JSON (CPU, RAM, HDD, rates, GNSS, sensors) and broadcasts. */
  void parseSystemHealthInfo(mrs_msgs::msg::SystemHealthInfo::ConstSharedPtr uav_info, const std::string &robot_name);

  // | ----------------------- JSON output methods ----------------------- |

  /** \brief Sends a JSON message via the mission feedback WebSocket channel. */
  void sendFeedbackJsonMessage(json &json_msg);

  /** \brief Adds a "type" field and sends a JSON message via the telemetry WebSocket channel. */
  void sendTelemetryJsonMessage(const std::string &type, json &json_msg);

  /**
   * \brief Finds a robot handler by name via linear search.
   * \return Pointer to the handler, or nullptr if not found.
   */
  robot_handler_t *findRobotHandler(const std::string &robot_name, robot_handlers_t &robot_handlers);

  // | ----------------------- Command dispatch ----------------------- |


  // | ----------------------- REST API callbacks ----------------------- |

  /** \brief POST: Sets the world origin (lat/lon) for all robots via set_origin service. */
  crow::response setOriginCallback(const crow::request &req);

  /** \brief GET: Returns the current world origin from the fleet manager. */
  crow::response getOriginCallback(const crow::request &req);

  /** \brief POST: Sets the safety border for all robots from a JSON polygon definition. */
  crow::response setSafetyBorderCallback(const crow::request &req);

  /** \brief GET: Returns the current safety border from the fleet manager. */
  crow::response getSafetyBorderCallback(const crow::request &req);

  /** \brief POST: Sets obstacles for all robots from a JSON obstacles array. */
  crow::response setObstacleCallback(const crow::request &req);

  /** \brief GET: Returns the current obstacles list from the fleet manager. */
  crow::response getObstaclesCallback(const crow::request &req);

  /** \brief POST: A task for the fleet (WaypointPlanner / CoveragePlanner); waits for the plan. */
  crow::response uploadMissionCallback(const crow::request &req);
  /// The upload body as a task. A response (400 / 409) when it is not one. Drones holding `replaced` count as free.
  std::optional<crow::response> parseTask(const crow::json::rvalue &j, TaskMsg &task, std::string &note,
                                          const std::string &replaced = "");
  /// Hands the task to the own mission manager and waits for its plan (the answer of POST /mission).
  crow::response submitTask(const TaskMsg &task, bool start_when_planned, const std::string &note);
  /// Drones free for a new task; those holding `free_task` (the one being replaced) count as free.
  std::vector<std::string> availableDrones(std::string &left_out, const std::string &free_task = "");

  /** \brief DELETE: Cancels the task before START. */
  crow::response unloadMissionCallback();

  /** \brief GET: The plan, its state and a pending amendment. */
  crow::response getMissionCallback(const crow::request &req);

  /** \brief POST /mission/<start|pause|resume|abort|stop|approve|reject>. */
  crow::response changeFleetMissionStateCallback(const crow::request &req, const std::string &type);

  /** \brief POST /robots/<name>/mission/<pause|stop>: kept for the current UI (hover / home of one drone). */
  crow::response changeRobotMissionStateCallback(const crow::request &req, const std::string &robot_name, const std::string &type);

  /** \brief GET: Returns a JSON array of available robots (name + type) that have sent at least one message. */
  crow::response availableRobotsCallback(const crow::request &req);

  /**
   * \brief POST: Dispatches a command to one robot (if specified) or all robots.
   * Routes to commandAction() with the appropriate robot name list.
   */
  crow::response commandCallback(const crow::request &req, const std::string &command_type, std::optional<std::string> robot_name);

  // | ----------------------- WebSocket callbacks ----------------------- |

  /**
   * \brief Handles WebSocket RC messages: "message" (echo) and "move" (velocity command).
   * Move commands scale x/y/z/heading by max_linear_speed_/max_heading_rate_ and call the velocity service.
   */
  void remoteControlCallback(crow::websocket::connection &conn, const std::string &data, bool is_binary);

  // | ----------------------- Service call helpers ----------------------- |

  /** \brief Limit for fleet manager services that call every robot in turn (each call to a robot
   *         is itself limited to iroc_common::DEFAULT_SERVICE_TIMEOUT). */
  static constexpr std::chrono::milliseconds FLEET_SERVICE_TIMEOUT{std::chrono::seconds(60)};

  /** \brief Convenience wrapper around iroc_common::callService() (fire-and-forget variant). */
  template <typename ServiceType>
  result_t callService(mrs_lib::ServiceClientHandler<ServiceType> &sc, const std::shared_ptr<typename ServiceType::Request> &request,
                       std::chrono::milliseconds timeout = iroc_common::DEFAULT_SERVICE_TIMEOUT);

  /** \brief Convenience wrapper around iroc_common::callService() (response-capturing variant). */
  template <typename ServiceType>
  result_t callService(mrs_lib::ServiceClientHandler<ServiceType> &sc, const std::shared_ptr<typename ServiceType::Request> &request,
                       const std::shared_ptr<typename ServiceType::Response> &response,
                       std::chrono::milliseconds timeout = iroc_common::DEFAULT_SERVICE_TIMEOUT);

  crow::json::wvalue sensorDetailsToJson(const std::vector<diagnostic_msgs::msg::KeyValue> &details);

  // | ----------------------- Background threads & WebSocket state ----------------------- |

  std::thread th_death_check_;     ///< Monitors rclcpp::ok() and stops HTTP server on ROS shutdown.
  std::thread th_telemetry_check_; ///< Reserved for future telemetry monitoring.

  /** \brief Background thread that blocks until ROS shuts down, then gracefully stops the HTTP server. */
  void routine_death_check();

  crow::websocket::connection *active_telemetry_connection_ = nullptr; ///< Current telemetry WebSocket client (single-client model).
  std::mutex                   mtx_telemetry_connections_;             ///< Guards active_telemetry_connection_.
  crow::websocket::connection *active_feedback_connection_ = nullptr;  ///< Current feedback WebSocket client (single-client model).
  std::mutex                   mtx_feedback_connections_;              ///< Guards active_feedback_connection_.

};

} // namespace iroc_bridge
