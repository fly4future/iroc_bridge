#include "iroc_bridge/iroc_bridge.hpp"

// Standard includes
#include <unistd.h>
#include <iostream>
#include <future>
#include <unordered_map>
#include <string>
#include <algorithm>

/* Implementation-only includes */
#include <diagnostic_msgs/msg/key_value.hpp>
#include <mrs_lib/mutex.h>
#include <mrs_lib/param_loader.h>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/set_bool.hpp>

// IROC messages
#include <iroc_common/call_service.h>


namespace iroc_bridge
{

IROCBridge::IROCBridge(rclcpp::NodeOptions options)
    : mrs_lib::Node("IROCBridge", options) {

  node_  = this_node_ptr();
  clock_ = node_->get_clock();

  cbkgrp_subs_   = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cbkgrp_ss_     = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cbkgrp_sc_     = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cbkgrp_timers_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  initialize();
}

void IROCBridge::initialize() {

  std::vector<char> hostname(1024);
  std::string       hostname_result;
  gethostname(hostname.data(), hostname.size()) == 0 ? hostname_result = std::string(hostname.data()) : hostname_result = "unknown";
  RCLCPP_INFO(node_->get_logger(), "Hostname: %s", hostname_result.c_str());

  mrs_lib::ParamLoader param_loader(node_, "IROCBridge");
  std::string          custom_config_path;
  param_loader.loadParam("custom_config", custom_config_path);

  // Custom config loaded first to have the priority, if not given it takes the default config file
  if (custom_config_path != "") {
    param_loader.addYamlFile(custom_config_path);
  }

  param_loader.addYamlFileFromParam("network_config");
  param_loader.addYamlFileFromParam("config");

  const auto robot_names = param_loader.loadParam2<std::vector<std::string>>("network/robot_names");

  // Arguments set config file
  const auto server_port = param_loader.loadParam2<int>("iroc_bridge/server_port");

  const auto main_timer_rate       = param_loader.loadParam2<double>("iroc_bridge/main_timer_rate");
  const auto _http_server_threads_ = param_loader.loadParam2<double>("iroc_bridge/http_server_threads");
  const auto no_message_timeout    = param_loader.loadParam2<rclcpp::Duration>("iroc_bridge/no_message_timeout");

  max_linear_speed_ = param_loader.loadParam2<double>("iroc_bridge/remote_control_limits/max_linear_speed");
  max_heading_rate_ = param_loader.loadParam2<double>("iroc_bridge/remote_control_limits/max_heading_rate");

  initializeMissionApi(param_loader);

  if (!param_loader.loadedSuccessfully()) {
    RCLCPP_ERROR(node_->get_logger(), "Could not load all parameters!");
    rclcpp::shutdown();
    exit(1);
  }

  // | ----------------- HTTP REST API callbacks ---------------- |
  // HTTP Server
  CROW_ROUTE(http_srv_, "/safety-area/world-origin").methods(crow::HTTPMethod::Post)([this](const crow::request &req) { return setOriginCallback(req); });
  CROW_ROUTE(http_srv_, "/safety-area/borders").methods(crow::HTTPMethod::Post)([this](const crow::request &req) { return setSafetyBorderCallback(req); });
  CROW_ROUTE(http_srv_, "/safety-area/obstacles").methods(crow::HTTPMethod::Post)([this](const crow::request &req) { return setObstacleCallback(req); });

  // Getters
  CROW_ROUTE(http_srv_, "/safety-area/world-origin").methods(crow::HTTPMethod::Get)([this](const crow::request &req) { return getOriginCallback(req); });
  CROW_ROUTE(http_srv_, "/safety-area/borders").methods(crow::HTTPMethod::Get)([this](const crow::request &req) { return getSafetyBorderCallback(req); });
  CROW_ROUTE(http_srv_, "/safety-area/obstacles").methods(crow::HTTPMethod::Get)([this](const crow::request &req) { return getObstaclesCallback(req); });

  // Mission endpoints
  CROW_ROUTE(http_srv_, "/mission").methods(crow::HTTPMethod::Post)([this](const crow::request &req) { return uploadMissionCallback(req); });
  CROW_ROUTE(http_srv_, "/mission").methods(crow::HTTPMethod::Get)([this](const crow::request &req) { return getMissionCallback(req); });
  CROW_ROUTE(http_srv_, "/mission").methods(crow::HTTPMethod::Delete)([this](const crow::request /*&req*/) { return unloadMissionCallback(); });
  // the current task changed: replaces it in one step (PUT /tasks/{uuid}); no task: a new one
  CROW_ROUTE(http_srv_, "/mission").methods(crow::HTTPMethod::Put)([this](const crow::request &req) {
    std::string current;
    {
      std::scoped_lock lock(mtx_mission_);
      current = currentTask();
    }
    return current.empty() ? uploadMissionCallback(req) : replaceTaskCallback(req, current);
  });

  // Mission control endpoints
  // TODO: CROW_REGEX_ROUTE(http_srv_, R"(/fleet/mission/(start|stop|pause))")
  CROW_ROUTE(http_srv_, "/mission/<string>").methods(crow::HTTPMethod::Post)([this](const crow::request &req, const std::string &type) {
    return changeFleetMissionStateCallback(req, type);
  });
  // TODO: CROW_REGEX_ROUTE(http_srv_, R"(/robots/(\w+)/mission/(start|stop|pause))")
  CROW_ROUTE(http_srv_, "/robots/<string>/mission/<string>")
      .methods(crow::HTTPMethod::Post)([this](const crow::request &req, const std::string &robot_name, const std::string &type) {
        return changeRobotMissionStateCallback(req, robot_name, type);
      });

  // Available robots endpoint
  CROW_ROUTE(http_srv_, "/robots").methods(crow::HTTPMethod::Get)([this](const crow::request &req) { return availableRobotsCallback(req); });

  // Command endpoints with robot name in the path (land, takeoff, hover, home)
  CROW_ROUTE(http_srv_, "/robots/<string>/<string>")
      .methods(crow::HTTPMethod::Post)([this](const crow::request &req, const std::string &robot_name, const std::string &command_type) {
        return commandCallback(req, command_type, robot_name);
      });

  // Command endpoint for all robots (land, takeoff, hover, home)
  CROW_ROUTE(http_srv_, "/robots/<string>").methods(crow::HTTPMethod::Post)([this](const crow::request &req, const std::string &command_type) {
    return commandCallback(req, command_type, std::nullopt);
  });

  // Remote control websocket
  CROW_WEBSOCKET_ROUTE(http_srv_, "/rc")
      .onopen([&](crow::websocket::connection &conn) {
        RCLCPP_INFO_STREAM(node_->get_logger(), "New remote control websocket connection: " << &conn);
        RCLCPP_INFO_STREAM(node_->get_logger(), "New remote control websocket connection: " << conn.get_remote_ip());
      })
      .onclose([&](crow::websocket::connection &conn, const std::string &reason, int code) {
        RCLCPP_INFO_STREAM(node_->get_logger(), "Websocket connection " << conn.get_remote_ip() << " closed: " << reason);
        RCLCPP_INFO_STREAM(node_->get_logger(), "Websocket connection " << &conn << " closed: " << reason << "code: " << code);
      })
      .onmessage([this](crow::websocket::connection &conn, const std::string &data, bool is_binary) { return remoteControlCallback(conn, data, is_binary); });

  // Telemetry websocket
  CROW_WEBSOCKET_ROUTE(http_srv_, "/telemetry")
      .onopen([&](crow::websocket::connection &conn) {
        RCLCPP_INFO_STREAM(node_->get_logger(), "New telemetry websocket connection: " << conn.get_remote_ip());
        RCLCPP_INFO_STREAM(node_->get_logger(), "New telemetry websocket connection: " << &conn);
        std::scoped_lock lock(mtx_telemetry_connections_);
        active_telemetry_connection_ = &conn;
      })
      .onclose([&](crow::websocket::connection &conn, const std::string &reason, int code) {
        RCLCPP_INFO_STREAM(node_->get_logger(), "Websocket connection " << conn.get_remote_ip() << " closed: " << reason);
        RCLCPP_INFO_STREAM(node_->get_logger(), "Websocket connection " << &conn << " closed: " << reason << "code: " << code);
        std::scoped_lock lock(mtx_telemetry_connections_);
        if (active_telemetry_connection_ == &conn) {
          active_telemetry_connection_ = nullptr;
        }
      });
  // Feedback websocket
  CROW_WEBSOCKET_ROUTE(http_srv_, "/mission/feedback")
      .onopen([&](crow::websocket::connection &conn) {
        RCLCPP_INFO_STREAM(node_->get_logger(), "New feedback websocket connection: " << &conn);
        RCLCPP_INFO_STREAM(node_->get_logger(), "New feedback websocket connection: " << conn.get_remote_ip());
        std::scoped_lock lock(mtx_feedback_connections_);
        active_feedback_connection_ = &conn;
      })
      .onclose([&](crow::websocket::connection &conn, const std::string &reason, [[maybe_unused]] int code) {
        RCLCPP_INFO_STREAM(node_->get_logger(), "Feedback websocket connection " << conn.get_remote_ip() << " closed: " << reason);
        RCLCPP_INFO_STREAM(node_->get_logger(), "Feedback websocket connection " << &conn << " closed: " << reason);
        std::scoped_lock lock(mtx_feedback_connections_);
        if (active_feedback_connection_ == &conn) {
          active_feedback_connection_ = nullptr;
        }
      });

  th_http_srv_ = std::thread([&]() { http_srv_.loglevel(crow::LogLevel::ERROR).port(server_port).concurrency(_http_server_threads_).run(); });
  RCLCPP_INFO_STREAM(node_->get_logger(), "HTTP server started on port " << server_port);
  th_http_srv_.detach();

  // | ----------------------- subscribers ---------------------- |

  mrs_lib::SubscriberHandlerOptions shopts;
  shopts.node               = node_;
  shopts.node_name          = "IROCBridge";
  shopts.no_message_timeout = no_message_timeout;
  shopts.threadsafe         = true;
  shopts.autostart          = true;

  // populate the robot handlers vector
  {
    std::scoped_lock lck(robot_handlers_.mtx);

    robot_handlers_.handlers.reserve(robot_names.size());
    for (const auto &robot_name : robot_names) {
      robot_handler_t robot_handler;
      // To share with fleet manager and planners
      robot_handler.robot_name = robot_name;
      // Saving only the robot names to fill up the rest during the parsing of the messages
      const std::string general_robot_info_topic_name = "/" + robot_name + "/general_robot_info_in";
      robot_handler.sh_general_robot_info             = mrs_lib::SubscriberHandler<mrs_msgs::msg::GeneralRobotInfo>(shopts, general_robot_info_topic_name);

      const std::string state_estimation_info_topic_name = "/" + robot_name + "/state_estimation_info_in";
      robot_handler.sh_state_estimation_info = mrs_lib::SubscriberHandler<mrs_msgs::msg::StateEstimationInfo>(shopts, state_estimation_info_topic_name);

      const std::string control_info_topic_name = "/" + robot_name + "/control_info_in";
      robot_handler.sh_control_info             = mrs_lib::SubscriberHandler<mrs_msgs::msg::ControlInfo>(shopts, control_info_topic_name);

      const std::string collision_avoidance_info_topic_name = "/" + robot_name + "/collision_avoidance_info_in";
      robot_handler.sh_collision_avoidance_info =
          mrs_lib::SubscriberHandler<mrs_msgs::msg::CollisionAvoidanceInfo>(shopts, collision_avoidance_info_topic_name);

      const std::string uav_info_topic_name = "/" + robot_name + "/uav_info_in";
      robot_handler.sh_uav_info             = mrs_lib::SubscriberHandler<mrs_msgs::msg::UavInfo>(shopts, uav_info_topic_name);

      const std::string system_health_info_topic_name = "/" + robot_name + "/system_health_info_in";
      robot_handler.sh_system_health_info             = mrs_lib::SubscriberHandler<mrs_msgs::msg::SystemHealthInfo>(shopts, system_health_info_topic_name);

      // No timeout for sensor info
      shopts.no_message_timeout = mrs_lib::no_timeout;

      const std::string sensor_info_topic_name = "/" + robot_name + "/sensor_info_in";
      robot_handler.sh_sensor_info             = mrs_lib::SubscriberHandler<mrs_msgs::msg::SensorInfo>(shopts, sensor_info_topic_name);

      // sc_set_world_origin_ = mrs_lib::ServiceClientHandler<mrs_msgs::srv::ReferenceStampedSrv>(node_, "~/set_world_origin_out", cbkgrp_sc_);
      // robot_handler.sc_takeoff = node_.serviceClient<std_srvs::Trigger>("/" + robot_name + node_.resolveName("svc/takeoff"));
      const std::string takeoff_service_name = "/" + robot_name + "/takeoff_svc_in";
      robot_handler.sc_takeoff               = mrs_lib::ServiceClientHandler<std_srvs::srv::Trigger>(node_, takeoff_service_name, cbkgrp_sc_);

      const std::string hover_service_name = "/" + robot_name + "/hover_svc_in";
      robot_handler.sc_hover               = mrs_lib::ServiceClientHandler<std_srvs::srv::Trigger>(node_, hover_service_name, cbkgrp_sc_);


      const std::string land_service_name = "/" + robot_name + "/land_svc_in";
      robot_handler.sc_land               = mrs_lib::ServiceClientHandler<std_srvs::srv::Trigger>(node_, land_service_name, cbkgrp_sc_);

      const std::string land_home_service_name = "/" + robot_name + "/land_home_svc_in";
      robot_handler.sc_land_home               = mrs_lib::ServiceClientHandler<std_srvs::srv::Trigger>(node_, land_home_service_name, cbkgrp_sc_);

      const std::string set_origin_service_name = "/" + robot_name + "/set_origin_svc_in";
      robot_handler.sc_set_origin               = mrs_lib::ServiceClientHandler<mrs_msgs::srv::ReferenceStampedSrv>(node_, set_origin_service_name, cbkgrp_sc_);

      const std::string set_safety_area_service_name = "/" + robot_name + "/set_safety_area_svc_in";
      robot_handler.sc_set_safety_area = mrs_lib::ServiceClientHandler<mrs_msgs::srv::SetSafetyBorderSrv>(node_, set_safety_area_service_name, cbkgrp_sc_);

      const std::string set_obstacle_service_name = "/" + robot_name + "/set_obstacle_svc_in";
      robot_handler.sc_set_obstacle               = mrs_lib::ServiceClientHandler<mrs_msgs::srv::SetObstacleSrv>(node_, set_obstacle_service_name, cbkgrp_sc_);

      const std::string velocity_reference_service_name = "/" + robot_name + "/velocity_reference_svc_in";
      robot_handler.sc_velocity_reference =
          mrs_lib::ServiceClientHandler<mrs_msgs::srv::VelocityReferenceStampedSrv>(node_, velocity_reference_service_name, cbkgrp_sc_);

      // | ----------------------- publishers ----------------------- |
      const std::string path_topic_name = "/" + robot_name + "/path_out";
      robot_handler.pub_path            = mrs_lib::PublisherHandler<mrs_msgs::msg::Path>(node_, path_topic_name);

      // move is necessary because copy construction of the subscribe handlers is deleted due to mutexes
      robot_handlers_.handlers.emplace_back(std::move(robot_handler));
    }
  }

  // | ------------------------- timers ------------------------- |
  mrs_lib::TimerHandlerOptions timer_opts_start;

  timer_opts_start.node           = node_;
  timer_opts_start.autostart      = true;
  timer_opts_start.callback_group = cbkgrp_timers_;

  {
    timer_main_ = std::make_shared<TimerType>(timer_opts_start, rclcpp::Rate(main_timer_rate, clock_), [this]() { this->timerMain(); });
  }

  th_death_check_ = std::thread(&IROCBridge::routine_death_check, this);
  th_death_check_.detach();

  // | --------------------- finish the init -------------------- |
  RCLCPP_INFO(node_->get_logger(), "initialized");

  RCLCPP_INFO(node_->get_logger(), R"(
   ___ ____   ___   ____ ____       _     _
  |_ _|  _ \ / _ \ / ___| __ ) _ __(_) __| | __ _  ___
   | || |_) | | | | |   |  _ \| '__| |/ _` |/ _` |/ _ \
   | ||  _ <| |_| | |___| |_) | |  | | (_| | (_| |  __/
  |___|_| \_\\___/ \____|____/|_|  |_|\__,_|\__, |\___|
                                            |___/
  )");
}

// --------------------------------------------------------------
// |                           timers                           |
// --------------------------------------------------------------

void IROCBridge::timerMain() {
  std::scoped_lock lck(robot_handlers_.mtx);

  // Parsing the messages to send in telemetry
  for (auto &rh : robot_handlers_.handlers) {
    const auto &robot_name = rh.robot_name;

    if (rh.sh_general_robot_info.newMsg()) {
      parseGeneralRobotInfo(rh.sh_general_robot_info.getMsg());
    }

    if (rh.sh_state_estimation_info.newMsg()) {
      parseStateEstimationInfo(rh.sh_state_estimation_info.getMsg(), robot_name);
    }

    if (rh.sh_control_info.newMsg()) {
      parseControlInfo(rh.sh_control_info.getMsg(), robot_name);
    }

    if (rh.sh_collision_avoidance_info.newMsg()) {
      parseCollisionAvoidanceInfo(rh.sh_collision_avoidance_info.getMsg(), robot_name);
    }

    if (rh.sh_uav_info.newMsg()) {
      parseUavInfo(rh.sh_uav_info.getMsg(), robot_name);
    }

    if (rh.sh_system_health_info.newMsg()) {
      parseSystemHealthInfo(rh.sh_system_health_info.getMsg(), robot_name);
    }

    if (rh.sh_sensor_info.newMsg()) {
      parseSensorInfo(rh.sh_sensor_info.getMsg(), robot_name);
    }
  }

}

// --------------------------------------------------------------
// |                  action client callbacks                   |
// --------------------------------------------------------------

// --------------------------------------------------------------
// |                 parsing and output methods                 |
// --------------------------------------------------------------

void IROCBridge::parseGeneralRobotInfo(mrs_msgs::msg::GeneralRobotInfo::ConstSharedPtr general_robot_info) {

  // "ready" as the mission manager reports it (preflight checks passed, no errors)
  bool ready = general_robot_info->ready_for_automatic_takeoff;
  {
    std::scoped_lock lock(mtx_mission_);
    if (const auto it = peers_.find(general_robot_info->robot_name); it != peers_.end() && steadyNow() - it->second.received < 2.0) {
      ready = it->second.msg.ready_to_start;
    }
  }

  json json_msg = {
      {"robot_name", general_robot_info->robot_name},
      {"robot_type", general_robot_info->robot_type},
      {"battery_state",
       {{"voltage", general_robot_info->battery_state.voltage},
        {"percentage", general_robot_info->battery_state.percentage},
        {"wh_drained", general_robot_info->battery_state.wh_drained}}},
      {"ready_to_start", ready},
      {"problems_preventing_start", json::list(general_robot_info->missing_for_automatic_takeoff.begin(), general_robot_info->missing_for_automatic_takeoff.end())},
      {"errors", json::list(general_robot_info->errors.begin(), general_robot_info->errors.end())}};

  sendTelemetryJsonMessage("GeneralRobotInfo", json_msg);
}

void IROCBridge::parseStateEstimationInfo(mrs_msgs::msg::StateEstimationInfo::ConstSharedPtr state_estimation_info, const std::string &robot_name) {
  // Create the JSON structure using initializer lists
  json json_msg = {
      {"robot_name", robot_name},
      {"estimation_frame", state_estimation_info->header.frame_id},
      {"above_ground_level_height", state_estimation_info->above_ground_level_height},
      {"current_estimator", state_estimation_info->current_estimator},

      {"local_pose",
       {{"x", state_estimation_info->local_pose.position.x},
        {"y", state_estimation_info->local_pose.position.y},
        {"z", state_estimation_info->local_pose.position.z},
        {"heading", state_estimation_info->local_pose.heading}}},

      {"global_pose",
       {{"latitude", state_estimation_info->global_pose.position.x},
        {"longitude", state_estimation_info->global_pose.position.y},
        {"altitude", state_estimation_info->global_pose.position.z},
        {"heading", state_estimation_info->global_pose.heading}}},

      {"velocity",
       {{"linear",
         {{"x", state_estimation_info->velocity.linear.x}, {"y", state_estimation_info->velocity.linear.y}, {"z", state_estimation_info->velocity.linear.z}}},
        {"angular",
         {{"x", state_estimation_info->velocity.angular.x},
          {"y", state_estimation_info->velocity.angular.y},
          {"z", state_estimation_info->velocity.angular.z}}}}},

      {"acceleration",
       {{"linear",
         {{"x", state_estimation_info->acceleration.linear.x},
          {"y", state_estimation_info->acceleration.linear.y},
          {"z", state_estimation_info->acceleration.linear.z}}},
        {"angular",
         {{"x", state_estimation_info->acceleration.angular.x},
          {"y", state_estimation_info->acceleration.angular.y},
          {"z", state_estimation_info->acceleration.angular.z}}}}},

      {"running_estimators", {json::list(state_estimation_info->running_estimators.begin(), state_estimation_info->running_estimators.end())}},

      {"switchable_estimators", {json::list(state_estimation_info->switchable_estimators.begin(), state_estimation_info->switchable_estimators.end())}}};

  sendTelemetryJsonMessage("StateEstimationInfo", json_msg);
}

void IROCBridge::parseControlInfo(mrs_msgs::msg::ControlInfo::ConstSharedPtr control_info, const std::string &robot_name) {
  json json_msg = {{"robot_name", robot_name},
                   {"active_controller", control_info->active_controller},
                   {"available_controllers", json::list(control_info->available_controllers.begin(), control_info->available_controllers.end())},
                   {"active_gains", control_info->active_gains},
                   {"available_gains", json::list(control_info->available_gains.begin(), control_info->available_gains.end())},
                   {"active_tracker", control_info->active_tracker},
                   {"available_trackers", json::list(control_info->available_trackers.begin(), control_info->available_trackers.end())},
                   {"active_constraints", control_info->active_constraints},
                   {"available_constraints", json::list(control_info->available_constraints.begin(), control_info->available_constraints.end())},
                   {"thrust", control_info->throttle}};

  sendTelemetryJsonMessage("ControlInfo", json_msg);
}

void IROCBridge::parseCollisionAvoidanceInfo(mrs_msgs::msg::CollisionAvoidanceInfo::ConstSharedPtr collision_avoidance_info, const std::string &robot_name) {
  json json_msg = {
      {"robot_name", robot_name},
      {"collision_avoidance_enabled", collision_avoidance_info->collision_avoidance_enabled},
      {"avoiding_collision", collision_avoidance_info->avoiding_collision},
      {"other_robots_visible", json::list(collision_avoidance_info->other_robots_visible.begin(), collision_avoidance_info->other_robots_visible.end())},
  };

  sendTelemetryJsonMessage("CollisionAvoidanceInfo", json_msg);
}

void IROCBridge::parseUavInfo(mrs_msgs::msg::UavInfo::ConstSharedPtr uav_info, const std::string &robot_name) {
  json json_msg = {{"robot_name", robot_name},
                   {"armed", uav_info->armed},
                   {"offboard", uav_info->offboard},
                   {"flight_state", uav_info->flight_state},
                   {"flight_duration", uav_info->flight_duration},
                   {"mass_nominal", uav_info->mass_nominal}};

  sendTelemetryJsonMessage("UavInfo", json_msg);
}

void IROCBridge::parseSensorInfo(mrs_msgs::msg::SensorInfo::ConstSharedPtr sensor_info, const std::string &robot_name) {

  crow::json::rvalue json_msg = crow::json::load(sensor_info->details);
  if (!json_msg) {
    RCLCPP_INFO_STREAM_THROTTLE(node_->get_logger(), *clock_, 1000, "Could not parse sensor details JSON string: " << sensor_info->details);

    return;
  }
  json telemetry_msg = {{"robot_name", robot_name}, {"sensor_type", sensor_info->type}, {"details", json_msg}};

  sendTelemetryJsonMessage("SensorInfo", telemetry_msg);
}

void IROCBridge::parseSystemHealthInfo(mrs_msgs::msg::SystemHealthInfo::ConstSharedPtr system_health_info, const std::string &robot_name) {
  // Create arrays for node_cpu_loads
  json node_cpu_loads = json::list();
  for (size_t i = 0; i < system_health_info->onboard_computer_info.node_cpu_loads.size(); i++) {
    const auto &node_cpu_load = system_health_info->onboard_computer_info.node_cpu_loads[i];

    // Create a nested array for each node_cpu_load using initializer list
    json node_entry = json::list({node_cpu_load.node_name, node_cpu_load.cpu_load});

    node_cpu_loads[i] = std::move(node_entry);
  }

  // Create array for available_sensors
  json available_sensors = json::list();
  for (size_t i = 0; i < system_health_info->available_sensors.size(); i++) {
    const auto &available_sensor = system_health_info->available_sensors[i];

    json sensor_details = sensorDetailsToJson(available_sensor.details);
    // Create an object for each required_sensor using initializer list
    available_sensors[i] = {{"name", available_sensor.name},
                            {"status", available_sensor.message},
                            {"ready", available_sensor.ready},
                            {"rate", available_sensor.rate},
                            {"details", sensor_details}};
  }

  // Create the main JSON object using initializer list
  json json_msg = {{"robot_name", robot_name},
                   {"cpu_load", system_health_info->onboard_computer_info.cpu_load},
                   {"free_ram", system_health_info->onboard_computer_info.free_ram},
                   {"total_ram", system_health_info->onboard_computer_info.total_ram},
                   {"free_hdd", system_health_info->onboard_computer_info.free_hdd},
                   {"hw_api_rate", system_health_info->hw_api_rate},
                   {"control_manager_rate", system_health_info->control_manager_rate},
                   {"state_estimation_rate", system_health_info->state_estimation_rate},
                   {"wifi_interface", system_health_info->onboard_computer_info.wifi_interface},
                   {"wifi_link_quality", system_health_info->onboard_computer_info.wifi_link_quality},
                   {"wifi_signal_dbm", system_health_info->onboard_computer_info.wifi_signal_dbm},
                   {"node_cpu_loads", node_cpu_loads},
                   {"available_sensors", available_sensors}};

  sendTelemetryJsonMessage("SystemHealthInfo", json_msg);
}

// --------------------------------------------------------------
// |                       helper methods                       |
// --------------------------------------------------------------
crow::json::wvalue IROCBridge::sensorDetailsToJson(const std::vector<diagnostic_msgs::msg::KeyValue> &details) {
  crow::json::wvalue details_json;
  // Try to recover the original type from the string value
  for (const auto &detail : details) {
    // boolean case
    if (detail.value == "true") {
      details_json[detail.key] = true;
      continue;
    }

    if (detail.value == "false") {
      details_json[detail.key] = false;
      continue;
    }

    // nan case
    if (detail.value == "nan") {
      details_json[detail.key] = nullptr;
      continue;
    }

    double      val{};
    const auto &s = detail.value;
    // numeric case using std::from_chars for better performance and to avoid exceptions
    auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), val);
    if (ec == std::errc{} && ptr == s.data() + s.size()) {
      details_json[detail.key] = val;
      continue;
    }

    // fallback: string
    details_json[detail.key] = detail.value;
  }
  return details_json;
}

void IROCBridge::sendTelemetryJsonMessage(const std::string &type, json &json_msg) {
  json_msg["type"]    = type;
  std::string message = json_msg.dump();

  // the last message of each type about this drone, for GET /robots/<name>/state (also from other drones)
  if (message.find("\"robot_name\":\"" + robot_name_ + "\"") != std::string::npos) {
    std::scoped_lock lock(mtx_mission_);
    own_telemetry_[type] = message;
  }

  if (active_telemetry_connection_) {
    try {
      active_telemetry_connection_->send_text(message);
    }
    catch (const std::exception &e) {
      RCLCPP_WARN_STREAM_THROTTLE(node_->get_logger(), *clock_, 1000, "Websocket send_text failed, removing connection: " << e.what());
      active_telemetry_connection_ = nullptr;
    }
  }
}

void IROCBridge::sendFeedbackJsonMessage(json &json_msg) {
  std::string message = json_msg.dump();

  if (active_feedback_connection_) {
    try {
      active_feedback_connection_->send_text(message);
    }
    catch (const std::exception &e) {
      RCLCPP_WARN_STREAM_THROTTLE(node_->get_logger(), *clock_, 1000, "Websocket send_text failed, removing connection: " << e.what());
      active_feedback_connection_ = nullptr;
    }
  }
}

template <typename ServiceType>
IROCBridge::result_t IROCBridge::callService(mrs_lib::ServiceClientHandler<ServiceType> &sc, const std::shared_ptr<typename ServiceType::Request> &request,
                                             const std::chrono::milliseconds timeout) {
  return iroc_common::callService(sc, request, node_->get_logger(), clock_, timeout);
}

template <typename ServiceType>
IROCBridge::result_t IROCBridge::callService(mrs_lib::ServiceClientHandler<ServiceType> &sc, const std::shared_ptr<typename ServiceType::Request> &request,
                                             const std::shared_ptr<typename ServiceType::Response> &response, const std::chrono::milliseconds timeout) {
  return iroc_common::callService(sc, request, response, node_->get_logger(), clock_, timeout);
}

void IROCBridge::routine_death_check() {
  // to enable graceful exit, the server needs to be stopped
  while (rclcpp::ok())
    clock_->sleep_for(std::chrono::milliseconds(500));
  RCLCPP_INFO(node_->get_logger(), "Stopping the HTTP server.");
  http_srv_.stop();
}

IROCBridge::robot_handler_t *IROCBridge::findRobotHandler(const std::string &robot_name, robot_handlers_t &robot_handlers) {
  for (auto &rh : robot_handlers.handlers) {
    if (rh.robot_name == robot_name)
      return &rh;
  }

  return nullptr;
}

/**
 * \brief Callback that is called when a websocket message is received, it checks the command and sends it to the robot
 * through a
 * [`mrs_msgs::VelocityReferenceStampedSrv`](https://ctu-mrs.github.io/mrs_msgs/srv/VelocityReferenceStampedSrv.html)
 * service.
 *
 * \param conn Crow Websocket connection
 * \param data Data received from the websocket.
 * \param is_binary Flag if the data is binary
 * \return void
 *
 * \note The velocity values are normalized between -1.0 and 1.0, where:
 * - For `x`, `y`, `z`: Values are multiplied by max_linear_speed_ ros param
 * - For `heading`: Values are multiplied by max_heading_rate_ ros param
 *
 * **Command Structure:**
 * - `{"command": "message", "data": "Hello, world!"}`
 * - `{"command": "move", "robot_name": "robot_1", "data": {"x": 0.5, "y": 0.5, "z": 0.5, "heading": 0.5}}`
 *
 * **Response Messages:**
 * - For successful `message` command: `{"status": "Ok, received message"}`
 * - For successful `move` command: `{"ok": true, "message": "Movement command sent"}`
 * - For JSON parsing errors: `{"error": "Failed to parse JSON"}`
 * - For missing robot name: `{"error": "Missing robot_id"}`
 * - For invalid robot name: `{"error": "Robot not found"}`
 * - For unknown commands: `{"ok": false, "message": "Unknown command"}`
 * - For movement command failures: `{"ok": false, "message": "Failed to send movement command: [error details]"}`
 */
void IROCBridge::remoteControlCallback(crow::websocket::connection &conn, const std::string &data, [[maybe_unused]] bool is_binary) {
  // Convert and check if the received data is a valid JSON
  crow::json::rvalue json_data = crow::json::load(data);
  if (!json_data || !json_data.has("command") || !json_data.has("data")) {
    RCLCPP_WARN_STREAM(node_->get_logger(), "Failed to parse JSON from websocket message: " << data);
    conn.send_text("{\"error\": \"Failed to parse JSON or missing 'command'/'data'\"}");
    return;
  }

  json        json_response;
  std::string command = json_data["command"].s();
  if (command == "message") {
    RCLCPP_INFO_STREAM(node_->get_logger(), "Received message from " << conn.get_remote_ip() << ": " << json_data["data"].s());
    conn.send_text("{\"status\": \"Ok, received message\"}");
  } else if (command == "move") {
    std::scoped_lock lck(robot_handlers_.mtx);

    // Robot id validation
    if (!json_data.has("robot_name")) {
      RCLCPP_WARN_STREAM(node_->get_logger(), "Missing robot_name in websocket message: " << data);
      conn.send_text("{\"error\": \"Missing robot_id\"}");
      return;
    }

    std::string robot_name = json_data["robot_name"].s();
    if (!std::any_of(robot_handlers_.handlers.begin(), robot_handlers_.handlers.end(),
                     [robot_name](const robot_handler_t &rh) { return rh.robot_name == robot_name; })) {
      RCLCPP_WARN_STREAM(node_->get_logger(), "Robot \"" << robot_name << "\" not found in websocket message: " << data);
      conn.send_text("{\"error\": \"Robot not found\"}");
      return;
    }

    crow::json::rvalue movement_data = json_data["data"];

    std::shared_ptr<mrs_msgs::srv::VelocityReferenceStampedSrv::Request> request = std::make_shared<mrs_msgs::srv::VelocityReferenceStampedSrv::Request>();

    request->reference.header.frame_id = "fcu_untilted";

    request->reference.reference.velocity.x       = movement_data["x"].d() * max_linear_speed_;
    request->reference.reference.velocity.y       = movement_data["y"].d() * max_linear_speed_;
    request->reference.reference.velocity.z       = movement_data["z"].d() * max_linear_speed_;
    request->reference.reference.heading_rate     = movement_data["heading"].d() * max_heading_rate_;
    request->reference.reference.use_heading_rate = true;

    auto *robot_handler_ptr = findRobotHandler(robot_name, robot_handlers_);
    auto  res               = callService<mrs_msgs::srv::VelocityReferenceStampedSrv>(robot_handler_ptr->sc_velocity_reference, request);

    if (res.success) {
      json_response["ok"]      = true;
      json_response["message"] = "Movement command sent";
    } else {
      json_response["ok"]      = false;
      json_response["message"] = "Failed to send movement command: " + res.message;
    }
  } else {
    RCLCPP_WARN_STREAM(node_->get_logger(), "Unknown command in websocket message: " << command);
    json_response["ok"]      = false;
    json_response["message"] = "Unknown command";
  }
  conn.send_text(json_response.dump());
}

} // namespace iroc_bridge
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(iroc_bridge::IROCBridge)
