// The mission side of the bridge: everything goes to the mission manager of the drone this bridge runs on,
// and the whole fleet is served from the swarm topics (heartbeats, plan, environment).
// API: st_mission_manager/docs/ui_api.md

#include "iroc_bridge/iroc_bridge.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <random>
#include <thread>
#include <algorithm>
#include <atomic>

#include <iroc_common/call_service.h>
#include <mrs_msgs/msg/state.hpp>

namespace iroc_bridge
{

namespace
{

using HB = HeartbeatMsg;

const char *phase_name(std::uint8_t phase) {
  static const char *names[] = {"GROUNDED", "PREPARING", "READY",     "TAKEOFF",          "STANDBY",   "EXECUTING", "PAUSED",
                                "HOLD",     "RETURNING", "LANDING",   "EXTERNAL_CONTROL", "EMERGENCY", "ABORTED"};
  return phase < 13 ? names[phase] : "UNKNOWN";
}

const char *flight_name(std::uint8_t flight) {
  static const char *names[] = {"UNKNOWN", "ON_GROUND", "TAKING_OFF", "HOVERING", "FLYING", "LANDING", "MANUAL", "EMERGENCY"};
  return flight < 8 ? names[flight] : "UNKNOWN";
}

// MRS controls the drone (OFFBOARD on - from heartbeat's mrs_state)
bool offboard(std::uint8_t mrs_state) {
  using S = mrs_msgs::msg::State;
  switch (mrs_state) {
    case S::STATE_OFFBOARD:
    case S::STATE_TAKEOFF:
    case S::STATE_MIDAIR:
    case S::STATE_HOVER:
    case S::STATE_GOTO:
    case S::STATE_TRAJECTORY:
    case S::STATE_LAND:
    case S::STATE_EHOVER:
    case S::STATE_ELAND:
    case S::STATE_FAILSAFE:
      return true;
    default:
      return false;
  }
}

const char *step_kind_name(std::uint8_t kind) {
  static const char *names[] = {"WAIT_FOR_PEERS", "FORMATION_LEG", "PATH"};
  return kind < 3 ? names[kind] : "UNKNOWN";
}

std::string plan_id(const PlanMsg &plan) {
  return plan.task_uuid + "#" + std::to_string(plan.epoch);
}

double seconds(const builtin_interfaces::msg::Time &t) {
  return static_cast<double>(t.sec) + 1e-9 * static_cast<double>(t.nanosec);
}

crow::response json_response(int code, const json &body) {
  crow::response res(code, body.dump());
  res.set_header("Content-Type", "application/json");
  return res;
}

crow::response message_response(int code, const std::string &message) {
  return json_response(code, json({{"message", message}}));
}

bool is_number(const crow::json::rvalue &v) {
  return v.t() == crow::json::type::Number;
}

std::string join(const std::vector<std::string> &names) {
  std::string out;
  for (const auto &n : names) {
    out += (out.empty() ? "" : ", ") + n;
  }
  return out;
}

double number_or(const crow::json::rvalue &j, const char *key, double fallback) {
  return j.has(key) && is_number(j[key]) ? j[key].d() : fallback;
}

mission_manager_msgs::msg::GeoPoint geo_point(const crow::json::rvalue &p) {
  mission_manager_msgs::msg::GeoPoint g;
  g.lat = p["x"].d();
  g.lon = p["y"].d();
  return g;
}

json waypoint_json(const mission_manager_msgs::msg::Waypoint &w) {
  return json({{"lat", w.lat}, {"lon", w.lon}, {"z", w.z}, {"heading", w.heading}});
}

json zone_points_json(const mission_manager_msgs::msg::Zone &zone) {
  json points = json::list();
  for (std::size_t i = 0; i < zone.polygon.size(); i++) {
    points[i] = json({{"x", zone.polygon[i].lat}, {"y", zone.polygon[i].lon}});
  }
  return points;
}

// The mission manager's services answer {accepted, message}; iroc_common::callService expects {success, ...}.
template <typename ServiceType>
std::shared_ptr<typename ServiceType::Response> call(mrs_lib::ServiceClientHandler<ServiceType> &sc,
                                                     const std::shared_ptr<typename ServiceType::Request> &request, std::string &error) {
  bool       timed_out = false;
  const auto timeout   = iroc_common::DEFAULT_SERVICE_TIMEOUT;
  auto       response  = iroc_common::detail::callWithTimeout(sc, request, timeout, timed_out);
  if (!response) {
    error = iroc_common::detail::failureMessage(sc.getServiceName(), timed_out, timeout);
    return nullptr;
  }
  return *response;
}

}  // namespace


double IROCBridge::steadyNow() const {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

void IROCBridge::initializeMissionApi(mrs_lib::ParamLoader &param_loader) {
  // the drone this bridge runs on: node parameter robot_name (the launch file), else $UAV_NAME
  const char *env_name = std::getenv("UAV_NAME");
  robot_name_          = node_->declare_parameter<std::string>("robot_name", env_name ? env_name : "");
  param_loader.loadParam("iroc_bridge/plan_wait", plan_wait_s_, 30.0);
  // the mission managers' approval_timeout, so the UI can show a countdown (keep the two equal)
  param_loader.loadParam("iroc_bridge/approval_timeout", approval_timeout_s_, 30.0);
  param_loader.loadParam("iroc_bridge/query_timeout", query_timeout_s_, 3.0);
  if (robot_name_.empty()) {
    RCLCPP_ERROR(node_->get_logger(), "iroc_bridge/robot_name (or UAV_NAME) is required: the bridge runs on a drone");
  }

  const std::string mm = "/" + robot_name_ + "/mission_manager/";
  sc_submit_task_     = mrs_lib::ServiceClientHandler<mission_manager_msgs::srv::SubmitTask>(node_, mm + "submit_task", cbkgrp_sc_);
  sc_send_command_    = mrs_lib::ServiceClientHandler<mission_manager_msgs::srv::SendCommand>(node_, mm + "command", cbkgrp_sc_);
  sc_set_environment_ = mrs_lib::ServiceClientHandler<mission_manager_msgs::srv::SetEnvironment>(node_, mm + "set_environment", cbkgrp_sc_);
  sc_set_roster_      = mrs_lib::ServiceClientHandler<mission_manager_msgs::srv::SetRoster>(node_, mm + "set_roster", cbkgrp_sc_);

  rclcpp::SubscriptionOptions options;
  options.callback_group = cbkgrp_subs_;
  const auto latched     = rclcpp::QoS(1).reliable().transient_local();
  const auto latched_few = rclcpp::QoS(16).reliable().transient_local();
  sub_heartbeat_         = node_->create_subscription<HeartbeatMsg>(
      "/swarm/heartbeat", rclcpp::QoS(50).best_effort(), [this](const HeartbeatMsg &msg) { onHeartbeat(msg); }, options);
  sub_plan_ = node_->create_subscription<PlanMsg>("/swarm/plan", latched_few, [this](const PlanMsg &msg) { onPlan(msg); }, options);
  sub_task_ = node_->create_subscription<TaskMsg>("/swarm/task", latched_few, [this](const TaskMsg &msg) { onTask(msg); }, options);
  sub_environment_ = node_->create_subscription<EnvironmentMsg>(
      "/swarm/environment", latched_few, [this](const EnvironmentMsg &msg) { onEnvironment(msg); }, options);
  sub_roster_ = node_->create_subscription<RosterMsg>(
      "/swarm/roster", latched,
      [this](const RosterMsg &msg) {
        std::scoped_lock lock(mtx_mission_);
        if (!roster_ || seconds(msg.stamp) >= seconds(roster_->stamp)) {
          roster_ = msg;
        }
      },
      options);
  sub_safety_ = node_->create_subscription<mrs_msgs::msg::SafetyAreaManagerDiagnostics>(
      "/" + robot_name_ + "/safety_area_manager/diagnostics", rclcpp::SensorDataQoS(),
      [this](const mrs_msgs::msg::SafetyAreaManagerDiagnostics &msg) {
        std::scoped_lock lock(mtx_mission_);
        own_safety_ = msg;
      },
      options);
  // questions between the bridges: the UI may ask any drone about any other one
  pub_query_       = node_->create_publisher<QueryMsg>("/swarm/query", rclcpp::QoS(10).reliable());
  pub_query_reply_ = node_->create_publisher<QueryReplyMsg>("/swarm/query_reply", rclcpp::QoS(10).reliable());
  sub_query_ = node_->create_subscription<QueryMsg>("/swarm/query", rclcpp::QoS(10).reliable(), [this](const QueryMsg &msg) { onQuery(msg); }, options);
  sub_query_reply_ = node_->create_subscription<QueryReplyMsg>(
      "/swarm/query_reply", rclcpp::QoS(10).reliable(),
      [this](const QueryReplyMsg &msg) {
        {
          std::scoped_lock lock(mtx_replies_);
          replies_[msg.request_id] = msg;
        }
        cv_replies_.notify_all();
      },
      options);
  pub_gs_connected_ = node_->create_publisher<std_msgs::msg::Bool>(mm + "gs_connected", 10);

  // fleet, tasks and single drones
  CROW_ROUTE(http_srv_, "/fleet").methods(crow::HTTPMethod::Get)([this](const crow::request &) { return fleetCallback(); });
  CROW_ROUTE(http_srv_, "/fleet/roster").methods(crow::HTTPMethod::Post)([this](const crow::request &req) { return setRosterCallback(req); });
  CROW_ROUTE(http_srv_, "/fleet/abort").methods(crow::HTTPMethod::Post)([this](const crow::request &) { return fleetCommandCallback("abort"); });
  CROW_ROUTE(http_srv_, "/fleet/pause").methods(crow::HTTPMethod::Post)([this](const crow::request &) { return fleetCommandCallback("pause"); });
  CROW_ROUTE(http_srv_, "/fleet/resume").methods(crow::HTTPMethod::Post)([this](const crow::request &) { return fleetCommandCallback("resume"); });
  CROW_ROUTE(http_srv_, "/tasks").methods(crow::HTTPMethod::Get)([this](const crow::request &) {
    std::scoped_lock lock(mtx_mission_);
    json list = json::list();
    for (const auto &uuid : listedTasks()) {
      list[list.size()] = taskJson(uuid);
    }
    return json_response(200, list);
  });
  CROW_ROUTE(http_srv_, "/tasks/<string>").methods(crow::HTTPMethod::Get)([this](const crow::request &, const std::string &uuid) {
    std::scoped_lock lock(mtx_mission_);
    if (!tasks_.count(uuid)) {
      return message_response(404, "unknown task " + uuid);
    }
    return json_response(200, taskJson(uuid));
  });
  CROW_ROUTE(http_srv_, "/tasks/<string>").methods(crow::HTTPMethod::Put)([this](const crow::request &req, const std::string &uuid) {
    return replaceTaskCallback(req, uuid);
  });
  CROW_ROUTE(http_srv_, "/tasks/<string>/<string>")
      .methods(crow::HTTPMethod::Post)([this](const crow::request &req, const std::string &uuid, const std::string &type) {
        std::string requested_plan;
        if (const auto j = crow::json::load(req.body); j && j.has("plan_id")) {
          requested_plan = j["plan_id"].s();
        }
        return taskCommand(uuid, type, requested_plan);
      });
  CROW_ROUTE(http_srv_, "/robots/<string>/<string>")
      .methods(crow::HTTPMethod::Get)([this](const crow::request &, const std::string &robot, const std::string &what) {
        return robotInfoCallback(robot, what);
      });

  mrs_lib::TimerHandlerOptions timer_opts;
  timer_opts.node           = node_;
  timer_opts.autostart      = true;
  timer_opts.callback_group = cbkgrp_timers_;
  timer_status_ = std::make_shared<TimerType>(timer_opts, rclcpp::Rate(2.0, clock_), [this]() { timerStatus(); });
}

bool IROCBridge::inFleet(const std::string &name) const {
  return !roster_ || roster_->robots.empty() || std::find(roster_->robots.begin(), roster_->robots.end(), name) != roster_->robots.end();
}

void IROCBridge::onHeartbeat(const HeartbeatMsg &msg) {
  std::scoped_lock lock(mtx_mission_);
  peers_[msg.robot] = {msg, steadyNow()};
}

void IROCBridge::onPlan(const PlanMsg &msg) {
  std::scoped_lock lock(mtx_mission_);
  auto &task = tasks_[msg.task_uuid];
  task.updated = steadyNow();
  if (msg.amendment && !msg.approved && !msg.failed) {
    if (!task.proposal || msg.epoch >= task.proposal->epoch) {
      task.proposal = msg;
      task.sent     = false;
    }
    return;
  }
  const bool newer = !task.plan || msg.epoch > task.plan->epoch || (msg.epoch == task.plan->epoch && msg.approved) ||
                     (msg.epoch == task.plan->epoch && seconds(msg.stamp) > seconds(task.plan->stamp));
  if (newer) {
    task.plan = msg;
    if (task.proposal && task.proposal->epoch <= msg.epoch) {
      task.proposal.reset();
    }
    task.sent = false;
  }
  forgetOldTasks();
}

void IROCBridge::onTask(const TaskMsg &msg) {
  std::scoped_lock lock(mtx_mission_);
  auto &task   = tasks_[msg.uuid];
  task.task    = msg;
  task.updated = steadyNow();
  task.sent    = false;
  if (!msg.replaces.empty()) {
    if (const auto old = tasks_.find(msg.replaces); old != tasks_.end()) {
      old->second.replaced_by = msg.uuid;
      old->second.sent        = false;
    }
  }
  forgetOldTasks();
}

// Old tasks nobody works on any more: only the newest are kept (GET /tasks lists fewer still).
void IROCBridge::forgetOldTasks() {
  while (tasks_.size() > 16) {
    auto oldest = tasks_.end();
    for (auto it = tasks_.begin(); it != tasks_.end(); ++it) {
      if (!heldByAnyDrone(it->first) && (oldest == tasks_.end() || it->second.updated < oldest->second.updated)) {
        oldest = it;
      }
    }
    if (oldest == tasks_.end()) {
      return;
    }
    tasks_.erase(oldest);
  }
}

bool IROCBridge::heldByAnyDrone(const std::string &uuid) {
  return std::any_of(peers_.begin(), peers_.end(), [&](const auto &p) { return p.second.msg.task_uuid == uuid; });
}

// Every task a drone holds (prepared or flying), then the newest ended ones. A replaced task nobody holds any more
// is not listed: its replacement is.
std::vector<std::string> IROCBridge::listedTasks() {
  constexpr std::size_t ended_kept = 3;
  std::vector<std::string>                   active;
  std::vector<std::pair<double, std::string>> ended;
  for (const auto &[uuid, task] : tasks_) {
    if (heldByAnyDrone(uuid)) {
      active.push_back(uuid);
    } else if (task.replaced_by.empty() && (task.plan || task.task)) {
      ended.emplace_back(task.updated, uuid);
    }
  }
  std::sort(ended.begin(), ended.end(), std::greater<>());
  for (std::size_t i = 0; i < ended.size() && i < ended_kept; i++) {
    active.push_back(ended[i].second);
  }
  return active;
}

// Same rules as the mission manager: for this drone or the whole fleet, newest wins, parts not given stay.
void IROCBridge::onEnvironment(const EnvironmentMsg &msg) {
  std::scoped_lock lock(mtx_mission_);
  if (!msg.robots.empty() && std::find(msg.robots.begin(), msg.robots.end(), robot_name_) == msg.robots.end()) {
    return;
  }
  if (environment_ && (environment_->id == msg.id || seconds(msg.stamp) < seconds(environment_->stamp))) {
    return;
  }
  auto env = msg;
  if (environment_) {
    if (!env.has_origin && environment_->has_origin) {
      env.has_origin = true;
      env.origin     = environment_->origin;
    }
    if (!env.has_border && environment_->has_border) {
      env.has_border = true;
      env.border     = environment_->border;
      env.height_id  = environment_->height_id;
    }
    if (!env.has_obstacles && environment_->has_obstacles) {
      env.has_obstacles = true;
      env.obstacles     = environment_->obstacles;
    }
  }
  environment_ = env;
}

// --------------------------------------------------------------
// |                      status to the UI                      |
// --------------------------------------------------------------

json IROCBridge::statusJson(const HeartbeatMsg &m, double age) {
  return json({{"robot_name", m.robot},
               {"age_s", age},
               {"phase", phase_name(m.phase)},
               {"phase_reason", m.phase_reason},
               {"flight_state", flight_name(m.flight_state)},
               {"leader", m.leader},
               {"left", m.left},
               {"task_uuid", m.task_uuid},
               {"plan_id", m.plan_id},
               {"pending_plan_id", m.pending_plan_id},
               {"step",
                {{"id", m.step_id},
                 {"kind", step_kind_name(m.step_kind)},
                 {"name", m.step_name},
                 {"progress", m.step_progress},
                 {"waypoint_index", m.waypoint_index},
                 {"waypoint_count", m.waypoint_count}}},
               {"waiting_at", m.waiting_at},
               {"steps_done", json::list(m.steps_done.begin(), m.steps_done.end())},
               {"peers_lost", json::list(m.peers_lost.begin(), m.peers_lost.end())},
               {"battery", m.battery},
               {"position", {{"lat", m.lat}, {"lon", m.lon}, {"z", m.z}, {"heading", m.heading}, {"speed", m.speed}}},
               {"environment_id", m.environment_id},
               {"safety_hash", m.safety_hash},
               {"roster_id", m.roster_id},
               {"formation_available", m.formation_available},
               {"formation_shapes", json::list(m.formation_shapes.begin(), m.formation_shapes.end())},
               {"last_command", {{"id", m.last_command_id}, {"ok", m.last_command_ok}, {"message", m.last_command_message}}}});
}

json IROCBridge::planToJson(const PlanMsg &plan, bool proposal) {
  json robots = json::list();
  for (std::size_t i = 0; i < plan.drones.size(); i++) {
    const auto &d     = plan.drones[i];
    json        steps = json::list();
    for (std::size_t k = 0; k < d.steps.size(); k++) {
      const auto &s    = d.steps[k];
      json        path = json::list();
      for (std::size_t p = 0; p < s.path.size(); p++) {
        path[p] = waypoint_json(s.path[p]);
      }
      json step = {{"id", s.id}, {"kind", step_kind_name(s.kind)}, {"name", s.name}, {"path", std::move(path)}};
      if (s.kind == mission_manager_msgs::msg::MissionStep::KIND_PATH && s.sweep_end > s.sweep_begin) {
        step["sweep_begin"] = s.sweep_begin;
        step["sweep_end"]   = s.sweep_end;
      }
      if (s.kind == mission_manager_msgs::msg::MissionStep::KIND_FORMATION_LEG) {
        step["goal"] = waypoint_json(s.goal);
      }
      steps[k] = std::move(step);
    }
    robots[i] = json({{"robot", d.robot}, {"estimated_duration", d.estimated_duration}, {"steps", std::move(steps)}});
  }
  json j = {{"task_uuid", plan.task_uuid},
            {"plan_id", plan_id(plan)},
            {"epoch", plan.epoch},
            {"leader", plan.leader},
            {"members", json::list(plan.members.begin(), plan.members.end())},
            {"missing", json::list(plan.missing.begin(), plan.missing.end())},
            {"end_action", plan.end_action},
            {"amendment", plan.amendment},
            {"failed", plan.failed},
            {"message", plan.message},
            {"robots", std::move(robots)}};
  if (plan.amendment) {
    j["approval"] = json({{"plan_id", plan_id(plan)},
                          {"state", proposal ? "waiting" : (plan.approval_note.find("rejected") != std::string::npos ? "rejected" : "approved")},
                          {"note", plan.approval_note},
                          {"proposed_at", seconds(plan.proposed_at)},
                          {"timeout_s", approval_timeout_s_}});
  } else {
    j["approval"] = nullptr;
  }
  return j;
}

std::string IROCBridge::taskState(const PlanMsg &plan) {
  if (plan.failed) {
    return "failed";
  }
  int executing = 0, paused = 0, hold = 0, ready = 0, preparing = 0, aborted = 0, holding_task = 0;
  for (const auto &name : plan.members) {
    const auto it = peers_.find(name);
    if (it == peers_.end()) {
      continue;
    }
    const auto &m = it->second.msg;
    if (m.task_uuid != plan.task_uuid) {
      continue;
    }
    holding_task++;
    switch (m.phase) {
      case HB::PHASE_EXECUTING:
      case HB::PHASE_TAKEOFF:
        executing++;
        break;
      case HB::PHASE_PAUSED:
        paused++;
        break;
      case HB::PHASE_HOLD:
        hold++;
        break;
      case HB::PHASE_READY:
        ready++;
        break;
      case HB::PHASE_PREPARING:
        preparing++;
        break;
      case HB::PHASE_ABORTED:
        aborted++;
        break;
      default:
        break;
    }
  }
  if (hold > 0) {
    return "hold";
  }
  if (executing > 0) {
    return "executing";
  }
  if (paused > 0) {
    return "paused";
  }
  if (ready > 0) {
    return "planned";
  }
  if (preparing > 0) {
    return "planning";
  }
  if (aborted > 0) {
    return "aborted";
  }
  // holders in no mission phase yet have only just received it
  return holding_task > 0 ? "planning" : "finished";
}

void IROCBridge::trackEndings(double now) {
  for (auto &[uuid, task] : tasks_) {
    if (!task.plan) {
      continue;
    }
    const auto state = taskState(*task.plan);
    if (state != "finished" && state != "failed") {
      task.last_live = state;
      task.ended_at  = 0.0;
      task.ended_as.clear();
      continue;
    }
    if (task.ended_at > 0.0) {
      continue;
    }
    if (state == "failed") {
      task.ended_as = "failed";
      task.ended_at = now;
    } else if (task.last_live.empty()) {
      task.ended_as = "finished";  // ended before this bridge saw it (e.g. replayed after a restart): not reported
      task.ended_at = now - legacy_hold_s_ - 1.0;
    } else {
      // an ABORT drops the task as the drones switch to ABORTED: look at them now
      bool aborted = task.last_live == "aborted";
      for (const auto &name : task.plan->members) {
        if (const auto it = peers_.find(name); it != peers_.end() && it->second.msg.phase == HB::PHASE_ABORTED) {
          aborted = true;
        }
      }
      task.ended_as = aborted ? "aborted"
                      : (task.last_live == "planned" || task.last_live == "planning") ? "cancelled"
                                                                                      : "finished";
      task.ended_at = now;
    }
  }
}

std::string IROCBridge::legacyState(const std::string &uuid, double now) {
  const auto it = tasks_.find(uuid);
  if (uuid.empty() || it == tasks_.end() || !it->second.plan) {
    return "none";
  }
  const auto &task = it->second;
  if (task.ended_at == 0.0) {
    return taskState(*task.plan);
  }
  return now - task.ended_at <= legacy_hold_s_ ? task.ended_as : "none";
}

std::string IROCBridge::currentTask() {
  const auto own = peers_.find(robot_name_);
  if (own != peers_.end() && !own->second.msg.task_uuid.empty() && tasks_.count(own->second.msg.task_uuid)) {
    return own->second.msg.task_uuid;
  }
  std::string newest;
  double      newest_at = -1.0;
  for (const auto &[uuid, task] : tasks_) {
    if (task.plan && task.replaced_by.empty() && task.updated > newest_at) {
      newest    = uuid;
      newest_at = task.updated;
    }
  }
  return newest;
}

json IROCBridge::taskJson(const std::string &uuid) {
  const auto it = tasks_.find(uuid);
  if (it == tasks_.end()) {
    return json({{"task_uuid", uuid}, {"state", "none"}});
  }
  const auto &task = it->second;
  json        j;
  if (task.plan) {
    j          = planToJson(task.proposal ? *task.proposal : *task.plan, task.proposal.has_value());
    j["state"] = taskState(*task.plan);
    j["type"]  = task.plan->drones.empty() || task.plan->drones[0].steps.size() <= 1 ? "WaypointPlanner" : "CoveragePlanner";
    if (task.proposal) {
      j["current_plan_id"] = plan_id(*task.plan);
    }
  } else {
    j = json({{"task_uuid", uuid}, {"state", "planning"}});
  }
  // replaced before its START and nobody holds it any more
  if (!task.replaced_by.empty() && !heldByAnyDrone(uuid)) {
    j["state"] = "replaced";
  }
  j["replaced_by"] = task.replaced_by;
  if (task.task) {
    j["type"]     = task.task->type == TaskMsg::TYPE_WAYPOINT ? "WaypointPlanner" : "CoveragePlanner";
    j["name"]     = task.task->name;
    j["version"]  = task.task->version;
    j["replaces"] = task.task->replaces;
    j["task"]     = taskToJson(*task.task);
  } else {
    j["task"] = nullptr;
  }
  return j;
}

json IROCBridge::taskToJson(const TaskMsg &t) {
  json details;
  if (t.type == TaskMsg::TYPE_WAYPOINT) {
    json robots = json::list();
    for (std::size_t i = 0; i < t.paths.size(); i++) {
      json points = json::list();
      for (std::size_t k = 0; k < t.paths[i].points.size(); k++) {
        const auto &w = t.paths[i].points[k];
        points[k]     = json({{"x", w.lat}, {"y", w.lon}, {"z", w.z}, {"heading", w.heading}});
      }
      robots[i] = json({{"name", t.paths[i].robot}, {"points", std::move(points)}, {"terminal_action", t.end_action}});
    }
    details["robots"] = std::move(robots);
  } else {
    static const char *shapes[] = {"wedge", "line", "column", "echelon", "grid"};
    details["robots"]           = json::list(t.robots.begin(), t.robots.end());
    json areas                  = json::list();
    for (std::size_t i = 0; i < t.search_areas.size(); i++) {
      areas[i] = zone_points_json(t.search_areas[i]);
    }
    details["search_areas"] = std::move(areas);
    json zones              = json::list();
    for (std::size_t i = 0; i < t.no_fly_zones.size(); i++) {
      zones[i] = json({{"points", zone_points_json(t.no_fly_zones[i])}, {"max_height", t.no_fly_zones[i].max_height}});
    }
    details["no_fly_zones"]      = std::move(zones);
    details["height"]            = t.sweep_height;
    details["transit_height"]    = t.transit_height;
    details["sweeping_step"]     = t.sweeping_step;
    details["max_altitude"]      = t.max_altitude;
    details["formation"]         = t.use_formation;
    details["terminal_action"]   = t.end_action;
    details["formation_shape"]   = t.formation_shape < 5 ? shapes[t.formation_shape] : "wedge";
    details["formation_spacing"] = t.formation_spacing;
    if (t.has_home) {
      details["home"] = json({{"x", t.home.lat}, {"y", t.home.lon}});
    }
    if (t.has_formation_start) {
      details["formation_start"] = json({{"x", t.formation_start.lat}, {"y", t.formation_start.lon}});
    }
  }
  return json({{"type", t.type == TaskMsg::TYPE_WAYPOINT ? "WaypointPlanner" : "CoveragePlanner"},
               {"uuid", t.uuid},
               {"name", t.name},
               {"version", t.version},
               {"replaces", t.replaces},
               {"details", std::move(details)}});
}

void IROCBridge::timerStatus() {
  const bool ui_connected = active_telemetry_connection_ != nullptr;
  std_msgs::msg::Bool gs;
  gs.data = ui_connected;
  pub_gs_connected_->publish(gs);

  std::vector<std::pair<std::string, json>> messages;
  json feedback;
  {
    std::scoped_lock lock(mtx_mission_);
    const double now = steadyNow();
    const auto   current = currentTask();
    const PlanMsg *current_plan = current.empty() ? nullptr : (tasks_[current].plan ? &*tasks_[current].plan : nullptr);
    json robots = json::list();
    double progress_sum = 0.0;
    int    progress_n   = 0;
    for (const auto &[name, peer] : peers_) {
      const auto &m   = peer.msg;
      const double age = now - peer.received;
      auto status = statusJson(m, age);
      status["in_fleet"] = inFleet(name);
      // "self": this bridge's own drone, first hand; "relayed": heard from another drone's heartbeat. A UI connected
      // to several bridges keeps, per drone, what that drone's own bridge sends and uses relayed data for the rest.
      status["source"] = name == robot_name_ ? "self" : "relayed";
      messages.emplace_back("MissionStatus", std::move(status));
      if (name != robot_name_ && age < 2.0) {
        // the other drones' telemetry, condensed from their heartbeats (full detail: GET /robots/<name>/state)
        messages.emplace_back("GeneralRobotInfo", json({{"robot_name", name}, {"source", "relayed"},
                                 {"robot_type", 0},
                                 {"battery_state", {{"voltage", 0.0}, {"percentage", m.battery < 0 ? 0.0 : m.battery}, {"wh_drained", 0.0}}},
                                 {"ready_to_start", m.ready_to_start},
                                 {"problems_preventing_start", json::list(m.problems.begin(), m.problems.end())},
                                 {"errors", json::list()}}));
        messages.emplace_back("StateEstimationInfo", json({{"robot_name", name}, {"source", "relayed"},
                                 {"global_pose", {{"latitude", m.lat}, {"longitude", m.lon}, {"altitude", m.z}, {"heading", m.heading}}},
                                 {"local_pose", {{"x", 0.0}, {"y", 0.0}, {"z", m.z}, {"heading", m.heading}}},
                                 {"velocity", {{"linear", {{"x", m.speed}, {"y", 0.0}, {"z", 0.0}}}, {"angular", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}}}}},
                                 {"acceleration", {{"linear", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}}}, {"angular", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}}}}},
                                 {"estimation_frame", ""},
                                 {"current_estimator", ""},
                                 {"running_estimators", json::list()},
                                 {"switchable_estimators", json::list()}}));
        messages.emplace_back("UavInfo", json({{"robot_name", name}, {"source", "relayed"},
                                 {"armed", m.armed},
                                 {"offboard", offboard(m.mrs_state)},
                                 {"flight_state", flight_name(m.flight_state)},
                                 {"flight_duration", 0.0},
                                 {"mass_nominal", nullptr}}));
      }
      if (current_plan && m.task_uuid == current_plan->task_uuid) {
        const double p = m.step_progress;
        robots[robots.size()] = json({{"robot", name},
                                      {"message", std::string(phase_name(m.phase)) + (m.step_name.empty() ? "" : ": " + m.step_name)},
                                      {"mission_progress", p},
                                      {"current_goal", m.waypoint_index},
                                      {"distance_to_goal", 0.0},
                                      {"goal_estimated_arrival_time", 0.0},
                                      {"goal_progress", p},
                                      {"distance_to_finish", 0.0},
                                      {"finish_estimated_arrival_time", 0.0}});
        progress_sum += p;
        progress_n++;
      }
    }
    // every task whose plan changed
    for (auto &[uuid, task] : tasks_) {
      if (!task.sent && task.plan) {
        messages.emplace_back("Plan", taskJson(uuid));
        task.sent = true;
      }
    }
    static const std::map<std::string, std::string> legacy = {{"executing", "mission_executing"}, {"paused", "mission_paused"},
                                                               {"hold", "mission_paused"},        {"finished", "mission_completed"},
                                                               {"aborted", "mission_aborted"},    {"failed", "mission_error"},
                                                               {"cancelled", "mission_stopped"},  {"planned", "mission_uploaded"},
                                                               {"planning", "mission_uploaded"},  {"none", "Not started"}};
    trackEndings(now);
    const std::string state = legacyState(current, now);
    feedback = json({{"progress", progress_n ? progress_sum / progress_n : 0.0},
                     {"mission_state", legacy.count(state) ? legacy.at(state) : state},
                     {"message", state},
                     {"task_uuid", state == "none" ? std::string() : current},
                     {"robots", std::move(robots)}});
    legacy_feedback_ = json(feedback);
  }
  for (auto &[type, m] : messages) {
    sendTelemetryJsonMessage(type, m);
  }
  sendFeedbackJsonMessage(feedback);
}

// --------------------------------------------------------------
// |                  single drones, on request                 |
// --------------------------------------------------------------

std::string IROCBridge::ownStateJson() {
  std::scoped_lock lock(mtx_mission_);
  json j = {{"robot", robot_name_}, {"stamp", node_->get_clock()->now().seconds()}};
  if (own_safety_) {
    const auto &s     = *own_safety_;
    auto        prism = [](const mrs_msgs::msg::Prism &p) {
      json points = json::list();
      for (std::size_t i = 0; i < p.points.size(); i++) {
        points[i] = json({{"x", p.points[i].x}, {"y", p.points[i].y}});
      }
      return json({{"points", std::move(points)},
                   {"min_z", p.min_z},
                   {"max_z", p.max_z},
                   {"horizontal_frame", p.horizontal_frame},
                   {"vertical_frame", p.vertical_frame}});
    };
    json obstacles = json::list();
    for (std::size_t i = 0; i < s.obstacles.size(); i++) {
      obstacles[i] = prism(s.obstacles[i]);
    }
    j["safety_area"] = json({{"enabled", s.safety_area_enabled},
                             {"world_origin", {{"x", s.world_origin.x}, {"y", s.world_origin.y}}},
                             {"border", prism(s.border)},
                             {"obstacles", std::move(obstacles)}});
  } else {
    j["safety_area"] = nullptr;
  }
  if (const auto it = peers_.find(robot_name_); it != peers_.end()) {
    j["mission"] = statusJson(it->second.msg, steadyNow() - it->second.received);
  } else {
    j["mission"] = nullptr;
  }
  json telemetry = json::object();
  for (const auto &[type, text] : own_telemetry_) {
    telemetry[type] = json(crow::json::load(text));
  }
  j["telemetry"] = std::move(telemetry);
  return j.dump();
}

void IROCBridge::onQuery(const QueryMsg &msg) {
  if (msg.target != robot_name_) {
    return;
  }
  QueryReplyMsg reply;
  reply.request_id = msg.request_id;
  reply.robot      = robot_name_;
  reply.stamp      = node_->get_clock()->now();
  if (msg.what == "state") {
    reply.success = true;
    reply.message = "ok";
    reply.json    = ownStateJson();
  } else {
    reply.message = "unknown question " + msg.what + " (state)";
  }
  pub_query_reply_->publish(reply);
}

crow::response IROCBridge::robotInfoCallback(const std::string &robot, const std::string &what) {
  if (what != "state") {
    return message_response(404, "unknown " + what + " (GET /robots/<name>/state)");
  }
  if (robot == robot_name_) {
    crow::response res(200, ownStateJson());
    res.set_header("Content-Type", "application/json");
    return res;
  }
  // another drone: its own bridge answers, from its own MRS
  static std::atomic<std::uint64_t> counter{0};
  QueryMsg q;
  q.request_id = robot_name_ + "/" + std::to_string(static_cast<std::int64_t>(steadyNow() * 1000.0)) + "/" + std::to_string(++counter);
  q.from_robot = robot_name_;
  q.target     = robot;
  q.what       = what;
  pub_query_->publish(q);
  std::unique_lock lock(mtx_replies_);
  const bool answered = cv_replies_.wait_for(lock, std::chrono::duration<double>(query_timeout_s_),
                                             [&]() { return replies_.count(q.request_id) > 0; });
  if (!answered) {
    return message_response(504, "no answer from " + robot + " within " + std::to_string(query_timeout_s_) + " s");
  }
  const auto reply = replies_[q.request_id];
  replies_.erase(q.request_id);
  if (!reply.success) {
    return message_response(400, reply.message);
  }
  crow::response res(200, reply.json);
  res.set_header("Content-Type", "application/json");
  return res;
}

crow::response IROCBridge::fleetCallback() {
  std::scoped_lock lock(mtx_mission_);
  const double now    = steadyNow();
  json         robots = json::list();
  for (const auto &[name, peer] : peers_) {
    const auto &m = peer.msg;
    robots[robots.size()] = json({{"name", name},
                                  {"in_fleet", inFleet(name)},
                                  {"age_s", now - peer.received},
                                  {"phase", phase_name(m.phase)},
                                  {"task_uuid", m.task_uuid},
                                  {"leader", m.leader},
                                  {"environment_id", m.environment_id},
                                  {"safety_hash", m.safety_hash},
                                  {"roster_id", m.roster_id},
                                  {"formation_available", m.formation_available}});
  }
  json tasks = json::list();
  for (const auto &[uuid, task] : tasks_) {
    tasks[tasks.size()] = json({{"task_uuid", uuid}, {"state", task.plan ? taskState(*task.plan) : "planning"}});
  }
  json roster = json({{"id", roster_ ? roster_->id : ""},
                      {"robots", roster_ ? json::list(roster_->robots.begin(), roster_->robots.end()) : json::list()}});
  return json_response(200, json({{"robot_name", robot_name_}, {"roster", std::move(roster)}, {"robots", std::move(robots)}, {"tasks", std::move(tasks)}}));
}

crow::response IROCBridge::setRosterCallback(const crow::request &req) {
  const auto j = crow::json::load(req.body);
  if (!j || !j.has("robots")) {
    return message_response(400, "expected {\"robots\": [names]} ([] = every drone heard)");
  }
  auto request = std::make_shared<mission_manager_msgs::srv::SetRoster::Request>();
  for (const auto &r : j["robots"].lo()) {
    request->robots.push_back(r.s());
  }
  std::string error;
  const auto  response = call(sc_set_roster_, request, error);
  if (!response) {
    return message_response(503, "mission manager of " + robot_name_ + ": " + error);
  }
  return message_response(response->accepted ? 202 : 409, response->message);
}

// --------------------------------------------------------------
// |                     calls to the mission manager           |
// --------------------------------------------------------------

crow::response IROCBridge::sendCommand(std::uint8_t type, const std::string &target, const std::string &plan_id_value,
                                       const std::string &task_uuid, bool fleet) {
  auto request                = std::make_shared<mission_manager_msgs::srv::SendCommand::Request>();
  request->fleet              = fleet;
  request->command.type       = type;
  request->command.target     = target;
  request->command.plan_id    = plan_id_value;
  request->command.task_uuid  = task_uuid;
  request->command.issued_by  = "gs";
  std::string error;
  const auto  response        = call(sc_send_command_, request, error);
  if (!response) {
    return message_response(503, "mission manager of " + robot_name_ + ": " + error);
  }
  if (!response->accepted) {
    return message_response(409, response->message);
  }
  return json_response(202, json({{"command_id", response->command_id}, {"message", response->message}}));
}

crow::response IROCBridge::taskCommand(const std::string &uuid, const std::string &type, const std::string &requested_plan) {
  std::string current, pending;
  {
    std::scoped_lock lock(mtx_mission_);
    const auto it = tasks_.find(uuid);
    if (it == tasks_.end()) {
      return message_response(404, "unknown task " + uuid);
    }
    if (it->second.plan) {
      current = plan_id(*it->second.plan);
    }
    if (it->second.proposal) {
      pending = plan_id(*it->second.proposal);
    }
    if (!it->second.replaced_by.empty() && (type == "start" || type == "approve" || type == "reject")) {
      return message_response(409, "task " + uuid + " was replaced by " + it->second.replaced_by);
    }
  }
  if (type == "start") {
    return sendCommand(CommandMsg::START, "", requested_plan.empty() ? current : requested_plan, uuid);
  }
  if (type == "pause") {
    return sendCommand(CommandMsg::PAUSE, "", "", uuid);
  }
  if (type == "resume") {
    return sendCommand(CommandMsg::RESUME, "", "", uuid);
  }
  if (type == "abort" || type == "stop") {
    return sendCommand(CommandMsg::ABORT, "", "", uuid);
  }
  if (type == "cancel") {
    return sendCommand(CommandMsg::CANCEL, "", "", uuid);
  }
  if (type == "approve" || type == "reject") {
    const auto id = requested_plan.empty() ? pending : requested_plan;
    if (id.empty()) {
      return message_response(409, "no amendment waiting for approval");
    }
    return sendCommand(type == "approve" ? CommandMsg::APPROVE : CommandMsg::REJECT, "", id, uuid);
  }
  return message_response(400, "unknown task command " + type + " (start, pause, resume, abort, cancel, approve, reject)");
}

crow::response IROCBridge::fleetCommandCallback(const std::string &type) {
  static const std::map<std::string, std::uint8_t> commands = {
      {"abort", CommandMsg::ABORT}, {"pause", CommandMsg::PAUSE}, {"resume", CommandMsg::RESUME}};
  return sendCommand(commands.at(type), "", "", "", true);
}

// For body.robots (empty = the whole fleet).
crow::response IROCBridge::setEnvironment(EnvironmentMsg env, const crow::json::rvalue &body) {
  if (body.has("robots")) {
    for (const auto &r : body["robots"].lo()) {
      env.robots.push_back(r.s());
    }
  }
  auto request         = std::make_shared<mission_manager_msgs::srv::SetEnvironment::Request>();
  request->environment = std::move(env);
  std::string error;
  const auto  response = call(sc_set_environment_, request, error);
  if (!response) {
    return message_response(503, "mission manager of " + robot_name_ + ": " + error);
  }
  return message_response(response->accepted ? 202 : 409, response->message);
}

// --------------------------------------------------------------
// |                     safety area / origin                   |
// --------------------------------------------------------------

crow::response IROCBridge::setOriginCallback(const crow::request &request) {
  const auto j = crow::json::load(request.body);
  if (!j || !j.has("x") || !j.has("y")) {
    return message_response(400, "expected {\"x\": latitude, \"y\": longitude}");
  }
  EnvironmentMsg env;
  env.has_origin = true;
  env.origin     = geo_point(j);
  return setEnvironment(env, j);
}

crow::response IROCBridge::getOriginCallback([[maybe_unused]] const crow::request &req) {
  std::scoped_lock lock(mtx_mission_);
  if (!environment_ || !environment_->has_origin) {
    return message_response(404, "no world origin set through the mission managers");
  }
  json      pending = json::list();
  const auto &id    = environment_->id;
  for (const auto &[name, peer] : peers_) {
    const bool meant = environment_->robots.empty() ? inFleet(name)
                                                    : std::find(environment_->robots.begin(), environment_->robots.end(), name) != environment_->robots.end();
    if (meant && peer.msg.environment_id != id) {
      pending[pending.size()] = name;
    }
  }
  return json_response(200, json({{"x", environment_->origin.lat},
                                  {"y", environment_->origin.lon},
                                  {"agreed", pending.size() == 0},
                                  {"pending", std::move(pending)},
                                  {"message", "ok"}}));
}

crow::response IROCBridge::setSafetyBorderCallback(const crow::request &request) {
  const auto j = crow::json::load(request.body);
  if (!j || !j.has("points")) {
    return message_response(400, "expected {\"points\": [{\"x\", \"y\"}], \"height_id\", \"min_z\", \"max_z\"}");
  }
  EnvironmentMsg env;
  env.has_border = true;
  for (const auto &p : j["points"].lo()) {
    env.border.polygon.push_back(geo_point(p));
  }
  if (env.border.polygon.size() < 3) {
    return message_response(400, "a border needs at least 3 points");
  }
  env.border.min_height = number_or(j, "min_z", 0.0);
  env.border.max_height = number_or(j, "max_z", 100.0);
  env.height_id         = static_cast<std::uint8_t>(number_or(j, "height_id", 0.0));
  return setEnvironment(env, j);
}

crow::response IROCBridge::getSafetyBorderCallback([[maybe_unused]] const crow::request &req) {
  std::scoped_lock lock(mtx_mission_);
  if (!environment_ || !environment_->has_border) {
    return message_response(404, "no safety border set through the mission managers");
  }
  json      pending = json::list();
  for (const auto &[name, peer] : peers_) {
    const bool meant = environment_->robots.empty() ? inFleet(name)
                                                    : std::find(environment_->robots.begin(), environment_->robots.end(), name) != environment_->robots.end();
    if (meant && peer.msg.environment_id != environment_->id) {
      pending[pending.size()] = name;
    }
  }
  return json_response(200, json({{"points", zone_points_json(environment_->border)},
                                  {"min_z", environment_->border.min_height},
                                  {"max_z", environment_->border.max_height},
                                  {"frame_id", 1},
                                  {"height_id", environment_->height_id},
                                  {"agreed", pending.size() == 0},
                                  {"pending", std::move(pending)},
                                  {"message", "ok"}}));
}

crow::response IROCBridge::setObstacleCallback(const crow::request &request) {
  const auto j = crow::json::load(request.body);
  if (!j || !j.has("obstacles")) {
    return message_response(400, "expected {\"obstacles\": [{\"points\", \"height_id\", \"min_z\", \"max_z\"}]}");
  }
  EnvironmentMsg env;
  env.has_obstacles = true;
  for (const auto &o : j["obstacles"].lo()) {
    mission_manager_msgs::msg::Zone zone;
    for (const auto &p : o["points"].lo()) {
      zone.polygon.push_back(geo_point(p));
    }
    zone.min_height = number_or(o, "min_z", 0.0);
    zone.max_height = number_or(o, "max_z", 100.0);
    env.height_id   = static_cast<std::uint8_t>(number_or(o, "height_id", 0.0));
    env.obstacles.push_back(zone);
  }
  return setEnvironment(env, j);
}

crow::response IROCBridge::getObstaclesCallback([[maybe_unused]] const crow::request &req) {
  std::scoped_lock lock(mtx_mission_);
  json obstacles = json::list();
  if (environment_ && environment_->has_obstacles) {
    for (std::size_t i = 0; i < environment_->obstacles.size(); i++) {
      const auto &o = environment_->obstacles[i];
      obstacles[i]  = json({{"points", zone_points_json(o)}, {"min_z", o.min_height}, {"max_z", o.max_height}, {"height_id", environment_->height_id}});
    }
  }
  return json_response(200, json({{"obstacles", std::move(obstacles)}, {"message", "ok"}}));
}

// --------------------------------------------------------------
// |                          missions                          |
// --------------------------------------------------------------

// Drones a mission without "robots" goes to: in the roster, heard, holding no task, and on the ground ready to start
// or in the air without a mission. `left_out` names the others with the reason. Needs mtx_mission_.
std::vector<std::string> IROCBridge::availableDrones(std::string &left_out, const std::string &free_task) {
  std::vector<std::string> names;
  const double now = steadyNow();
  for (const auto &[name, peer] : peers_) {
    const auto &m = peer.msg;
    std::string why;
    if (!inFleet(name)) {
      continue;  // not in the fleet at all: not worth mentioning
    }
    if (now - peer.received > 2.0) {
      why = "not heard";
    } else if (!m.task_uuid.empty() && m.task_uuid != free_task) {
      why = "busy with a task";
    } else if (m.task_uuid == free_task && !free_task.empty()) {
      // holds the task being replaced (PREPARING / READY): free for its replacement
    } else if (m.phase == HB::PHASE_GROUNDED) {
      if (!m.ready_to_start) {
        why = "not ready";
      }
    } else if (m.phase != HB::PHASE_STANDBY && m.phase != HB::PHASE_ABORTED) {
      why = phase_name(m.phase);
    }
    if (why.empty()) {
      names.push_back(name);
    } else {
      left_out += (left_out.empty() ? "" : ", ") + name + " " + why;
    }
  }
  return names;
}

crow::response IROCBridge::uploadMissionCallback(const crow::request &request) {
  const auto j = crow::json::load(request.body);
  if (!j || !j.has("type") || !j.has("details")) {
    return message_response(400, "expected {\"type\", \"uuid\", \"details\"}");
  }
  TaskMsg     task;
  std::string note;
  if (auto error = parseTask(j, task, note)) {
    return std::move(*error);
  }
  task.version = 1;
  // start as soon as the plan is ready (docs/ui_requirements_backend.md BB7); off unless asked
  return submitTask(task, j.has("start") && j["start"].t() == crow::json::type::True, note);
}

crow::response IROCBridge::replaceTaskCallback(const crow::request &request, const std::string &uuid) {
  const auto j = crow::json::load(request.body);
  if (!j || !j.has("type") || !j.has("details")) {
    return message_response(400, "expected {\"type\", \"uuid\", \"details\"}");
  }
  std::optional<TaskMsg> old;
  {
    std::scoped_lock lock(mtx_mission_);
    const auto       it = tasks_.find(uuid);
    if (it == tasks_.end()) {
      return message_response(404, "unknown task " + uuid);
    }
    if (!it->second.replaced_by.empty()) {
      return message_response(409, "task " + uuid + " was already replaced by " + it->second.replaced_by);
    }
    old = it->second.task;
  }
  TaskMsg     task;
  std::string note;
  if (auto error = parseTask(j, task, note, uuid)) {
    return std::move(*error);
  }
  if (task.uuid == uuid) {
    return message_response(400, "the replacement needs a new uuid");
  }
  if (task.name.empty() && old) {
    task.name = old->name;
  }
  task.version  = (old ? old->version : 1) + 1;
  task.replaces = uuid;
  // the mission managers check that no drone has started the old one
  return submitTask(task, false, note);
}

std::optional<crow::response> IROCBridge::parseTask(const crow::json::rvalue &j, TaskMsg &task, std::string &auto_selected_note,
                                                    const std::string &replaced) {
  using Task          = TaskMsg;
  const auto  type    = std::string(j["type"].s());
  const auto &details = j["details"];
  if (j.has("uuid") && j["uuid"].t() == crow::json::type::String && !std::string(j["uuid"].s()).empty()) {
    task.uuid = j["uuid"].s();
  } else {
    std::mt19937_64 rng(std::random_device{}());
    task.uuid = "task-" + std::to_string(rng() % 100000000);
  }
  if (j.has("name") && j["name"].t() == crow::json::type::String) {
    task.name = j["name"].s();
  }
  task.issued_by = "gs via " + robot_name_;

  try {
    if (type == "WaypointPlanner") {
      task.type = Task::TYPE_WAYPOINT;
      bool first = true;
      for (const auto &r : details["robots"].lo()) {
        if (number_or(r, "height_id", 0.0) != 0.0) {
          return message_response(400, "only height_id 0 (above the takeoff point) is supported");
        }
        mission_manager_msgs::msg::RobotPath path;
        path.robot = r["name"].s();
        for (const auto &p : r["points"].lo()) {
          mission_manager_msgs::msg::Waypoint w;
          w.lat     = p["x"].d();
          w.lon     = p["y"].d();
          w.z       = p["z"].d();
          w.heading = number_or(p, "heading", 0.0);
          path.points.push_back(w);
        }
        if (first) {
          task.end_action = static_cast<std::uint8_t>(number_or(r, "terminal_action", 0.0));
          first           = false;
        }
        task.robots.push_back(path.robot);
        task.paths.push_back(path);
      }
    } else if (type == "CoveragePlanner") {
      task.type = Task::TYPE_COVERAGE;
      if (details.has("robots")) {
        for (const auto &r : details["robots"].lo()) {
          task.robots.push_back(r.s());
        }
      }
      // no robots: every available drone of the fleet (docs/ui_requirements_backend.md BR2)
      if (task.robots.empty()) {
        std::string left_out;
        {
          std::scoped_lock lock(mtx_mission_);
          task.robots = availableDrones(left_out, replaced);
        }
        if (task.robots.empty()) {
          return message_response(409, "no drone is available" + (left_out.empty() ? std::string() : " (" + left_out + ")"));
        }
        auto_selected_note = "every available drone: " + join(task.robots) + (left_out.empty() ? "" : "; left out: " + left_out);
      }
      auto add_area = [&task](const crow::json::rvalue &points) {
        mission_manager_msgs::msg::Zone zone;
        for (const auto &p : points.lo()) {
          zone.polygon.push_back(geo_point(p));
        }
        task.search_areas.push_back(zone);
      };
      if (details.has("search_areas")) {
        for (const auto &area : details["search_areas"].lo()) {
          add_area(area);
        }
      } else {
        add_area(details["search_area"]);
      }
      if (details.has("no_fly_zones")) {
        for (const auto &z : details["no_fly_zones"].lo()) {
          mission_manager_msgs::msg::Zone zone;
          for (const auto &p : z["points"].lo()) {
            zone.polygon.push_back(geo_point(p));
          }
          zone.max_height = number_or(z, "max_height", 0.0);
          task.no_fly_zones.push_back(zone);
        }
      }
      if (number_or(details, "height_id", 0.0) != 0.0) {
        return message_response(400, "only height_id 0 (above the takeoff point) is supported");
      }
      task.sweep_height   = number_or(details, "height", 6.0);
      task.transit_height = number_or(details, "transit_height", std::max(task.sweep_height + 2.0, 8.0));
      task.sweeping_step  = number_or(details, "sweeping_step", number_or(details, "lane_spacing", 0.0));  // lane_spacing: old name
      task.max_altitude   = number_or(details, "max_altitude", 0.0);
      task.use_formation  = details.has("formation") && details["formation"].b();  // off unless asked: not every fleet has the formation stack
      task.end_action     = static_cast<std::uint8_t>(number_or(details, "terminal_action", 1.0));
      if (details.has("home")) {
        task.has_home = true;
        task.home     = geo_point(details["home"]);
      }
      if (details.has("formation_start")) {
        task.has_formation_start = true;
        task.formation_start     = geo_point(details["formation_start"]);
      }
      if (details.has("formation_shape")) {
        static const std::map<std::string, std::uint8_t> shapes = {{"wedge", Task::SHAPE_WEDGE},
                                                                   {"line", Task::SHAPE_LINE},
                                                                   {"column", Task::SHAPE_COLUMN},
                                                                   {"echelon", Task::SHAPE_ECHELON},
                                                                   {"grid", Task::SHAPE_GRID}};
        const auto shape = shapes.find(std::string(details["formation_shape"].s()));
        if (shape == shapes.end()) {
          return message_response(400, "unknown formation_shape (wedge, line, column, echelon, grid)");
        }
        task.formation_shape = shape->second;
      }
      task.formation_spacing = number_or(details, "formation_spacing", 0.0);
    } else {
      return message_response(400, "unknown mission type " + type + " (WaypointPlanner, CoveragePlanner)");
    }
  }
  catch (const std::exception &e) {
    return message_response(400, std::string("bad mission details: ") + e.what());
  }
  return std::nullopt;
}

crow::response IROCBridge::submitTask(const TaskMsg &task, bool start_when_planned, const std::string &auto_selected_note) {
  auto submit  = std::make_shared<mission_manager_msgs::srv::SubmitTask::Request>();
  submit->task = task;
  std::string error;
  const auto  response = call(sc_submit_task_, submit, error);
  if (!response) {
    return message_response(503, "mission manager of " + robot_name_ + ": " + error);
  }
  if (!response->accepted) {
    return message_response(409, response->message);
  }

  // the leader plans it: wait for the plan so the UI can show it right away
  std::string started;
  json        plan_json;
  std::string plan_message;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(plan_wait_s_);
  while (std::chrono::steady_clock::now() < deadline) {
    {
      std::scoped_lock lock(mtx_mission_);
      const auto it = tasks_.find(task.uuid);
      if (it != tasks_.end() && it->second.plan) {
        if (it->second.plan->failed) {
          return json_response(200, json({{"success", false}, {"message", it->second.plan->message}, {"plan", nullptr}}));
        }
        auto planned = taskJson(task.uuid);
        const auto id = plan_id(*it->second.plan);
        std::string message = "planned";
        if (!auto_selected_note.empty()) {
          message += " (" + auto_selected_note + ")";
        }
        if (start_when_planned) {
          started = id;
        } else {
          return json_response(200, json({{"success", true}, {"message", message}, {"plan", std::move(planned)}}));
        }
        plan_json = std::move(planned);
        plan_message = message;
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (!started.empty()) {
    const auto res = sendCommand(CommandMsg::START, "", started, task.uuid);
    const bool ok  = res.code == 202;
    return json_response(200, json({{"success", ok},
                                    {"message", plan_message + (ok ? ", started" : ", not started: " + res.body)},
                                    {"plan", std::move(plan_json)}}));
  }
  return json_response(202, json({{"success", true}, {"message", "task shared, no plan yet: see GET /tasks/" + task.uuid}, {"plan", nullptr}}));
}

crow::response IROCBridge::unloadMissionCallback() {
  std::string uuid;
  {
    std::scoped_lock lock(mtx_mission_);
    uuid = currentTask();
  }
  return sendCommand(CommandMsg::CANCEL, "", "", uuid);
}

// The task as the swarm API shows it, plus the legacy fleet-manager fields the old waypoint page reads (success,
// mission_state, progress, robots: those of the last /mission/feedback). An ended task only for legacy_hold_s_.
crow::response IROCBridge::getMissionCallback([[maybe_unused]] const crow::request &req) {
  std::scoped_lock lock(mtx_mission_);
  const auto uuid = currentTask();
  if (legacyState(uuid, steadyNow()) == "none") {
    return json_response(200, json({{"task_uuid", ""}, {"state", "none"}, {"success", true}, {"message", "no active mission"},
                                    {"mission_state", "Not started"}, {"progress", 0.0}, {"robots", json::list()}}));
  }
  auto j = taskJson(uuid);
  j["success"] = true;
  const auto dumped = crow::json::load(legacy_feedback_.dump());
  if (dumped && dumped.has("mission_state") && std::string(dumped["task_uuid"].s()) == uuid) {
    j["mission_state"] = std::string(dumped["mission_state"].s());
    j["progress"]      = dumped["progress"].d();
    j["robots"]        = json(dumped["robots"]);
  } else {
    j["mission_state"] = "mission_uploaded";  // just submitted: the next status tick fills it in
    j["progress"]      = 0.0;
    j["robots"]        = json::list();
  }
  return json_response(200, std::move(j));
}

// The legacy routes mean the current task (this drone's, else the newest).
crow::response IROCBridge::changeFleetMissionStateCallback(const crow::request &req, const std::string &type) {
  std::string requested_plan;
  if (const auto j = crow::json::load(req.body); j && j.has("plan_id")) {
    requested_plan = j["plan_id"].s();
  }
  std::string uuid;
  {
    std::scoped_lock lock(mtx_mission_);
    uuid = currentTask();
  }
  if (uuid.empty()) {
    return message_response(409, "no mission");
  }
  return taskCommand(uuid, type, requested_plan);
}

crow::response IROCBridge::changeRobotMissionStateCallback([[maybe_unused]] const crow::request &req, const std::string &robot_name,
                                                           const std::string &type) {
  if (type == "pause") {
    return sendCommand(CommandMsg::HOVER, robot_name, "");
  }
  if (type == "stop") {
    return sendCommand(CommandMsg::RETURN, robot_name, "");
  }
  if (type == "start") {
    // one drone cannot resume alone in a swarm mission
    return sendCommand(CommandMsg::RESUME, "", "");
  }
  return message_response(400, "unknown robot mission command " + type);
}

crow::response IROCBridge::availableRobotsCallback([[maybe_unused]] const crow::request &req) {
  std::scoped_lock lock(mtx_mission_);
  json       robots = json::list();
  const auto now    = steadyNow();
  for (const auto &[name, peer] : peers_) {
    robots[robots.size()] = json({{"name", name}, {"type", 0}, {"phase", phase_name(peer.msg.phase)}, {"age_s", now - peer.received}});
  }
  return json_response(200, robots);
}

crow::response IROCBridge::commandCallback([[maybe_unused]] const crow::request &req, const std::string &command_type,
                                           std::optional<std::string> robot_name) {
  static const std::map<std::string, std::uint8_t> commands = {
      {"takeoff", CommandMsg::TAKEOFF}, {"land", CommandMsg::LAND}, {"hover", CommandMsg::HOVER}, {"home", CommandMsg::RETURN}};
  const auto it = commands.find(command_type);
  if (it == commands.end()) {
    return message_response(400, "unknown command " + command_type);
  }
  if (robot_name) {
    {
      std::scoped_lock lock(mtx_mission_);
      if (!peers_.count(*robot_name)) {
        return message_response(404, "unknown robot " + *robot_name);
      }
    }
    return sendCommand(it->second, *robot_name, "");
  }
  std::vector<std::string> names;
  {
    std::scoped_lock lock(mtx_mission_);
    for (const auto &[name, peer] : peers_) {
      names.push_back(name);
    }
  }
  json results = json::list();
  for (const auto &name : names) {
    const auto res          = sendCommand(it->second, name, "");
    results[results.size()] = json({{"robot", name}, {"success", res.code == 202}, {"message", res.body}});
  }
  return json_response(202, json({{"message", "sent to " + std::to_string(names.size()) + " robots"}, {"robot_results", std::move(results)}}));
}

}  // namespace iroc_bridge
