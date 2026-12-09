// MoveIt 2's Cartesian planners as a process that reads requests on stdin and answers on stdout: the Pilz industrial
// motion planner (LIN, CIRC, blended LIN sequences) and MoveIt's Cartesian path function with the time
// parameterisation move_group's Cartesian path service applies. It creates one in-process rclcpp node, only as the
// parameter store that the robot model loader, the planning pipeline and Pilz read; nothing is spun and no other ROS
// process is needed.
//
//   cartesian_driver ROBOT.urdf ROBOT.srdf GROUP TIP_LINK LIMITS.txt
//   LIMITS.txt lines:   joint NAME VMAX AMAX            one per group joint
//                       cart MAX_TRANS_VEL MAX_TRANS_ACC MAX_TRANS_DEC MAX_ROT_VEL     (MAX_TRANS_DEC given positive)
//   stdout once at start: "ready JOINT1 JOINT2 ..."     the group's joint order
//   stdin, one command per line (poses are of TIP_LINK in the model's root frame; quaternions x y z w):
//     scene N                    followed by N obstacle lines; replaces all obstacles; reply "ok"
//        box px py pz qx qy qz qw sx sy sz        (full sizes)
//        sphere px py pz r
//        cylinder px py pz qx qy qz qw r length
//     fk q1..qn                  reply "ok px py pz qx qy qz qw"
//     pilz_lin  s1..sn  px py pz qx qy qz qw  VEL_SCALE ACC_SCALE
//     pilz_circ s1..sn  px py pz qx qy qz qw  ix iy iz  VEL_SCALE ACC_SCALE     (goal pose; "interim" point on the arc)
//     pilz_seq  s1..sn  K VEL_SCALE ACC_SCALE       followed by K lines: px py pz qx qy qz qw BLEND_RADIUS
//     cartesian s1..sn  K EEF_STEP JUMP_THRESHOLD   followed by K lines: px py pz qx qy qz qw
//     quit
//   reply to a plan command:
//     "ok POINTS SECONDS key=value ..." then POINTS lines "t q1..qn v1..vn a1..an"   (the planner's own waypoints)
//     "fail REASON"                                                                (one line)
//   keys: valid=0|1 (PlanningScene::isPathValid on the returned waypoints, computed after SECONDS is taken);
//         cartesian adds fraction=F and timed=0|1; pilz_seq adds parts=N.
//
// Everything MoveIt, rclcpp or a plugin prints goes to stderr: file descriptor 1 is pointed at stderr at start and
// the protocol is written to a private duplicate of the original stdout.
#include <geometric_shapes/shapes.h>
#include <moveit/kinematic_constraints/utils.h>
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/cartesian_interpolator.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <moveit_msgs/msg/motion_sequence_request.hpp>
#include <pilz_industrial_motion_planner/command_list_manager.h>
#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>
#include <tf2_eigen/tf2_eigen.hpp>

#include <unistd.h>

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>

// ---- protocol output -------------------------------------------------------------------------------------------
static FILE* g_out = nullptr;

static void reply(const std::string& s)
{
  std::string one = s;
  for (auto& c : one)
    if (c == '\n' || c == '\r') c = ' ';
  std::fprintf(g_out, "%s\n", one.c_str());
  std::fflush(g_out);
}

// ---- capture of MoveIt's warnings and errors, so that a "fail" line can carry the text ----------------------------
static rcutils_logging_output_handler_t g_prev_handler = nullptr;
static std::mutex g_log_mutex;
static std::vector<std::string> g_log;

static void log_handler(const rcutils_log_location_t* location, int severity, const char* name,
                        rcutils_time_point_value_t timestamp, const char* format, va_list* args)
{
  if (severity >= RCUTILS_LOG_SEVERITY_WARN)
  {
    va_list copy;
    va_copy(copy, *args);
    char buf[1024];
    std::vsnprintf(buf, sizeof(buf), format, copy);
    va_end(copy);
    std::lock_guard<std::mutex> lock(g_log_mutex);
    if (g_log.size() < 8) g_log.push_back(std::string(severity >= RCUTILS_LOG_SEVERITY_ERROR ? "E:" : "W:") + buf);
  }
  if (g_prev_handler) g_prev_handler(location, severity, name, timestamp, format, args);
}

static void log_clear()
{
  std::lock_guard<std::mutex> lock(g_log_mutex);
  g_log.clear();
}

static std::string log_text()
{
  std::lock_guard<std::mutex> lock(g_log_mutex);
  std::string s;
  for (const auto& m : g_log) s += (s.empty() ? "" : " | ") + m;
  if (s.size() > 900) s.resize(900);
  return s;
}

// ---- helpers -------------------------------------------------------------------------------------------------------
static const char* code_name(int v)
{
  using E = moveit_msgs::msg::MoveItErrorCodes;
  switch (v)
  {
    case E::SUCCESS: return "SUCCESS";
    case E::FAILURE: return "FAILURE";
    case E::PLANNING_FAILED: return "PLANNING_FAILED";
    case E::INVALID_MOTION_PLAN: return "INVALID_MOTION_PLAN";
    case E::MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE: return "MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE";
    case E::CONTROL_FAILED: return "CONTROL_FAILED";
    case E::UNABLE_TO_AQUIRE_SENSOR_DATA: return "UNABLE_TO_AQUIRE_SENSOR_DATA";
    case E::TIMED_OUT: return "TIMED_OUT";
    case E::PREEMPTED: return "PREEMPTED";
    case E::START_STATE_IN_COLLISION: return "START_STATE_IN_COLLISION";
    case E::START_STATE_VIOLATES_PATH_CONSTRAINTS: return "START_STATE_VIOLATES_PATH_CONSTRAINTS";
    case E::GOAL_IN_COLLISION: return "GOAL_IN_COLLISION";
    case E::GOAL_VIOLATES_PATH_CONSTRAINTS: return "GOAL_VIOLATES_PATH_CONSTRAINTS";
    case E::GOAL_CONSTRAINTS_VIOLATED: return "GOAL_CONSTRAINTS_VIOLATED";
    case E::INVALID_GROUP_NAME: return "INVALID_GROUP_NAME";
    case E::INVALID_GOAL_CONSTRAINTS: return "INVALID_GOAL_CONSTRAINTS";
    case E::INVALID_ROBOT_STATE: return "INVALID_ROBOT_STATE";
    case E::INVALID_LINK_NAME: return "INVALID_LINK_NAME";
    case E::INVALID_OBJECT_NAME: return "INVALID_OBJECT_NAME";
    case E::FRAME_TRANSFORM_FAILURE: return "FRAME_TRANSFORM_FAILURE";
    case E::COLLISION_CHECKING_UNAVAILABLE: return "COLLISION_CHECKING_UNAVAILABLE";
    case E::ROBOT_STATE_STALE: return "ROBOT_STATE_STALE";
    case E::SENSOR_INFO_STALE: return "SENSOR_INFO_STALE";
    case E::COMMUNICATION_FAILURE: return "COMMUNICATION_FAILURE";
    case E::NO_IK_SOLUTION: return "NO_IK_SOLUTION";
    default: return "UNKNOWN";
  }
}

static std::string code_text(int v)
{
  return std::to_string(v) + " " + code_name(v);
}

static Eigen::Isometry3d pose(double px, double py, double pz, double qx, double qy, double qz, double qw)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(px, py, pz);
  T.linear() = Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix();
  return T;
}

static bool read_pose(std::istream& in, Eigen::Isometry3d& T)
{
  double v[7];
  for (double& x : v)
    if (!(in >> x)) return false;
  T = pose(v[0], v[1], v[2], v[3], v[4], v[5], v[6]);
  return true;
}

static std::string read_file(const std::string& path)
{
  std::ifstream f(path);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}

struct Driver
{
  rclcpp::Node::SharedPtr node;
  moveit::core::RobotModelPtr model;
  const moveit::core::JointModelGroup* jmg = nullptr;
  const moveit::core::LinkModel* tip = nullptr;
  std::string group, tip_name;
  std::vector<std::string> joints;
  planning_scene::PlanningScenePtr scene;
  planning_pipeline::PlanningPipelinePtr pipeline;
  std::unique_ptr<pilz_industrial_motion_planner::CommandListManager> sequences;

  void new_scene()
  {
    scene = std::make_shared<planning_scene::PlanningScene>(model);  // FCL; the SRDF's disabled pairs are applied
  }

  moveit::core::RobotState state_at(const std::vector<double>& q) const
  {
    moveit::core::RobotState st(model);
    st.setToDefaultValues();
    st.setJointGroupPositions(jmg, q);
    st.update();
    return st;
  }

  moveit_msgs::msg::RobotState start_msg(const std::vector<double>& q) const
  {
    moveit::core::RobotState st = state_at(q);
    st.zeroVelocities();
    moveit_msgs::msg::RobotState msg;
    moveit::core::robotStateToRobotStateMsg(st, msg);
    return msg;
  }

  planning_interface::MotionPlanRequest request(const std::string& planner, const Eigen::Isometry3d& goal, double vel,
                                                double acc) const
  {
    planning_interface::MotionPlanRequest req;
    req.pipeline_id = "pilz_industrial_motion_planner";
    req.planner_id = planner;
    req.group_name = group;
    req.num_planning_attempts = 1;
    req.allowed_planning_time = 5.0;
    req.max_velocity_scaling_factor = vel;
    req.max_acceleration_scaling_factor = acc;
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = model->getModelFrame();
    ps.pose = tf2::toMsg(goal);
    req.goal_constraints.push_back(kinematic_constraints::constructGoalConstraints(tip_name, ps, 1e-4, 1e-4));
    return req;
  }

  bool path_valid(const robot_trajectory::RobotTrajectory& tr) const
  {
    return scene->isPathValid(tr, group, false);
  }

  void send(const robot_trajectory::RobotTrajectory& tr, double seconds, const std::string& extra) const
  {
    const size_t n = joints.size();
    std::ostringstream o;
    o.precision(12);
    o << "ok " << tr.getWayPointCount() << " " << seconds << extra << "\n";
    for (size_t k = 0; k < tr.getWayPointCount(); ++k)
    {
      const moveit::core::RobotState& st = tr.getWayPoint(k);
      o << tr.getWayPointDurationFromStart(k);
      for (size_t i = 0; i < n; ++i) o << " " << st.getVariablePosition(joints[i]);
      for (size_t i = 0; i < n; ++i) o << " " << (st.hasVelocities() ? st.getVariableVelocity(joints[i]) : 0.0);
      for (size_t i = 0; i < n; ++i) o << " " << (st.hasAccelerations() ? st.getVariableAcceleration(joints[i]) : 0.0);
      o << "\n";
    }
    std::fputs(o.str().c_str(), g_out);
    std::fflush(g_out);
  }
};

int main(int argc, char** argv)
{
  // The protocol goes to a private copy of stdout; anything else that writes to fd 1 lands on stderr.
  const int out_fd = dup(STDOUT_FILENO);
  dup2(STDERR_FILENO, STDOUT_FILENO);
  g_out = fdopen(out_fd, "w");
  if (argc < 6)
  {
    std::cerr << "usage: cartesian_driver ROBOT.urdf ROBOT.srdf GROUP TIP_LINK LIMITS.txt" << std::endl;
    return 2;
  }
  setenv("ROS_LOCALHOST_ONLY", "1", 1);  // no traffic leaves the machine; nothing is expected from any other process
  setenv("RCUTILS_LOGGING_USE_STDOUT", "0", 1);

  Driver d;
  d.group = argv[3];
  d.tip_name = argv[4];
  const std::string urdf = read_file(argv[1]), srdf = read_file(argv[2]);
  if (urdf.empty() || srdf.empty())
  {
    reply("fail could not read the URDF or SRDF");
    return 2;
  }

  // ---- the parameters MoveIt and Pilz read, all set here ----
  std::vector<rclcpp::Parameter> params;
  params.emplace_back("robot_description", urdf);
  params.emplace_back("robot_description_semantic", srdf);
  const std::string kin = "robot_description_kinematics." + d.group + ".";
  params.emplace_back(kin + "kinematics_solver", "kdl_kinematics_plugin/KDLKinematicsPlugin");
  params.emplace_back(kin + "kinematics_solver_search_resolution", 0.005);
  params.emplace_back(kin + "kinematics_solver_timeout", 0.05);
  params.emplace_back("move_group.planning_plugin", "pilz_industrial_motion_planner/CommandPlanner");
  params.emplace_back("move_group.request_adapters", "");
  std::map<std::string, std::pair<double, double>> joint_limits;
  bool have_cart = false;
  {
    std::ifstream f(argv[5]);
    std::string line;
    while (std::getline(f, line))
    {
      std::istringstream in(line);
      std::string kind;
      in >> kind;
      if (kind == "joint")
      {
        std::string name; double v, a;
        if (!(in >> name >> v >> a)) continue;
        joint_limits[name] = { v, a };
        const std::string base = "robot_description_planning.joint_limits." + name + ".";
        params.emplace_back(base + "has_velocity_limits", true);
        params.emplace_back(base + "max_velocity", v);
        params.emplace_back(base + "has_acceleration_limits", true);
        params.emplace_back(base + "max_acceleration", a);
      }
      else if (kind == "cart")
      {
        double tv, ta, td, rv;
        if (!(in >> tv >> ta >> td >> rv)) continue;
        const std::string base = "robot_description_planning.cartesian_limits.";
        params.emplace_back(base + "max_trans_vel", tv);
        params.emplace_back(base + "max_trans_acc", ta);
        params.emplace_back(base + "max_trans_dec", -std::abs(td));  // Pilz wants the deceleration <= 0
        params.emplace_back(base + "max_rot_vel", rv);
        have_cart = true;
      }
    }
  }
  if (!have_cart)
  {
    reply("fail no cart line in the limits file");
    return 2;
  }

  const char* ros_args[] = { "cartesian_driver", "--ros-args", "--disable-rosout-logs", "--disable-external-lib-logs" };
  rclcpp::init(4, ros_args);
  g_prev_handler = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(log_handler);

  try
  {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides(params);
    opts.automatically_declare_parameters_from_overrides(true);
    opts.allow_undeclared_parameters(true);
    opts.enable_rosout(false);
    opts.start_parameter_services(false);
    opts.start_parameter_event_publisher(false);
    opts.use_global_arguments(false);
    d.node = std::make_shared<rclcpp::Node>("cartesian_driver_" + std::to_string(getpid()), opts);

    robot_model_loader::RobotModelLoader loader(d.node, "robot_description", true);
    d.model = loader.getModel();
    if (!d.model) throw std::runtime_error("could not load the robot model");
    d.jmg = d.model->getJointModelGroup(d.group);
    if (!d.jmg) throw std::runtime_error("no group " + d.group);
    d.tip = d.model->getLinkModel(d.tip_name);
    if (!d.tip) throw std::runtime_error("no link " + d.tip_name);
    if (!d.jmg->getSolverInstance()) throw std::runtime_error("no kinematics solver for group " + d.group);
    d.joints = d.jmg->getActiveJointModelNames();
    // The limits of LIMITS.txt must be the ones in the model (IPTP reads them there).
    for (const auto& j : d.joints)
    {
      const auto it = joint_limits.find(j);
      if (it == joint_limits.end()) throw std::runtime_error("no limits given for joint " + j);
      const moveit::core::VariableBounds& b = d.model->getVariableBounds(j);
      if (!b.velocity_bounded_ || std::abs(b.max_velocity_ - it->second.first) > 1e-9 || !b.acceleration_bounded_ ||
          std::abs(b.max_acceleration_ - it->second.second) > 1e-9)
        throw std::runtime_error("the robot model does not carry the given limits for joint " + j);
      std::cerr << "limits " << j << " vmax " << b.max_velocity_ << " amax " << b.max_acceleration_ << std::endl;
    }
    d.new_scene();
    d.pipeline = std::make_shared<planning_pipeline::PlanningPipeline>(d.model, d.node, "move_group", "planning_plugin",
                                                                       "request_adapters");
    if (!d.pipeline->getPlannerManager()) throw std::runtime_error("the Pilz planning plugin did not load");
    d.pipeline->displayComputedMotionPlans(false);
    d.pipeline->publishReceivedRequests(false);
    std::cerr << "pipeline plugin " << d.pipeline->getPlannerPluginName() << " checkSolutionPaths "
              << d.pipeline->getCheckSolutionPaths() << " adapters " << d.pipeline->getAdapterPluginNames().size()
              << std::endl;
    d.sequences = std::make_unique<pilz_industrial_motion_planner::CommandListManager>(d.node, d.model);

    {
      std::string s = "ready";
      for (const auto& j : d.joints) s += " " + j;
      reply(s);
    }

    const size_t n = d.joints.size();
    std::string line;
    while (std::getline(std::cin, line))
    {
      std::istringstream in(line);
      std::string cmd;
      in >> cmd;
      if (cmd.empty()) continue;
      if (cmd == "quit") break;
      log_clear();
      try
      {
        if (cmd == "scene")
        {
          int count = 0;
          in >> count;
          d.new_scene();
          std::string bad;
          for (int i = 0; i < count; ++i)
          {
            if (!std::getline(std::cin, line)) break;
            std::istringstream o(line);
            std::string kind; double px, py, pz, qx, qy, qz, qw;
            o >> kind;
            const std::string name = "obstacle" + std::to_string(i);
            if (kind == "box")
            {
              double sx, sy, sz;
              o >> px >> py >> pz >> qx >> qy >> qz >> qw >> sx >> sy >> sz;
              if (o) d.scene->getWorldNonConst()->addToObject(name, std::make_shared<shapes::Box>(sx, sy, sz), pose(px, py, pz, qx, qy, qz, qw));
            }
            else if (kind == "sphere")
            {
              double r;
              o >> px >> py >> pz >> r;
              if (o) d.scene->getWorldNonConst()->addToObject(name, std::make_shared<shapes::Sphere>(r), pose(px, py, pz, 0, 0, 0, 1));
            }
            else if (kind == "cylinder")
            {
              double r, l;
              o >> px >> py >> pz >> qx >> qy >> qz >> qw >> r >> l;
              if (o) d.scene->getWorldNonConst()->addToObject(name, std::make_shared<shapes::Cylinder>(r, l), pose(px, py, pz, qx, qy, qz, qw));
            }
            else
              o.setstate(std::ios::failbit);
            if (!o && bad.empty()) bad = "bad obstacle line " + std::to_string(i) + ": " + line;
          }
          reply(bad.empty() ? "ok" : "fail " + bad);
          continue;
        }

        if (cmd != "fk" && cmd != "pilz_lin" && cmd != "pilz_circ" && cmd != "pilz_seq" && cmd != "cartesian")
        {
          reply("fail unknown command " + cmd);
          continue;
        }
        std::vector<double> s(n);
        bool parsed = true;
        for (auto& v : s) parsed = parsed && static_cast<bool>(in >> v);

        if (cmd == "fk")
        {
          if (!parsed) { reply("fail bad fk line"); continue; }
          const moveit::core::RobotState st = d.state_at(s);
          const Eigen::Isometry3d& T = st.getGlobalLinkTransform(d.tip);
          const Eigen::Quaterniond q(T.linear());
          char buf[256];
          std::snprintf(buf, sizeof(buf), "ok %.12g %.12g %.12g %.12g %.12g %.12g %.12g", T.translation().x(),
                        T.translation().y(), T.translation().z(), q.x(), q.y(), q.z(), q.w());
          reply(buf);
        }
        else if (cmd == "pilz_lin" || cmd == "pilz_circ")
        {
          Eigen::Isometry3d goal;
          double ix = 0, iy = 0, iz = 0, vel = 0, acc = 0;
          parsed = parsed && read_pose(in, goal);
          if (cmd == "pilz_circ") parsed = parsed && static_cast<bool>(in >> ix >> iy >> iz);
          parsed = parsed && static_cast<bool>(in >> vel >> acc);
          if (!parsed) { reply("fail bad " + cmd + " line"); continue; }
          planning_interface::MotionPlanRequest req = d.request(cmd == "pilz_lin" ? "LIN" : "CIRC", goal, vel, acc);
          req.start_state = d.start_msg(s);
          if (cmd == "pilz_circ")
          {
            req.path_constraints.name = "interim";
            moveit_msgs::msg::PositionConstraint pc;
            pc.header.frame_id = d.model->getModelFrame();
            pc.link_name = d.tip_name;
            pc.weight = 1.0;
            geometry_msgs::msg::Pose p;
            p.position.x = ix; p.position.y = iy; p.position.z = iz;
            p.orientation.w = 1.0;
            pc.constraint_region.primitive_poses.push_back(p);
            req.path_constraints.position_constraints.push_back(pc);
          }
          planning_interface::MotionPlanResponse res;
          const auto t0 = std::chrono::steady_clock::now();
          const bool ok = d.pipeline->generatePlan(d.scene, req, res);
          const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
          if (!ok || !res.trajectory_ || res.trajectory_->empty())
          {
            reply("fail " + code_text(res.error_code_.val) + " " + log_text());
            continue;
          }
          d.send(*res.trajectory_, dt, std::string(" valid=") + (d.path_valid(*res.trajectory_) ? "1" : "0"));
        }
        else if (cmd == "pilz_seq")
        {
          int count = 0;
          double vel = 0, acc = 0;
          parsed = parsed && static_cast<bool>(in >> count >> vel >> acc);
          moveit_msgs::msg::MotionSequenceRequest seq;
          for (int i = 0; i < count; ++i)
          {
            if (!std::getline(std::cin, line)) { parsed = false; break; }
            std::istringstream o(line);
            Eigen::Isometry3d goal;
            double radius = 0;
            if (!read_pose(o, goal) || !(o >> radius)) { parsed = false; continue; }
            moveit_msgs::msg::MotionSequenceItem item;
            item.req = d.request("LIN", goal, vel, acc);
            if (i == 0) item.req.start_state = d.start_msg(s);  // only the first item of a group carries a start state
            item.blend_radius = radius;
            seq.items.push_back(item);
          }
          if (!parsed || count < 1) { reply("fail bad pilz_seq request"); continue; }
          pilz_industrial_motion_planner::RobotTrajCont parts;
          const auto t0 = std::chrono::steady_clock::now();
          try
          {
            parts = d.sequences->solve(d.scene, d.pipeline, seq);
          }
          catch (const pilz_industrial_motion_planner::MoveItErrorCodeException& e)
          {
            reply("fail " + code_text(e.getErrorCode()) + " " + e.what() + " " + log_text());
            continue;
          }
          const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
          if (parts.empty() || !parts[0] || parts[0]->empty())
          {
            reply("fail " + code_text(moveit_msgs::msg::MoveItErrorCodes::FAILURE) + " empty sequence result " + log_text());
            continue;
          }
          d.send(*parts[0], dt, std::string(" valid=") + (d.path_valid(*parts[0]) ? "1" : "0") + " parts=" + std::to_string(parts.size()));
        }
        else if (cmd == "cartesian")
        {
          int count = 0;
          double step = 0, jump = 0;
          parsed = parsed && static_cast<bool>(in >> count >> step >> jump);
          EigenSTL::vector_Isometry3d waypoints;
          for (int i = 0; i < count; ++i)
          {
            if (!std::getline(std::cin, line)) { parsed = false; break; }
            std::istringstream o(line);
            Eigen::Isometry3d T;
            if (!read_pose(o, T)) { parsed = false; continue; }
            waypoints.push_back(T);
          }
          if (!parsed || count < 1 || step <= 0) { reply("fail bad cartesian request"); continue; }
          moveit::core::RobotState start = d.state_at(s);
          // The validity callback of move_group's Cartesian path service with avoid_collisions and no path constraints.
          const planning_scene::PlanningScene* scene = d.scene.get();
          const moveit::core::GroupStateValidityCallbackFn valid =
              [scene](moveit::core::RobotState* st, const moveit::core::JointModelGroup* g, const double* q) {
                st->setJointGroupPositions(g, q);
                st->update();
                return !scene->isStateColliding(*st, g->getName());
              };
          std::vector<moveit::core::RobotStatePtr> states;
          const auto t0 = std::chrono::steady_clock::now();
          const double fraction = moveit::core::CartesianInterpolator::computeCartesianPath(
              &start, d.jmg, states, d.tip, waypoints, true, moveit::core::MaxEEFStep(step),
              moveit::core::JumpThreshold(jump), valid);
          robot_trajectory::RobotTrajectory tr(d.model, d.group);
          for (const auto& st : states) tr.addSuffixWayPoint(st, 0.0);
          trajectory_processing::IterativeParabolicTimeParameterization iptp;
          const bool timed = iptp.computeTimeStamps(tr, 1.0, 1.0);
          const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
          std::ostringstream extra;
          extra.precision(12);
          extra << " fraction=" << fraction << " timed=" << (timed ? 1 : 0) << " valid=" << (d.path_valid(tr) ? 1 : 0);
          d.send(tr, dt, extra.str());
        }
      }
      catch (const std::exception& e)
      {
        reply(std::string("fail exception: ") + e.what() + " " + log_text());
      }
    }
  }
  catch (const std::exception& e)
  {
    reply(std::string("fail ") + e.what() + " " + log_text());
    rclcpp::shutdown();
    return 2;
  }
  d.sequences.reset();
  d.pipeline.reset();
  d.scene.reset();
  rclcpp::shutdown();
  return 0;
}
