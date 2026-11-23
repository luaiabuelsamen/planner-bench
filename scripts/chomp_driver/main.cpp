// MoveIt 2's CHOMP (chomp_motion_planner) as a process that reads requests on stdin and answers on stdout.
// It links the MoveIt libraries but starts no ROS node. Used by planner_bench/planners/chomp_planner.py.
//
//   chomp_driver ROBOT.urdf ROBOT.srdf GROUP
//   stdin, one command per line:
//     param NAME VALUE                         a ChompParameters field (see set_param below)
//     scene N                                  followed by N obstacle lines:
//        box px py pz qx qy qz qw sx sy sz        (full sizes)
//        sphere px py pz r
//        cylinder px py pz qx qy qz qw r length
//     plan s1..sn g1..gn                       joint-space start and goal, in the group's joint order
//     quit
//   stdout: "ready JOINT..." once; after scene "ok"; after plan "ok POINTS SECONDS" then POINTS lines of joint
//   values, or "fail REASON".
#include <chomp_motion_planner/chomp_parameters.h>
#include <chomp_motion_planner/chomp_planner.h>
#include <geometric_shapes/shapes.h>
#include <moveit/collision_distance_field/collision_detector_allocator_hybrid.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model/robot_model.h>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

#include <chrono>
#include <iostream>
#include <sstream>

static bool set_param(chomp::ChompParameters& p, const std::string& k, double v)
{
  if (k == "planning_time_limit") p.planning_time_limit_ = v;
  else if (k == "max_iterations") p.max_iterations_ = static_cast<int>(v);
  else if (k == "max_iterations_after_collision_free") p.max_iterations_after_collision_free_ = static_cast<int>(v);
  else if (k == "smoothness_cost_weight") p.smoothness_cost_weight_ = v;
  else if (k == "obstacle_cost_weight") p.obstacle_cost_weight_ = v;
  else if (k == "learning_rate") p.learning_rate_ = v;
  else if (k == "smoothness_cost_velocity") p.smoothness_cost_velocity_ = v;
  else if (k == "smoothness_cost_acceleration") p.smoothness_cost_acceleration_ = v;
  else if (k == "smoothness_cost_jerk") p.smoothness_cost_jerk_ = v;
  else if (k == "ridge_factor") p.ridge_factor_ = v;
  else if (k == "use_pseudo_inverse") p.use_pseudo_inverse_ = v != 0;
  else if (k == "pseudo_inverse_ridge_factor") p.pseudo_inverse_ridge_factor_ = v;
  else if (k == "joint_update_limit") p.joint_update_limit_ = v;
  else if (k == "collision_clearance") p.min_clearance_ = v;
  else if (k == "collision_threshold") p.collision_threshold_ = v;
  else if (k == "use_stochastic_descent") p.use_stochastic_descent_ = v != 0;
  else if (k == "enable_failure_recovery") p.enable_failure_recovery_ = v != 0;
  else if (k == "max_recovery_attempts") p.max_recovery_attempts_ = static_cast<int>(v);
  else return false;
  return true;
}

static Eigen::Isometry3d pose(double px, double py, double pz, double qx, double qy, double qz, double qw)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(px, py, pz);
  T.linear() = Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix();
  return T;
}

int main(int argc, char** argv)
{
  if (argc < 4)
  {
    std::cerr << "usage: chomp_driver ROBOT.urdf ROBOT.srdf GROUP" << std::endl;
    return 2;
  }
  urdf::ModelInterfaceSharedPtr urdf = urdf::parseURDFFile(argv[1]);
  auto srdf = std::make_shared<srdf::Model>();
  if (!urdf || !srdf->initFile(*urdf, argv[2]))
  {
    std::cout << "fail could not load the URDF or SRDF" << std::endl;
    return 2;
  }
  auto model = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  const std::string group = argv[3];
  const moveit::core::JointModelGroup* jmg = model->getJointModelGroup(group);
  if (!jmg)
  {
    std::cout << "fail no group " << group << std::endl;
    return 2;
  }
  const std::vector<std::string> joints = jmg->getActiveJointModelNames();
  std::cout << "ready";
  for (const auto& j : joints) std::cout << " " << j;
  std::cout << std::endl;

  chomp::ChompParameters params;
  planning_scene::PlanningScenePtr scene;
  std::string line;
  while (std::getline(std::cin, line))
  {
    std::istringstream in(line);
    std::string cmd;
    in >> cmd;
    if (cmd == "quit") break;
    if (cmd == "param")
    {
      std::string k; double v;
      in >> k >> v;
      std::cout << (set_param(params, k, v) ? "ok" : "fail unknown parameter " + k) << std::endl;
    }
    else if (cmd == "scene")
    {
      int n = 0;
      in >> n;
      scene = std::make_shared<planning_scene::PlanningScene>(model);
      scene->allocateCollisionDetector(collision_detection::CollisionDetectorAllocatorHybrid::create());
      for (int i = 0; i < n; ++i)
      {
        std::getline(std::cin, line);
        std::istringstream o(line);
        std::string kind; double px, py, pz, qx, qy, qz, qw;
        o >> kind;
        const std::string name = "obstacle" + std::to_string(i);
        if (kind == "box")
        {
          double sx, sy, sz;
          o >> px >> py >> pz >> qx >> qy >> qz >> qw >> sx >> sy >> sz;
          scene->getWorldNonConst()->addToObject(name, std::make_shared<shapes::Box>(sx, sy, sz), pose(px, py, pz, qx, qy, qz, qw));
        }
        else if (kind == "sphere")
        {
          double r;
          o >> px >> py >> pz >> r;
          scene->getWorldNonConst()->addToObject(name, std::make_shared<shapes::Sphere>(r), pose(px, py, pz, 0, 0, 0, 1));
        }
        else if (kind == "cylinder")
        {
          double r, l;
          o >> px >> py >> pz >> qx >> qy >> qz >> qw >> r >> l;
          scene->getWorldNonConst()->addToObject(name, std::make_shared<shapes::Cylinder>(r, l), pose(px, py, pz, qx, qy, qz, qw));
        }
      }
      std::cout << "ok" << std::endl;
    }
    else if (cmd == "plan")
    {
      if (!scene)
      {
        std::cout << "fail no scene" << std::endl;
        continue;
      }
      const size_t n = joints.size();
      std::vector<double> s(n), g(n);
      for (auto& v : s) in >> v;
      for (auto& v : g) in >> v;
      planning_interface::MotionPlanRequest req;
      req.group_name = group;
      req.start_state.joint_state.name = joints;
      req.start_state.joint_state.position = s;
      req.goal_constraints.resize(1);
      for (size_t i = 0; i < n; ++i)
      {
        moveit_msgs::msg::JointConstraint jc;
        jc.joint_name = joints[i]; jc.position = g[i];
        jc.tolerance_above = jc.tolerance_below = 1e-3; jc.weight = 1.0;
        req.goal_constraints[0].joint_constraints.push_back(jc);
      }
      req.allowed_planning_time = params.planning_time_limit_;
      planning_interface::MotionPlanDetailedResponse res;
      chomp::ChompPlanner planner;
      const auto t0 = std::chrono::steady_clock::now();
      bool ok = false;
      std::string why = "CHOMP did not find a collision-free trajectory";
      try
      {
        ok = planner.solve(scene, req, params, res);
        if (!ok) why += " (error code " + std::to_string(res.error_code_.val) + ")";
      }
      catch (const std::exception& e)
      {
        why = std::string("exception: ") + e.what();
      }
      const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      if (!ok || res.trajectory_.empty() || !res.trajectory_[0])
      {
        std::cout << "fail " << why << std::endl;
        continue;
      }
      const auto& tr = *res.trajectory_[0];
      std::cout.precision(12);
      std::cout << "ok " << tr.getWayPointCount() << " " << dt << "\n";
      for (size_t k = 0; k < tr.getWayPointCount(); ++k)
      {
        for (size_t i = 0; i < n; ++i) std::cout << (i ? " " : "") << tr.getWayPoint(k).getVariablePosition(joints[i]);
        std::cout << "\n";
      }
      std::cout << std::flush;
    }
    else if (!cmd.empty())
      std::cout << "fail unknown command " << cmd << std::endl;
  }
  return 0;
}
