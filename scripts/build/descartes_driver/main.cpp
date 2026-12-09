// Descartes + TrajOpt for a Cartesian tool path, as a process that reads requests on stdin and answers on stdout.
// It links descartes_light, tesseract and trajopt directly: no ROS node, no tesseract_planning. Runs inside the image
// built by scripts/build/build_descartes.sh (the TrajOpt image plus descartes_light and this driver).
//
//   descartes_driver ROBOT.urdf ROBOT.srdf GROUP TIP_LINK
//   stdin, one command per line:
//     version                                  the pinned sources (/opt/trajopt/DESCARTES_VERSIONS)
//     info                                     what the environment was built with (margin, contact manager, limits)
//     param NAME VALUE                         optional; see set_param below. The defaults are the benchmark's
//                                              `trajopt-margin` settings (tesseract_planning's car seat example)
//     scene N                                  followed by N obstacle lines (as trajopt_driver):
//        box px py pz qx qy qz qw sx sy sz        (full sizes)
//        sphere px py pz r
//        cylinder px py pz qx qy qz qw r length
//     check MARGIN q1..qn                      tesseract's discrete contact test at one configuration
//     fk q1..qn                                the tip link's pose in the root frame: "ok px py pz qx qy qz qw"
//     path s1..sn K                            followed by K lines "px py pz qx qy qz qw": tip-link poses in the root
//                                              frame, in order; the first must be the pose at the start state s
//     quit                                     (end of input does the same)
//   stdout (protocol lines only; everything the libraries print goes to stderr):
//     "ready JOINT..." once; "ok ..." or "fail REASON" per command.
//     path: "ok K key=value ..." then K lines "q1 .. qn" (the group's joint order, as in `ready`), or "fail REASON"
//           where REASON names the stage: "Descartes: ..." (no IK solution for a rung, every IK solution of a rung
//           collides, no path through the ladder graph), "TrajOpt did not converge: STATUS", "result collides: ...",
//           "result misses the path: ...". Keys: descartes_s (IK sampling + graph build + search), trajopt_s
//           (construction + optimisation), status (TrajOpt's), max_pos_err [m] and max_rot_err [rad] (largest
//           deviation of the returned configurations' tip pose from the K commanded poses, by this driver's forward
//           kinematics), and the diagnostics listed where the reply is written.
//
// Stage 1, Descartes (descartes_light's LadderGraphSolver, EuclideanDistanceEdgeEvaluator). Rung 0 holds the start
// state only. Rung i holds inverse-kinematics solutions of pose i. The image has no analytic IK, so they are found
// numerically with tesseract's KDL Levenberg-Marquardt solver (KDLInvKinChainLMA) from several seeds: the solutions
// kept for the previous rung, the start state, and `ik_random_seeds` uniform random configurations within the joint
// limits (fixed random stream, so a request always gives the same answer). A solution is moved by whole turns to the
// copy nearest its seed, must lie within the URDF limits, must reproduce the pose by forward kinematics to
// ik_pos_tol / ik_rot_tol, and must be free of contact by tesseract's discrete contact test at zero margin (every
// robot link against the obstacles and the robot, minus the SRDF pairs, as `check`). Duplicates are dropped. Edges
// connect every vertex of a rung to every vertex of the next; the cost is descartes_light's "Euclidean distance"
// evaluator, which returns the SQUARED joint-space distance. Edges are not collision checked (tesseract_planning's
// Descartes profile does not by default either).
//
// Stage 2, TrajOpt (trajopt_sco's trust-region SQP with OSQP). K timesteps seeded with the Descartes result. Step 0
// is a fixed timestep with a joint position constraint at the start state; steps 1..K-1 each have a CartPoseTermInfo
// constraint on the tip link (target: the commanded pose in the root frame, all six components, coefficient
// cart_coeff, no tolerance band). Costs: joint velocity, acceleration and jerk with target 0 (tesseract_planning's
// default composite profile; jerk needs K >= 5, acceleration K >= 3). Collision: one term as a cost and one as a
// constraint over all steps with step 0 fixed, with the car seat example's settings.
//
// After TrajOpt the driver checks the result itself and fails the request when TrajOpt did not report OPT_CONVERGED,
// when a returned state is in contact at zero margin (or tesseract's LVS_DISCRETE check between the states finds a
// contact), or when a returned state's tip pose is further than result_pos_tol / result_rot_tol from its commanded
// pose.
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/collision/types.h>
#include <tesseract/common/collision_margin_data.h>
#include <tesseract/common/plugin_info.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/environment/commands.h>
#include <tesseract/environment/environment.h>
#include <tesseract/environment/utils.h>
#include <tesseract/geometry/impl/box.h>
#include <tesseract/geometry/impl/cylinder.h>
#include <tesseract/geometry/impl/sphere.h>
#include <tesseract/kinematics/joint_group.h>
#include <tesseract/kinematics/kdl/kdl_inv_kin_chain_lma.h>
#include <tesseract/scene_graph/graph.h>
#include <tesseract/scene_graph/joint.h>
#include <tesseract/scene_graph/link.h>
#include <tesseract/scene_graph/scene_state.h>
#include <tesseract/state_solver/state_solver.h>
#include <trajopt/problem_description.hpp>
#include <trajopt/utils.hpp>
#include <trajopt_common/collision_types.h>
#include <trajopt_common/logging.hpp>
#include <trajopt_sco/optimizers.hpp>
#include <trajopt_sco/osqp_interface.hpp>
#include <descartes_light/core/waypoint_sampler.h>
#include <descartes_light/edge_evaluators/euclidean_distance_edge_evaluator.h>
#include <descartes_light/solvers/ladder_graph/ladder_graph_solver.h>
#include <console_bridge/console.h>

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>

namespace tc = tesseract::collision;
namespace te = tesseract::environment;
namespace tsg = tesseract::scene_graph;
namespace tk = tesseract::kinematics;

struct Params
{
  // Descartes stage
  int ik_random_seeds = 16;          // random IK seeds per rung, besides the previous rung's solutions and the start
  int ik_max_prev_seeds = 32;        // at most this many of the previous rung's solutions are used as seeds
  double ik_pos_tol = 1e-6;          // [m]   an IK solution must reproduce its pose this well (forward kinematics)
  double ik_rot_tol = 1e-6;          // [rad]
  double ik_eps = 1e-8;              // KDL LMA's convergence threshold (tesseract's default is 1e-5)
  int ik_max_iterations = 500;       // KDL LMA (tesseract's default)
  double start_pos_tol = 1e-4;       // [m]   the first pose must be the start state's tip pose this well
  double start_rot_tol = 1e-3;       // [rad]
  // TrajOpt stage: the benchmark's `trajopt-margin` entry (tesseract_planning's car seat example), see
  // benchmark/planners.yaml and planner_bench/planners/trajopt_planner.py
  bool collision_cost = true, collision_constraint = true;
  struct Collision
  {
    double margin, coeff, margin_buffer, longest_valid_segment_length;
    std::string evaluator;
  };
  Collision collision[2] = { { 0.005, 50.0, 0.01, 0.1, "LVS_CONTINUOUS" },      // [0] the cost
                             { 0.0, 10.0, 0.005, 0.1, "LVS_CONTINUOUS" } };     // [1] the constraint
  bool smooth_velocities = true, smooth_accelerations = true, smooth_jerks = true;
  double velocity_coeff = 5.0, acceleration_coeff = 1.0, jerk_coeff = 1.0, joint_waypoint_coeff = 5.0;
  double cart_coeff = 5.0;           // TrajOptCartesianWaypointConfig's default coefficient, all six components
  double check_longest_valid_segment_length = 0.05;
  double result_pos_tol = 1e-4;      // [m]   a returned state further than this from its pose fails the request
  double result_rot_tol = 8.7e-4;    // [rad] (0.05 deg)
  sco::BasicTrustRegionSQPParameters opt;
  sco::OSQPModelConfig osqp;
  Params()
  {
    opt.max_iter = 200;
    opt.min_approx_improve = 1e-3;
    opt.min_trust_box_size = 1e-3;
  }
};

static bool set_param(Params& p, const std::string& k, const std::string& s)
{
  double v = 0;
  const bool num = static_cast<bool>(std::istringstream(s) >> v);
  {
    std::string field;
    int first = 0, last = 1;
    if (k.rfind("collision_cost_", 0) == 0) { field = k.substr(15); last = 0; }
    else if (k.rfind("collision_constraint_", 0) == 0) { field = k.substr(21); first = 1; }
    else if (k.rfind("collision_", 0) == 0) field = k.substr(10);
    else if (k == "longest_valid_segment_length") field = k;
    if (field == "margin" || field == "coeff" || field == "margin_buffer" || field == "evaluator" ||
        field == "longest_valid_segment_length")
    {
      for (int i = first; i <= last; ++i)
      {
        Params::Collision& c = p.collision[i];
        if (field == "evaluator")
        {
          if (s != "DISCRETE" && s != "LVS_DISCRETE" && s != "CONTINUOUS" && s != "LVS_CONTINUOUS") return false;
          c.evaluator = s;
        }
        else if (!num) return false;
        else if (field == "margin") c.margin = v;
        else if (field == "coeff") c.coeff = v;
        else if (field == "margin_buffer") c.margin_buffer = v;
        else c.longest_valid_segment_length = v;
      }
      return true;
    }
  }
  if (!num) return false;
  if (k == "ik_random_seeds") p.ik_random_seeds = static_cast<int>(v);
  else if (k == "ik_max_prev_seeds") p.ik_max_prev_seeds = static_cast<int>(v);
  else if (k == "ik_pos_tol") p.ik_pos_tol = v;
  else if (k == "ik_rot_tol") p.ik_rot_tol = v;
  else if (k == "ik_eps") p.ik_eps = v;
  else if (k == "ik_max_iterations") p.ik_max_iterations = static_cast<int>(v);
  else if (k == "start_pos_tol") p.start_pos_tol = v;
  else if (k == "start_rot_tol") p.start_rot_tol = v;
  else if (k == "result_pos_tol") p.result_pos_tol = v;
  else if (k == "result_rot_tol") p.result_rot_tol = v;
  else if (k == "cart_coeff") p.cart_coeff = v;
  else if (k == "collision_cost") p.collision_cost = v != 0;
  else if (k == "collision_constraint") p.collision_constraint = v != 0;
  else if (k == "smooth_velocities") p.smooth_velocities = v != 0;
  else if (k == "smooth_accelerations") p.smooth_accelerations = v != 0;
  else if (k == "smooth_jerks") p.smooth_jerks = v != 0;
  else if (k == "velocity_coeff") p.velocity_coeff = v;
  else if (k == "acceleration_coeff") p.acceleration_coeff = v;
  else if (k == "jerk_coeff") p.jerk_coeff = v;
  else if (k == "joint_waypoint_coeff") p.joint_waypoint_coeff = v;
  else if (k == "check_longest_valid_segment_length") p.check_longest_valid_segment_length = v;
  // sco::BasicTrustRegionSQPParameters
  else if (k == "improve_ratio_threshold") p.opt.improve_ratio_threshold = v;
  else if (k == "min_trust_box_size") p.opt.min_trust_box_size = v;
  else if (k == "min_approx_improve") p.opt.min_approx_improve = v;
  else if (k == "min_approx_improve_frac") p.opt.min_approx_improve_frac = v;
  else if (k == "max_iter") p.opt.max_iter = static_cast<int>(v);
  else if (k == "trust_shrink_ratio") p.opt.trust_shrink_ratio = v;
  else if (k == "trust_expand_ratio") p.opt.trust_expand_ratio = v;
  else if (k == "cnt_tolerance") p.opt.cnt_tolerance = v;
  else if (k == "max_merit_coeff_increases") p.opt.max_merit_coeff_increases = v;
  else if (k == "max_qp_solver_failures") p.opt.max_qp_solver_failures = static_cast<int>(v);
  else if (k == "merit_coeff_increase_ratio") p.opt.merit_coeff_increase_ratio = v;
  else if (k == "max_time") p.opt.max_time = v;
  else if (k == "initial_merit_error_coeff") p.opt.initial_merit_error_coeff = v;
  else if (k == "inflate_constraints_individually") p.opt.inflate_constraints_individually = v != 0;
  else if (k == "trust_box_size") p.opt.trust_box_size = v;
  else if (k == "num_threads") p.opt.num_threads = static_cast<int>(v);
  // OSQP settings that trajopt_sco sets itself
  else if (k == "osqp_eps_abs") p.osqp.settings.eps_abs = v;
  else if (k == "osqp_eps_rel") p.osqp.settings.eps_rel = v;
  else if (k == "osqp_max_iter") p.osqp.settings.max_iter = static_cast<decltype(p.osqp.settings.max_iter)>(v);
  else if (k == "osqp_polishing") p.osqp.settings.polishing = static_cast<decltype(p.osqp.settings.polishing)>(v);
  else if (k == "osqp_adaptive_rho") p.osqp.settings.adaptive_rho = static_cast<decltype(p.osqp.settings.adaptive_rho)>(v);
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

static double pos_err(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b) { return (a.translation() - b.translation()).norm(); }
static double rot_err(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b)
{
  return std::abs(Eigen::AngleAxisd(Eigen::Matrix3d(a.linear().transpose() * b.linear())).angle());
}

static std::string slurp(const std::string& path)
{
  std::ifstream f(path);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}

static tc::CollisionEvaluatorType evaluator(const std::string& s)
{
  if (s == "LVS_DISCRETE") return tc::CollisionEvaluatorType::LVS_DISCRETE;
  if (s == "CONTINUOUS") return tc::CollisionEvaluatorType::CONTINUOUS;
  if (s == "LVS_CONTINUOUS") return tc::CollisionEvaluatorType::LVS_CONTINUOUS;
  return tc::CollisionEvaluatorType::DISCRETE;
}

// Contacts closer than the manager's margin at one configuration: how many, and the smallest distance.
static std::pair<long, double> contacts_at(tc::DiscreteContactManager& mgr, const tsg::StateSolver& solver,
                                           const std::vector<std::string>& joints, const Eigen::VectorXd& q)
{
  mgr.setCollisionObjectsTransform(solver.getState(joints, q).link_transforms);
  tc::ContactResultMap res;
  mgr.contactTest(res, tc::ContactRequest(tc::ContactTestType::ALL));
  tc::ContactResultVector v;
  res.flattenMoveResults(v);
  double d = 1e30;
  for (const auto& c : v) d = std::min(d, c.distance);
  return { static_cast<long>(v.size()), d };
}

// One rung of the ladder: the joint configurations found for one tool pose.
class RungSampler : public descartes_light::WaypointSampler<double>
{
public:
  explicit RungSampler(std::vector<Eigen::VectorXd> q) : q_(std::move(q)) {}
  std::vector<descartes_light::StateSample<double>> sample() const override
  {
    std::vector<descartes_light::StateSample<double>> out;
    out.reserve(q_.size());
    for (const auto& q : q_)
    {
      descartes_light::State<double>::ConstPtr s = std::make_shared<descartes_light::State<double>>(q);
      out.emplace_back(s, 0.0);
    }
    return out;
  }

private:
  std::vector<Eigen::VectorXd> q_;
};

int main(int argc, char** argv)
{
  // Keep stdout for the protocol: the libraries' own prints (OSQP, trajopt's logger) go to stderr.
  FILE* proto = fdopen(dup(STDOUT_FILENO), "w");
  dup2(STDERR_FILENO, STDOUT_FILENO);
  auto say = [&](const std::string& s) { fputs((s + "\n").c_str(), proto); fflush(proto); };
  if (argc < 5)
  {
    std::cerr << "usage: descartes_driver ROBOT.urdf ROBOT.srdf GROUP TIP_LINK" << std::endl;
    return 2;
  }
  console_bridge::setLogLevel(console_bridge::CONSOLE_BRIDGE_LOG_ERROR);
  trajopt_common::gLogLevel = trajopt_common::LevelError;
  const std::string group = argv[3], tip = argv[4];

  auto env = std::make_shared<te::Environment>();
  try
  {
    auto locator = std::make_shared<tesseract::common::GeneralResourceLocator>();
    if (!env->init(slurp(argv[1]), slurp(argv[2]), locator)) throw std::runtime_error("Environment::init returned false");
    // Bullet for both contact managers (what tesseract's own contact_manager_plugins.yaml selects)
    tesseract::common::ContactManagersPluginInfo cm;
    cm.search_libraries.push_back("tesseract_collision_bullet_factories");
    cm.discrete_plugin_infos.default_plugin = "BulletDiscreteBVHManager";
    cm.discrete_plugin_infos.plugins["BulletDiscreteBVHManager"].class_name = "BulletDiscreteBVHManagerFactory";
    cm.continuous_plugin_infos.default_plugin = "BulletCastBVHManager";
    cm.continuous_plugin_infos.plugins["BulletCastBVHManager"].class_name = "BulletCastBVHManagerFactory";
    if (!env->applyCommand(std::make_shared<te::AddContactManagersPluginInfoCommand>(cm)))
      throw std::runtime_error("could not register the Bullet contact managers");
    if (!env->getDiscreteContactManager()) throw std::runtime_error("no discrete contact manager");
  }
  catch (const std::exception& e)
  {
    std::string why = e.what();
    try { std::rethrow_if_nested(e); } catch (const std::exception& n) { why += std::string(" / ") + n.what(); } catch (...) {}
    for (auto& c : why) if (c == '\n') c = ' ';
    say("fail could not load the robot: " + why);
    return 2;
  }
  const std::vector<std::string> robot_links = env->getLinkNames();          // before any obstacle is added
  const std::string root = env->getRootLinkName();
  tk::JointGroup::ConstPtr kin;
  try { kin = env->getJointGroup(group); } catch (const std::exception& e) { say(std::string("fail no group ") + group + ": " + e.what()); return 2; }
  const std::vector<std::string> joints = kin->getJointNames();
  const Eigen::Index dof = static_cast<Eigen::Index>(joints.size());
  const Eigen::MatrixX2d lim = kin->getLimits().joint_limits;
  if (std::find(robot_links.begin(), robot_links.end(), tip) == robot_links.end()) { say("fail no link " + tip); return 2; }

  Params params;
  // Numerical IK: the KDL chain from the root link to the tip link. Its joints must be the group's joints.
  std::unique_ptr<tk::KDLInvKinChainLMA> ik;
  std::vector<Eigen::Index> ik_of_group;             // ik_of_group[j]: index in the chain of the group's joint j
  double ik_eps_built = -1; int ik_iter_built = -1;
  auto build_ik = [&]() {
    if (ik && ik_eps_built == params.ik_eps && ik_iter_built == params.ik_max_iterations) return;
    tk::KDLInvKinChainLMA::Config cfg;
    cfg.eps = params.ik_eps;
    cfg.max_iterations = params.ik_max_iterations;
    ik = std::make_unique<tk::KDLInvKinChainLMA>(*env->getSceneGraph(), root, tip, cfg);
    ik_eps_built = params.ik_eps; ik_iter_built = params.ik_max_iterations;
    const std::vector<std::string> names = ik->getJointNames();
    if (static_cast<Eigen::Index>(names.size()) != dof) throw std::runtime_error("the chain " + root + " -> " + tip + " does not have the group's joints");
    ik_of_group.assign(static_cast<size_t>(dof), -1);
    for (Eigen::Index j = 0; j < dof; ++j)
    {
      const auto it = std::find(names.begin(), names.end(), joints[static_cast<size_t>(j)]);
      if (it == names.end()) throw std::runtime_error("the chain " + root + " -> " + tip + " lacks the group's joint " + joints[static_cast<size_t>(j)]);
      ik_of_group[static_cast<size_t>(j)] = it - names.begin();
    }
  };
  try { build_ik(); } catch (const std::exception& e) { say(std::string("fail no kinematic chain: ") + e.what()); return 2; }
  auto fk = [&](const Eigen::VectorXd& q) -> Eigen::Isometry3d { return kin->calcFwdKin(q).at(tip); };
  {
    std::string r = "ready";
    for (const auto& j : joints) r += " " + j;
    say(r);
  }

  int n_obstacles = 0;
  bool have_scene = false;
  std::unique_ptr<tc::DiscreteContactManager> check_mgr;
  std::unique_ptr<tsg::StateSolver> check_solver;
  auto ensure_check = [&]() {
    if (check_mgr) return;
    check_mgr = env->getDiscreteContactManager();
    check_mgr->setActiveCollisionObjects(robot_links);
    check_solver = env->getStateSolver();
  };
  std::string line;
  while (std::getline(std::cin, line))
  {
    std::istringstream in(line);
    std::string cmd;
    in >> cmd;
    if (cmd == "quit") break;
    try
    {
      if (cmd == "version")
      {
        std::string v = slurp("/opt/trajopt/DESCARTES_VERSIONS");
        for (auto& c : v) if (c == '\n') c = ';';
        say("ok " + v);
      }
      else if (cmd == "info")
      {
        std::ostringstream o;
        o.precision(12);
        o << "ok default_margin=" << env->getCollisionMarginData().getDefaultCollisionMargin()
          << " discrete_manager=" << env->getDiscreteContactManager()->getName() << " ik=" << ik->getSolverName()
          << " root=" << root << " tip=" << tip << " robot_links=" << robot_links.size() << " obstacles=" << n_obstacles << " lower=";
        for (Eigen::Index i = 0; i < dof; ++i) o << (i ? "," : "") << lim(i, 0);
        o << " upper=";
        for (Eigen::Index i = 0; i < dof; ++i) o << (i ? "," : "") << lim(i, 1);
        say(o.str());
      }
      else if (cmd == "param")
      {
        std::string k, v;
        in >> k >> v;
        say(set_param(params, k, v) ? "ok" : "fail unknown parameter or value: " + k + " " + v);
      }
      else if (cmd == "scene")
      {
        int n = 0;
        in >> n;
        std::vector<std::string> rows(static_cast<size_t>(n));
        for (auto& r : rows) std::getline(std::cin, r);
        check_mgr.reset(); check_solver.reset(); have_scene = false;
        for (int i = 0; i < n_obstacles; ++i)
          if (!env->applyCommand(std::make_shared<te::RemoveLinkCommand>("obstacle" + std::to_string(i))))
            throw std::runtime_error("could not remove an obstacle");
        n_obstacles = 0;
        for (int i = 0; i < n; ++i)
        {
          std::istringstream o(rows[static_cast<size_t>(i)]);
          std::string kind; double px, py, pz, qx = 0, qy = 0, qz = 0, qw = 1;
          o >> kind;
          std::shared_ptr<const tesseract::geometry::Geometry> geom;
          if (kind == "box")
          {
            double sx, sy, sz;
            o >> px >> py >> pz >> qx >> qy >> qz >> qw >> sx >> sy >> sz;
            geom = std::make_shared<tesseract::geometry::Box>(sx, sy, sz);
          }
          else if (kind == "sphere")
          {
            double r;
            o >> px >> py >> pz >> r;
            geom = std::make_shared<tesseract::geometry::Sphere>(r);
          }
          else if (kind == "cylinder")
          {
            double r, l;
            o >> px >> py >> pz >> qx >> qy >> qz >> qw >> r >> l;
            geom = std::make_shared<tesseract::geometry::Cylinder>(r, l);
          }
          if (!geom || !o) throw std::runtime_error("bad obstacle line: " + rows[static_cast<size_t>(i)]);
          const std::string name = "obstacle" + std::to_string(i);
          tsg::Link link(name);
          auto col = std::make_shared<tsg::Collision>();
          col->name = name; col->origin = Eigen::Isometry3d::Identity(); col->geometry = geom;
          link.collision.push_back(col);
          tsg::Joint joint("joint_" + name);
          joint.type = tsg::JointType::FIXED;
          joint.parent_link_name = root; joint.child_link_name = name;
          joint.parent_to_joint_origin_transform = pose(px, py, pz, qx, qy, qz, qw);
          if (!env->applyCommand(std::make_shared<te::AddLinkCommand>(link, joint)))
            throw std::runtime_error("could not add " + name);
          ++n_obstacles;
        }
        have_scene = true;
        say("ok");
      }
      else if (cmd == "check")
      {
        double margin = 0;
        in >> margin;
        Eigen::VectorXd q(dof);
        for (Eigen::Index i = 0; i < dof; ++i) in >> q(i);
        if (!in) throw std::runtime_error("check needs MARGIN and one value per joint");
        ensure_check();
        check_mgr->setCollisionMarginData(tc::CollisionMarginData(margin));
        const auto r = contacts_at(*check_mgr, *check_solver, joints, q);
        std::ostringstream o;
        o.precision(12);
        o << "ok " << r.first << " " << r.second;
        say(o.str());
      }
      else if (cmd == "fk")
      {
        Eigen::VectorXd q(dof);
        for (Eigen::Index i = 0; i < dof; ++i) in >> q(i);
        if (!in) throw std::runtime_error("fk needs one value per joint");
        const Eigen::Isometry3d T = fk(q);
        const Eigen::Quaterniond r(T.linear());
        std::ostringstream o;
        o.precision(17);
        o << "ok " << T.translation().x() << " " << T.translation().y() << " " << T.translation().z() << " "
          << r.x() << " " << r.y() << " " << r.z() << " " << r.w();
        say(o.str());
      }
      else if (cmd == "path")
      {
        Eigen::VectorXd s(dof);
        for (Eigen::Index i = 0; i < dof; ++i) in >> s(i);
        int K = 0;
        in >> K;
        const bool head_ok = static_cast<bool>(in) && K >= 0;
        // read the K pose lines before anything can fail, so that the protocol stays in step
        std::vector<Eigen::Isometry3d, Eigen::aligned_allocator<Eigen::Isometry3d>> poses;
        bool poses_ok = true;
        for (int i = 0; head_ok && i < K; ++i)
        {
          std::string row;
          if (!std::getline(std::cin, row)) { poses_ok = false; break; }
          std::istringstream r(row);
          double px, py, pz, qx, qy, qz, qw;
          r >> px >> py >> pz >> qx >> qy >> qz >> qw;
          if (!r || std::abs(Eigen::Vector4d(qx, qy, qz, qw).norm() - 1.0) > 1e-3) poses_ok = false;
          else poses.push_back(pose(px, py, pz, qx, qy, qz, qw));
        }
        if (!head_ok) { say("fail path needs one start value per joint and the number of poses"); continue; }
        if (!poses_ok) { say("fail bad pose line (need px py pz qx qy qz qw with a unit quaternion)"); continue; }
        if (!have_scene) { say("fail no scene"); continue; }
        if (K < 2) { say("fail a path needs at least 2 poses"); continue; }
        for (Eigen::Index j = 0; j < dof; ++j)
          if (s(j) < lim(j, 0) - 1e-9 || s(j) > lim(j, 1) + 1e-9) { poses_ok = false; }
        if (!poses_ok) { say("fail the start state is outside the joint limits"); continue; }
        auto secs = [](auto a, auto b) { return std::chrono::duration<double>(b - a).count(); };
        const auto t0 = std::chrono::steady_clock::now();
        build_ik();
        ensure_check();
        check_mgr->setCollisionMarginData(tc::CollisionMarginData(0.0));

        // ---- Stage 1: Descartes ----
        {
          const Eigen::Isometry3d T0 = fk(s);
          const double pe = pos_err(T0, poses[0]), re = rot_err(T0, poses[0]);
          if (pe > params.start_pos_tol || re > params.start_rot_tol)
          {
            std::ostringstream o;
            o << "fail the first pose is not the start state's tip pose: off by " << pe << " m, " << re << " rad";
            say(o.str());
            continue;
          }
          const auto c = contacts_at(*check_mgr, *check_solver, joints, s);
          if (c.first > 0)
          {
            std::ostringstream o;
            o << "fail Descartes: the start state collides (" << c.first << " contacts, deepest " << c.second << " m)";
            say(o.str());
            continue;
          }
        }
        const double two_pi = 2.0 * M_PI;
        std::mt19937_64 rng(20240229);
        std::uniform_real_distribution<double> unit(0.0, 1.0);
        // IK of pose T from one seed; false when KDL fails, the solution leaves the limits or misses the pose
        auto solve = [&](const Eigen::Isometry3d& T, const Eigen::VectorXd& seed, Eigen::VectorXd& q) -> bool {
          Eigen::VectorXd seed_ik(dof);
          for (Eigen::Index j = 0; j < dof; ++j) seed_ik(ik_of_group[static_cast<size_t>(j)]) = seed(j);
          tk::IKSolutions sols;
          tesseract::common::TransformMap target;
          target[tip] = T;
          ik->calcInvKin(sols, target, seed_ik);
          if (sols.empty()) return false;
          q.resize(dof);
          for (Eigen::Index j = 0; j < dof; ++j)
          {
            double v = sols[0](ik_of_group[static_cast<size_t>(j)]);
            if (!std::isfinite(v)) return false;
            v -= two_pi * std::round((v - seed(j)) / two_pi);          // the copy nearest the seed (revolute joints)
            if (v < lim(j, 0)) v += two_pi;
            if (v > lim(j, 1)) v -= two_pi;
            if (v < lim(j, 0) - 1e-9 || v > lim(j, 1) + 1e-9) return false;
            q(j) = std::min(std::max(v, lim(j, 0)), lim(j, 1));
          }
          const Eigen::Isometry3d Tq = fk(q);
          return pos_err(Tq, T) <= params.ik_pos_tol && rot_err(Tq, T) <= params.ik_rot_tol;
        };
        std::vector<std::vector<Eigen::VectorXd>> rungs(static_cast<size_t>(K));
        rungs[0] = { s };
        long ik_calls = 0, ik_solved = 0, vertices = 1, discarded_colliding = 0;
        size_t min_rung = std::numeric_limits<size_t>::max(), max_rung = 0;
        std::string failed;
        for (int i = 1; i < K && failed.empty(); ++i)
        {
          const auto& prev = rungs[static_cast<size_t>(i - 1)];
          std::vector<Eigen::VectorXd> seeds(prev.begin(), prev.begin() + static_cast<long>(std::min(prev.size(), static_cast<size_t>(std::max(params.ik_max_prev_seeds, 1)))));
          seeds.push_back(s);
          for (int r = 0; r < params.ik_random_seeds; ++r)
          {
            Eigen::VectorXd q(dof);
            for (Eigen::Index j = 0; j < dof; ++j) q(j) = lim(j, 0) + unit(rng) * (lim(j, 1) - lim(j, 0));
            seeds.push_back(q);
          }
          std::vector<Eigen::VectorXd> unique;                    // distinct IK solutions, colliding ones included
          auto& rung = rungs[static_cast<size_t>(i)];
          long colliding = 0;
          for (const auto& seed : seeds)
          {
            Eigen::VectorXd q;
            ++ik_calls;
            if (!solve(poses[static_cast<size_t>(i)], seed, q)) continue;
            ++ik_solved;
            bool dup = false;
            for (const auto& u : unique) if ((u - q).cwiseAbs().maxCoeff() < 1e-3) { dup = true; break; }
            if (dup) continue;
            unique.push_back(q);
            if (contacts_at(*check_mgr, *check_solver, joints, q).first > 0) { ++colliding; continue; }
            rung.push_back(q);
          }
          discarded_colliding += colliding;
          if (rung.empty())
          {
            std::ostringstream o;
            if (unique.empty()) o << "Descartes: no IK solution for rung " << i << " of " << K << " (" << seeds.size() << " seeds)";
            else o << "Descartes: every IK solution for rung " << i << " of " << K << " collides (" << unique.size() << " solutions)";
            failed = o.str();
          }
          vertices += static_cast<long>(rung.size());
          min_rung = std::min(min_rung, rung.size()); max_rung = std::max(max_rung, rung.size());
        }
        if (!failed.empty()) { say("fail " + failed); continue; }
        const auto t1 = std::chrono::steady_clock::now();
        tesseract::common::TrajArray seed_traj(K, dof);
        double descartes_cost = 0;
        try
        {
          std::vector<descartes_light::WaypointSampler<double>::ConstPtr> samplers;
          for (const auto& r : rungs) samplers.push_back(std::make_shared<const RungSampler>(r));
          descartes_light::EdgeEvaluator<double>::ConstPtr edge = std::make_shared<const descartes_light::EuclideanDistanceEdgeEvaluator<double>>();
          descartes_light::LadderGraphSolver<double> solver(1);
          const descartes_light::BuildStatus built = solver.build(samplers, { edge }, {});
          if (!built)
          {
            std::ostringstream o;
            o << "Descartes: the ladder graph could not be built (" << built.failed_vertices.size() << " rungs without a vertex, "
              << built.failed_edges.size() << " rungs without an edge)";
            failed = o.str();
          }
          else
          {
            const descartes_light::SearchResult<double> found = solver.search();
            if (static_cast<int>(found.trajectory.size()) != K) failed = "Descartes: the ladder graph search returned a path of the wrong length";
            else
            {
              for (int i = 0; i < K; ++i) seed_traj.row(i) = found.trajectory[static_cast<size_t>(i)]->values.transpose();
              descartes_cost = found.cost;
            }
          }
        }
        catch (const std::exception& e)
        {
          failed = std::string("Descartes: the ladder graph has no path (") + e.what() + ")";
        }
        if (!failed.empty()) { say("fail " + failed); continue; }
        if ((seed_traj.row(0).transpose() - s).cwiseAbs().maxCoeff() > 0) { say("fail Descartes: the path does not begin at the start state"); continue; }
        const auto t2 = std::chrono::steady_clock::now();
        double seed_max_step = 0, seed_pos = 0, seed_rot = 0;
        for (int i = 0; i < K; ++i)
        {
          const Eigen::Isometry3d T = fk(seed_traj.row(i).transpose());
          seed_pos = std::max(seed_pos, pos_err(T, poses[static_cast<size_t>(i)]));
          seed_rot = std::max(seed_rot, rot_err(T, poses[static_cast<size_t>(i)]));
          if (i) seed_max_step = std::max(seed_max_step, (seed_traj.row(i) - seed_traj.row(i - 1)).cwiseAbs().maxCoeff());
        }

        // ---- Stage 2: TrajOpt ----
        trajopt::ProblemConstructionInfo pci(env);
        pci.kin = kin;
        pci.basic_info.n_steps = K;
        pci.basic_info.manip = group;
        pci.basic_info.use_time = false;
        pci.basic_info.fixed_timesteps = { 0 };
        pci.basic_info.convex_solver = sco::ModelType::OSQP;
        pci.basic_info.convex_solver_config = std::make_shared<sco::OSQPModelConfig>(params.osqp);
        pci.opt_info = params.opt;
        pci.init_info.type = trajopt::InitInfo::GIVEN_TRAJ;
        pci.init_info.data = seed_traj;
        const std::vector<int> fixed = { 0 };
        {
          auto jp = std::make_shared<trajopt::JointPosTermInfo>();
          jp->coeffs = std::vector<double>(static_cast<size_t>(dof), params.joint_waypoint_coeff);
          jp->targets = std::vector<double>(s.data(), s.data() + s.size());
          jp->first_step = jp->last_step = 0;
          jp->name = "joint_waypoint_0";
          jp->term_type = trajopt::TermType::TT_CNT;
          pci.cnt_infos.push_back(jp);
        }
        for (int i = 1; i < K; ++i)
        {
          auto cp = std::make_shared<trajopt::CartPoseTermInfo>();
          cp->term_type = trajopt::TermType::TT_CNT;
          cp->name = "cartesian_waypoint_" + std::to_string(i);
          cp->timestep = i;
          cp->source_frame = tip;
          cp->source_frame_offset = Eigen::Isometry3d::Identity();
          cp->target_frame = root;
          cp->target_frame_offset = poses[static_cast<size_t>(i)];
          cp->pos_coeffs = Eigen::Vector3d::Constant(params.cart_coeff);
          cp->rot_coeffs = Eigen::Vector3d::Constant(params.cart_coeff);
          cp->lower_tolerance = Eigen::VectorXd::Zero(6);
          cp->upper_tolerance = Eigen::VectorXd::Zero(6);
          pci.cnt_infos.push_back(cp);
        }
        auto collision = [&](trajopt::TermType type, const Params::Collision& p) {
          trajopt_common::TrajOptCollisionConfig cc;
          cc.contact_manager_config = tc::ContactManagerConfig(p.margin);
          cc.collision_check_config.type = evaluator(p.evaluator);
          cc.collision_check_config.longest_valid_segment_length = p.longest_valid_segment_length;
          cc.collision_coeff_data = trajopt_common::CollisionCoeffData(p.coeff);
          cc.collision_margin_buffer = p.margin_buffer;
          auto c = std::make_shared<trajopt::CollisionTermInfo>();
          c->name = "collision"; c->term_type = type;
          c->first_step = 0; c->last_step = K - 1; c->fixed_steps = fixed; c->config = cc;
          return c;
        };
        if (params.collision_constraint) pci.cnt_infos.push_back(collision(trajopt::TermType::TT_CNT, params.collision[1]));
        if (params.collision_cost) pci.cost_infos.push_back(collision(trajopt::TermType::TT_COST, params.collision[0]));
        auto smooth = [&](std::shared_ptr<trajopt::TermInfo> base, std::vector<double>& coeffs, std::vector<double>& targets,
                          int& first, int& last, double coeff, const std::string& name) {
          coeffs = std::vector<double>(static_cast<size_t>(dof), coeff);
          targets = std::vector<double>(static_cast<size_t>(dof), 0.0);
          first = 0; last = K - 1;
          base->name = name; base->term_type = trajopt::TermType::TT_COST;
          pci.cost_infos.push_back(base);
        };
        if (params.smooth_velocities)
        {
          auto t = std::make_shared<trajopt::JointVelTermInfo>();
          smooth(t, t->coeffs, t->targets, t->first_step, t->last_step, params.velocity_coeff, "joint_vel_cost");
        }
        if (params.smooth_accelerations && K >= 3)
        {
          auto t = std::make_shared<trajopt::JointAccTermInfo>();
          smooth(t, t->coeffs, t->targets, t->first_step, t->last_step, params.acceleration_coeff, "joint_accel_cost");
        }
        if (params.smooth_jerks && K >= 5)
        {
          auto t = std::make_shared<trajopt::JointJerkTermInfo>();
          smooth(t, t->coeffs, t->targets, t->first_step, t->last_step, params.jerk_coeff, "joint_jerk_cost");
        }
        trajopt::TrajOptProb::Ptr prob = trajopt::ConstructProblem(pci);
        sco::BasicTrustRegionSQP opt(prob);
        opt.setParameters(pci.opt_info);
        opt.initialize(trajopt::trajToDblVec(prob->GetInitTraj()));
        opt.optimize();
        const auto t3 = std::chrono::steady_clock::now();
        tesseract::common::TrajArray traj = trajopt::getTraj(opt.x(), prob->GetVars());
        for (Eigen::Index i = 0; i < traj.rows(); ++i)                      // as TrajOptMotionPlanner: clamp to the limits
          for (Eigen::Index j = 0; j < dof; ++j) traj(i, j) = std::min(std::max(traj(i, j), lim(j, 0)), lim(j, 1));
        const auto& res = opt.results();
        double viol = 0;
        for (double v : res.cnt_viols) viol = std::max(viol, v);
        std::string status = sco::toString(res.status);
        for (auto& c : status) if (c == ' ') c = '_';

        // ---- The driver's own checks of the result ----
        double max_pos = 0, max_rot = 0, max_step = 0, moved = 0;
        for (int i = 0; i < K; ++i)
        {
          const Eigen::Isometry3d T = fk(traj.row(i).transpose());
          max_pos = std::max(max_pos, pos_err(T, poses[static_cast<size_t>(i)]));
          max_rot = std::max(max_rot, rot_err(T, poses[static_cast<size_t>(i)]));
          if (i) max_step = std::max(max_step, (traj.row(i) - traj.row(i - 1)).cwiseAbs().maxCoeff());
          moved = std::max(moved, (traj.row(i) - seed_traj.row(i)).cwiseAbs().maxCoeff());
        }
        const double start_err = (traj.row(0).transpose() - s).cwiseAbs().maxCoeff();
        long states_in_contact = 0;
        double states_min = 1e30;
        for (Eigen::Index i = 0; i < traj.rows(); ++i)
        {
          const auto r = contacts_at(*check_mgr, *check_solver, joints, traj.row(i).transpose());
          states_in_contact += r.first > 0;
          states_min = std::min(states_min, r.second);
        }
        tc::CollisionCheckConfig check;
        check.type = tc::CollisionEvaluatorType::LVS_DISCRETE;
        check.longest_valid_segment_length = params.check_longest_valid_segment_length;
        std::vector<tc::ContactResultMap> contacts;
        long lvs_contacts = 0;
        try
        {
          te::checkTrajectory(contacts, *check_mgr, *check_solver, joints, traj, check);
          for (const auto& c : contacts) lvs_contacts += c.count();
        }
        catch (const std::exception&)
        {
          lvs_contacts = -1;                                               // reported; the state check above stands
        }
        const auto t4 = std::chrono::steady_clock::now();

        std::ostringstream kv;
        kv.precision(12);
        kv << "descartes_s=" << secs(t0, t2) << " trajopt_s=" << secs(t2, t3) << " status=" << status
           << " max_pos_err=" << max_pos << " max_rot_err=" << max_rot
           << " ik_s=" << secs(t0, t1) << " graph_s=" << secs(t1, t2) << " check_s=" << secs(t3, t4)
           << " ik_calls=" << ik_calls << " ik_solved=" << ik_solved << " vertices=" << vertices
           << " min_rung=" << min_rung << " max_rung=" << max_rung << " ik_discarded_colliding=" << discarded_colliding
           << " descartes_cost=" << descartes_cost << " descartes_max_pos_err=" << seed_pos << " descartes_max_rot_err=" << seed_rot
           << " descartes_max_joint_step=" << seed_max_step << " max_joint_step=" << max_step
           << " trajopt_max_joint_change=" << moved << " start_err=" << start_err
           << " qp_solves=" << res.n_qp_solves << " func_evals=" << res.n_func_evals << " cost=" << res.total_cost
           << " max_cnt_viol=" << viol << " states_in_contact=" << states_in_contact
           << " states_min_distance=" << states_min << " lvs_contacts=" << lvs_contacts;
        if (status != "OPT_CONVERGED") { say("fail TrajOpt did not converge: " + status + " " + kv.str()); continue; }
        if (states_in_contact > 0 || lvs_contacts != 0)
        {
          say("fail result collides: " + std::to_string(states_in_contact) + " states in contact, " + std::to_string(lvs_contacts) +
              " contacts between states " + kv.str());
          continue;
        }
        if (max_pos > params.result_pos_tol || max_rot > params.result_rot_tol || start_err > 1e-9)
        {
          say("fail result misses the path: " + kv.str());
          continue;
        }
        std::ostringstream o;
        o.precision(17);
        o << "ok " << K << " " << kv.str() << "\n";
        for (Eigen::Index i = 0; i < traj.rows(); ++i)
        {
          for (Eigen::Index j = 0; j < dof; ++j) o << (j ? " " : "") << traj(i, j);
          o << "\n";
        }
        fputs(o.str().c_str(), proto);
        fflush(proto);
      }
      else if (!cmd.empty())
        say("fail unknown command " + cmd);
    }
    catch (const std::exception& e)
    {
      std::string why = e.what();
      for (auto& c : why) if (c == '\n') c = ' ';
      say("fail exception: " + why);
    }
  }
  return 0;
}
