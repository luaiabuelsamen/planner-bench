// TrajOpt (tesseract-robotics/trajopt, the trajopt_sco SQP with OSQP) as a process that reads requests on stdin and
// answers on stdout. It links the tesseract and trajopt libraries directly: no ROS node, no tesseract_planning.
// Used by planner_bench/planners/trajopt_planner.py; runs inside the image built by scripts/build/build_trajopt.sh.
//
//   trajopt_driver ROBOT.urdf ROBOT.srdf GROUP
//   stdin, one command per line:
//     version                                  the pinned sources (/opt/trajopt/VERSIONS)
//     info                                     what the environment was built with (margin, contact managers, links)
//     param NAME VALUE                         see set_param below (collision_X sets X for the collision cost and
//                                              the constraint; collision_cost_X / collision_constraint_X for one)
//     scene N                                  followed by N obstacle lines:
//        box px py pz qx qy qz qw sx sy sz        (full sizes)
//        sphere px py pz r
//        cylinder px py pz qx qy qz qw r length
//     check MARGIN q1..qn                      tesseract's discrete contact test at one configuration, every robot
//                                              link against the obstacles and against the robot (minus the SRDF pairs)
//     plan s1..sn g1..gn                       joint-space start and goal, in the group's joint order
//     quit                                     (end of input does the same)
//   stdout (protocol lines only; everything the libraries print goes to stderr):
//     "ready JOINT..." once; "ok ..." or "fail REASON" per command.
//     check: "ok CONTACTS MIN_DISTANCE"        contacts closer than MARGIN; MIN_DISTANCE is 1e30 with none
//     plan:  "ok N key=value ..." then N lines "q v1..vn". The optimiser's status is one of the keys: the caller
//            decides what counts as a failure.
//
// The problem is built the way tesseract_planning's TrajOptMotionPlanner builds a joint-to-joint freespace move with
// its default profiles (see trajopt_planner.py for the source of every value): start and goal are fixed timesteps
// with a joint position constraint, the seed is the straight joint-space line, one collision term as a cost and one
// as a constraint, joint velocity/acceleration/jerk costs with target 0, joint limits from the URDF.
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
#include <console_bridge/console.h>

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>

namespace tc = tesseract::collision;
namespace te = tesseract::environment;
namespace tsg = tesseract::scene_graph;

struct Params
{
  int n_states = 11;
  bool collision_cost = true, collision_constraint = true;
  // One of these per collision term: [0] the cost, [1] the constraint (TrajOptDefaultCompositeProfile has one
  // TrajOptCollisionConfig for each). `collision_X` sets both, `collision_cost_X` / `collision_constraint_X` one.
  struct Collision
  {
    double margin = std::numeric_limits<double>::quiet_NaN();           // NaN: not set, the environment's margin applies
    double coeff = 1.0, margin_buffer = 0.01, longest_valid_segment_length = 0.005;
    std::string evaluator = "DISCRETE";
  };
  Collision collision[2];
  bool smooth_velocities = true, smooth_accelerations = true, smooth_jerks = true;
  double velocity_coeff = 5.0, acceleration_coeff = 1.0, jerk_coeff = 1.0, joint_waypoint_coeff = 5.0;
  double check_longest_valid_segment_length = 0.05;
  sco::BasicTrustRegionSQPParameters opt;
  sco::OSQPModelConfig osqp;                                            // trajopt_sco's OSQP settings
};

static bool set_param(Params& p, const std::string& k, const std::string& s)
{
  double v = 0;
  const bool num = static_cast<bool>(std::istringstream(s) >> v);
  // collision settings: for both terms, or for the cost or the constraint alone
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
        else if (field == "margin" && s == "default") c.margin = std::numeric_limits<double>::quiet_NaN();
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
  if (k == "n_states") p.n_states = static_cast<int>(v);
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

int main(int argc, char** argv)
{
  // Keep stdout for the protocol: the libraries' own prints (OSQP, trajopt's logger) go to stderr.
  FILE* proto = fdopen(dup(STDOUT_FILENO), "w");
  dup2(STDERR_FILENO, STDOUT_FILENO);
  auto say = [&](const std::string& s) { fputs((s + "\n").c_str(), proto); fflush(proto); };
  if (argc < 4)
  {
    std::cerr << "usage: trajopt_driver ROBOT.urdf ROBOT.srdf GROUP" << std::endl;
    return 2;
  }
  console_bridge::setLogLevel(console_bridge::CONSOLE_BRIDGE_LOG_ERROR);
  trajopt_common::gLogLevel = trajopt_common::LevelError;
  const std::string group = argv[3];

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
  tesseract::kinematics::JointGroup::ConstPtr kin;
  try { kin = env->getJointGroup(group); } catch (const std::exception& e) { say(std::string("fail no group ") + group + ": " + e.what()); return 2; }
  const std::vector<std::string> joints = kin->getJointNames();
  const Eigen::Index dof = static_cast<Eigen::Index>(joints.size());
  {
    std::string r = "ready";
    for (const auto& j : joints) r += " " + j;
    say(r);
  }

  Params params;
  int n_obstacles = 0;
  bool have_scene = false;
  std::unique_ptr<tc::DiscreteContactManager> check_mgr;
  std::unique_ptr<tsg::StateSolver> check_solver;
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
        std::string v = slurp("/opt/trajopt/VERSIONS");
        for (auto& c : v) if (c == '\n') c = ';';
        say("ok " + v);
      }
      else if (cmd == "info")
      {
        const auto lim = kin->getLimits().joint_limits;
        std::ostringstream o;
        o.precision(12);
        o << "ok default_margin=" << env->getCollisionMarginData().getDefaultCollisionMargin()
          << " max_margin=" << env->getCollisionMarginData().getMaxCollisionMargin()
          << " discrete_manager=" << env->getDiscreteContactManager()->getName()
          << " robot_links=" << robot_links.size() << " group_active_links=" << kin->getActiveLinkNames().size()
          << " obstacles=" << n_obstacles << " lower=";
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
          joint.parent_link_name = env->getRootLinkName(); joint.child_link_name = name;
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
        if (!check_mgr)
        {
          check_mgr = env->getDiscreteContactManager();
          check_mgr->setActiveCollisionObjects(robot_links);
          check_solver = env->getStateSolver();
        }
        check_mgr->setCollisionMarginData(tc::CollisionMarginData(margin));
        const auto r = contacts_at(*check_mgr, *check_solver, joints, q);
        std::ostringstream o;
        o.precision(12);
        o << "ok " << r.first << " " << r.second;
        say(o.str());
      }
      else if (cmd == "plan")
      {
        if (!have_scene) { say("fail no scene"); continue; }
        Eigen::VectorXd s(dof), g(dof);
        for (Eigen::Index i = 0; i < dof; ++i) in >> s(i);
        for (Eigen::Index i = 0; i < dof; ++i) in >> g(i);
        if (!in) throw std::runtime_error("plan needs a start and a goal value per joint");
        const int N = params.n_states;
        if (N < 5) throw std::runtime_error("n_states must be at least 5 (the jerk cost needs five states)");
        const auto t0 = std::chrono::steady_clock::now();

        trajopt::ProblemConstructionInfo pci(env);
        pci.kin = kin;
        pci.basic_info.n_steps = N;
        pci.basic_info.manip = group;
        pci.basic_info.use_time = false;
        pci.basic_info.fixed_timesteps = { 0, N - 1 };
        pci.basic_info.convex_solver = sco::ModelType::OSQP;
        pci.basic_info.convex_solver_config = std::make_shared<sco::OSQPModelConfig>(params.osqp);
        pci.opt_info = params.opt;
        pci.init_info.type = trajopt::InitInfo::GIVEN_TRAJ;
        pci.init_info.data.resize(N, dof);
        for (int i = 0; i < N; ++i) pci.init_info.data.row(i) = (s + (g - s) * (static_cast<double>(i) / (N - 1))).transpose();

        const std::vector<int> fixed = { 0, N - 1 };
        auto waypoint = [&](const Eigen::VectorXd& q, int index) {
          auto jp = std::make_shared<trajopt::JointPosTermInfo>();
          jp->coeffs = std::vector<double>(static_cast<size_t>(dof), params.joint_waypoint_coeff);
          jp->targets = std::vector<double>(q.data(), q.data() + q.size());
          jp->first_step = jp->last_step = index;
          jp->name = "joint_waypoint_" + std::to_string(index);
          jp->term_type = trajopt::TermType::TT_CNT;
          pci.cnt_infos.push_back(jp);
        };
        waypoint(s, 0);
        waypoint(g, N - 1);

        auto collision = [&](trajopt::TermType type, const Params::Collision& p) {
          trajopt_common::TrajOptCollisionConfig cc;
          if (!std::isnan(p.margin)) cc.contact_manager_config = tc::ContactManagerConfig(p.margin);
          cc.collision_check_config.type = evaluator(p.evaluator);
          cc.collision_check_config.longest_valid_segment_length = p.longest_valid_segment_length;
          cc.collision_coeff_data = trajopt_common::CollisionCoeffData(p.coeff);
          cc.collision_margin_buffer = p.margin_buffer;
          auto c = std::make_shared<trajopt::CollisionTermInfo>();
          c->name = "collision"; c->term_type = type;
          c->first_step = 0; c->last_step = N - 1; c->fixed_steps = fixed; c->config = cc;
          return c;
        };
        if (params.collision_constraint) pci.cnt_infos.push_back(collision(trajopt::TermType::TT_CNT, params.collision[1]));
        if (params.collision_cost) pci.cost_infos.push_back(collision(trajopt::TermType::TT_COST, params.collision[0]));
        auto smooth = [&](std::shared_ptr<trajopt::TermInfo> base, std::vector<double>& coeffs, std::vector<double>& targets,
                          int& first, int& last, double coeff, const std::string& name) {
          coeffs = std::vector<double>(static_cast<size_t>(dof), coeff);
          targets = std::vector<double>(static_cast<size_t>(dof), 0.0);
          first = 0; last = N - 1;
          base->name = name; base->term_type = trajopt::TermType::TT_COST;
          pci.cost_infos.push_back(base);
        };
        if (params.smooth_velocities)
        {
          auto t = std::make_shared<trajopt::JointVelTermInfo>();
          smooth(t, t->coeffs, t->targets, t->first_step, t->last_step, params.velocity_coeff, "joint_vel_cost");
        }
        if (params.smooth_accelerations)
        {
          auto t = std::make_shared<trajopt::JointAccTermInfo>();
          smooth(t, t->coeffs, t->targets, t->first_step, t->last_step, params.acceleration_coeff, "joint_accel_cost");
        }
        if (params.smooth_jerks)
        {
          auto t = std::make_shared<trajopt::JointJerkTermInfo>();
          smooth(t, t->coeffs, t->targets, t->first_step, t->last_step, params.jerk_coeff, "joint_jerk_cost");
        }

        trajopt::TrajOptProb::Ptr prob = trajopt::ConstructProblem(pci);
        const auto t1 = std::chrono::steady_clock::now();
        sco::BasicTrustRegionSQP opt(prob);
        opt.setParameters(pci.opt_info);
        opt.initialize(trajopt::trajToDblVec(prob->GetInitTraj()));
        opt.optimize();
        const auto t2 = std::chrono::steady_clock::now();
        tesseract::common::TrajArray traj = trajopt::getTraj(opt.x(), prob->GetVars());
        const Eigen::MatrixX2d lim = kin->getLimits().joint_limits;      // as TrajOptMotionPlanner: clamp to the limits
        for (Eigen::Index i = 0; i < traj.rows(); ++i)
          for (Eigen::Index j = 0; j < dof; ++j) traj(i, j) = std::min(std::max(traj(i, j), lim(j, 0)), lim(j, 1));
        const auto& res = opt.results();
        double viol = 0;
        for (double v : res.cnt_viols) viol = std::max(viol, v);

        // TrajOpt's own view of the result: tesseract's contact test with the collision constraint's margin,
        // (a) at the optimised states, (b) along the joint-space lines between them (LVS_DISCRETE, which is what
        // tesseract_planning's contact check task runs after a planner).
        const double set_margin = params.collision[params.collision_constraint ? 1 : 0].margin;   // the constraint's
        const double margin = std::isnan(set_margin) ? env->getCollisionMarginData().getDefaultCollisionMargin() : set_margin;
        auto mgr = env->getDiscreteContactManager();
        mgr->setActiveCollisionObjects(kin->getActiveLinkNames());
        mgr->setCollisionMarginData(tc::CollisionMarginData(margin));
        auto solver = env->getStateSolver();
        long states_in_contact = 0;
        double states_min = 1e30;
        for (Eigen::Index i = 0; i < traj.rows(); ++i)
        {
          const auto r = contacts_at(*mgr, *solver, joints, traj.row(i).transpose());
          states_in_contact += r.first > 0;
          states_min = std::min(states_min, r.second);
        }
        tc::CollisionCheckConfig check;
        check.type = tc::CollisionEvaluatorType::LVS_DISCRETE;
        check.longest_valid_segment_length = params.check_longest_valid_segment_length;
        std::vector<tc::ContactResultMap> contacts;
        te::checkTrajectory(contacts, *mgr, *solver, joints, traj, check);
        long lvs_contacts = 0;
        for (const auto& c : contacts) lvs_contacts += c.count();
        const auto t3 = std::chrono::steady_clock::now();
        auto secs = [](auto a, auto b) { return std::chrono::duration<double>(b - a).count(); };

        std::string status = sco::toString(res.status);
        for (auto& c : status) if (c == ' ') c = '_';
        std::ostringstream o;
        o.precision(12);
        o << "ok " << traj.rows() << " status=" << status << " construct_s=" << secs(t0, t1) << " optimize_s=" << secs(t1, t2)
          << " check_s=" << secs(t2, t3) << " qp_solves=" << res.n_qp_solves << " func_evals=" << res.n_func_evals
          << " cost=" << res.total_cost << " max_cnt_viol=" << viol << " margin=" << margin
          << " states_in_contact=" << states_in_contact << " states_min_distance=" << states_min
          << " lvs_contacts=" << lvs_contacts << "\n";
        for (Eigen::Index i = 0; i < traj.rows(); ++i)
        {
          o << "q";
          for (Eigen::Index j = 0; j < dof; ++j) o << " " << traj(i, j);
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
