// STOMP (the ros-industrial `stomp` library: stomp::Stomp + stomp::Task) as a process that reads requests on stdin and
// answers on stdout. Used by planner_bench/planners/stomp_planner.py, which runs it inside the Docker image built by
// scripts/build/build_stomp.sh. No ROS node, no MoveIt.
//
// The stomp library is only the optimiser. The task below (noise, cost, update filter) re-implements the task of
// MoveIt 2's stomp_moveit (moveit_planners/stomp on moveit2 main, 8c99e52: noise_generators.hpp, cost_functions.hpp,
// filter_functions.hpp, stomp_moveit_planning_context.cpp; BSD-3-Clause, Copyright (c) 2023 PickNik Inc.) with
// planner-bench's shared collision model in place of MoveIt's planning scene. The differences from stomp_moveit are
// listed in stomp_planner.py's docstring and marked "DIFFERS" here.
//
//   stdin, one command per line:
//     model N                 followed by N lines describing the shared robot model:
//        dof D
//        joint PARENT TYPE DOF FIXED ax ay az  r00 r01 r02 tx r10 r11 r12 ty r20 r21 r22 tz
//                             joints in tree order; joint k's child is frame k+1, frame 0 is the root. TYPE 0 fixed,
//                             1 revolute, 2 prismatic. DOF is the planned-joint index, or -1 (held at FIXED).
//        sphere FRAME x y z r
//        pair A B             a sphere pair checked for self-collision
//        limit DOF LOWER UPPER
//     param NAME VALUE        see set_param below
//     stddev s1..sD           per-joint noise standard deviation
//     scene N                 followed by N obstacle lines:
//        box px py pz qx qy qz qw sx sy sz          (full sizes)
//        sphere px py pz r
//        cylinder px py pz qx qy qz qw r length
//     check M                 followed by M lines of D joint values; answers "ok M" then M lines
//                             "VALID SCENE_DISTANCE SELF_DISTANCE" (signed, sphere surfaces; VALID is 1 or 0)
//     plan SEED s1..sD g1..gD joint-space start and goal; SEED seeds the noise generator
//     quit
//   stdout: "ready stomp_driver" once; "ok" after model, param, stddev, scene; after plan either
//     "ok POINTS SECONDS ITERATIONS COST VALID" then POINTS lines of joint values, or
//     "fail SECONDS ITERATIONS COST REASON...".
#include <stomp/stomp.h>
#include <stomp/task.h>
#include <stomp/utils.h>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <Eigen/LU>

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <random>
#include <sstream>
#include <thread>
#include <vector>

// ---------------------------------------------------------------- the shared collision model (robot.py, scene.py)
struct Joint
{
  int parent, type, dof;
  double fixed;
  Eigen::Vector3d axis;
  Eigen::Isometry3d origin;
};
struct RobotSphere
{
  int frame;
  Eigen::Vector3d c;
  double r;
};
struct Obstacle
{
  int kind;  // 0 box, 1 sphere, 2 cylinder
  Eigen::Vector3d p;
  Eigen::Matrix3d R;
  Eigen::Vector3d half;  // box half extents
  double r, length;
};

struct Model
{
  int dof = 0;
  std::vector<Joint> joints;
  std::vector<RobotSphere> spheres;
  std::vector<std::pair<int, int>> pairs;
  Eigen::VectorXd lower, upper;
  std::vector<Obstacle> obstacles;
  mutable std::vector<Eigen::Isometry3d> T;
  mutable std::vector<Eigen::Vector3d> C;

  void centres(const Eigen::VectorXd& q) const
  {
    T.resize(joints.size() + 1);
    T[0].setIdentity();
    for (size_t k = 0; k < joints.size(); ++k)
    {
      const Joint& j = joints[k];
      Eigen::Isometry3d P = T[j.parent] * j.origin;
      if (j.type != 0)
      {
        const double v = j.dof >= 0 ? q(j.dof) : j.fixed;
        if (j.type == 2)
          P = P * Eigen::Translation3d(v * j.axis);
        else
          P = P * Eigen::AngleAxisd(v, j.axis);
      }
      T[k + 1] = P;
    }
    C.resize(spheres.size());
    for (size_t s = 0; s < spheres.size(); ++s) C[s] = T[spheres[s].frame] * spheres[s].c;
  }

  // exact signed distance from a point to an obstacle: the formulas of planner_bench/scene.py
  static double distance(const Obstacle& o, const Eigen::Vector3d& p)
  {
    if (o.kind == 1) return (p - o.p).norm() - o.r;
    const Eigen::Vector3d l = o.R.transpose() * (p - o.p);
    if (o.kind == 0)
    {
      const Eigen::Vector3d d = l.cwiseAbs() - o.half;
      return d.cwiseMax(0.0).norm() + std::min(d.maxCoeff(), 0.0);
    }
    const double dr = std::hypot(l.x(), l.y()) - o.r, dz = std::abs(l.z()) - o.length / 2;
    return std::hypot(std::max(dr, 0.0), std::max(dz, 0.0)) + std::min(std::max(dr, dz), 0.0);
  }

  // minimum signed distances (sphere surfaces): to the scene, and between the checked sphere pairs
  void distances(const Eigen::VectorXd& q, double& scene, double& self) const
  {
    centres(q);
    scene = self = std::numeric_limits<double>::infinity();
    for (size_t s = 0; s < spheres.size(); ++s)
      for (const Obstacle& o : obstacles) scene = std::min(scene, distance(o, C[s]) - spheres[s].r);
    for (const auto& ab : pairs)
      self = std::min(self, (C[ab.first] - C[ab.second]).norm() - spheres[ab.first].r - spheres[ab.second].r);
  }

  // the gate's rule: a state collides iff a sphere penetrates an obstacle or a checked pair overlaps (distance < 0)
  bool colliding(const Eigen::VectorXd& q) const
  {
    centres(q);
    for (size_t s = 0; s < spheres.size(); ++s)
      for (const Obstacle& o : obstacles)
        if (distance(o, C[s]) - spheres[s].r < 0) return true;
    for (const auto& ab : pairs)
      if ((C[ab.first] - C[ab.second]).norm() - spheres[ab.first].r - spheres[ab.second].r < 0) return true;
    return false;
  }

  bool within_limits(const Eigen::VectorXd& q, double tol = 1e-9) const
  {
    return ((q.array() >= lower.array() - tol) && (q.array() <= upper.array() + tol)).all();
  }
};

// ---------------------------------------------------------------- parameters
struct Params
{
  stomp::StompConfiguration config;  // the library's own configuration (stomp_moveit.yaml names)
  double planning_time_limit = 10.0;
  double collision_penalty = 1.0;          // stomp_moveit_planning_context.cpp: getCollisionCostFunction(..., 1.0)
  double interpolation_step_size = 0.05;   // cost_functions.hpp: COL_CHECK_DISTANCE (joint space, L2 norm)
  bool literal_update_filter = false;      // true: stomp_moveit's filter exactly as written (see filterParameterUpdates)
  std::vector<double> stddev;              // stomp_moveit_planning_context.cpp: 0.1 for every joint
  Params()
  {
    config.num_iterations = 1000;
    config.num_iterations_after_valid = 0;
    config.num_timesteps = 40;
    config.num_dimensions = 0;
    config.delta_t = 0.1;
    config.initialization_method = stomp::TrajectoryInitializations::LINEAR_INTERPOLATION;
    config.exponentiated_cost_sensitivity = 0.5;
    config.num_rollouts = 15;
    config.max_rollouts = 25;
    config.control_cost_weight = 0.1;
  }
};

static bool set_param(Params& p, const std::string& k, double v)
{
  if (k == "num_iterations") p.config.num_iterations = static_cast<int>(v);
  else if (k == "num_iterations_after_valid") p.config.num_iterations_after_valid = static_cast<int>(v);
  else if (k == "num_timesteps") p.config.num_timesteps = static_cast<int>(v);
  else if (k == "num_rollouts") p.config.num_rollouts = static_cast<int>(v);
  else if (k == "max_rollouts") p.config.max_rollouts = static_cast<int>(v);
  else if (k == "exponentiated_cost_sensitivity") p.config.exponentiated_cost_sensitivity = v;
  else if (k == "control_cost_weight") p.config.control_cost_weight = v;
  else if (k == "delta_t") p.config.delta_t = v;
  else if (k == "planning_time_limit") p.planning_time_limit = v;
  else if (k == "collision_penalty") p.collision_penalty = v;
  else if (k == "interpolation_step_size") p.interpolation_step_size = v;
  else if (k == "literal_update_filter") p.literal_update_filter = v != 0;
  else return false;
  return true;
}

// ---------------------------------------------------------------- the task: stomp_moveit's, on the shared model
class SharedModelTask final : public stomp::Task
{
public:
  SharedModelTask(const Model& model, const Params& params, unsigned long seed)
    : model_(model), params_(params), rng_(seed), normal_(model.dof, std::normal_distribution<double>(0.0, 1.0))
  {
    const int n = params.config.num_timesteps;
    // noise_generators.hpp, getNormalDistributionGenerator: covariance (A^T A)^-1 of the five-point acceleration
    // stencil, scaled to a largest entry of 1; samples are L z with L its Cholesky factor
    static const double STENCIL[5] = { -1.0 / 12.0, 16.0 / 12.0, -30.0 / 12.0, 16.0 / 12.0, -1.0 / 12.0 };
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(n, n);
    for (int k = -2; k <= 2; ++k) A.diagonal(k).setConstant(STENCIL[k + 2]);
    Eigen::MatrixXd covariance = A.transpose() * A;
    covariance = covariance.fullPivLu().inverse();
    covariance /= covariance.array().abs().matrix().maxCoeff();
    cholesky_ = covariance.llt().matrixL();
    // filter_functions.hpp, simpleSmoothingMatrix: the library's smoothing matrix with dt = 1
    stomp::generateSmoothingMatrix(n, 1.0, smoothing_);
  }

  // noise_generators.hpp. DIFFERS: the generator is a std::mt19937 seeded per plan (stomp_moveit draws from rsl::rng(),
  // one thread-wide generator seeded from the system); as there, each joint has its own normal distribution object.
  bool generateNoisyParameters(const Eigen::MatrixXd& parameters, std::size_t, std::size_t, int, int,
                               Eigen::MatrixXd& parameters_noise, Eigen::MatrixXd& noise) override
  {
    Eigen::VectorXd raw(parameters.cols());
    for (int i = 0; i < parameters.rows(); ++i)
    {
      for (int t = 0; t < raw.size(); ++t) raw(t) = normal_[i](rng_);
      raw = cholesky_ * raw;
      raw.head(1).setZero();
      raw.tail(1).setZero();  // no noise on the start and the goal
      noise.row(i).transpose() = params_.stddev.at(i) * raw;
      parameters_noise.row(i) = parameters.row(i) + noise.row(i);
    }
    return true;
  }

  // cost_functions.hpp, getCostFunctionFromStateValidator with the collision validator (penalty if colliding, else 0).
  // DIFFERS: the validator is the shared sphere model, not MoveIt's planning scene.
  bool cost(const Eigen::MatrixXd& values, Eigen::VectorXd& costs, bool& validity) const
  {
    const double step_size = params_.interpolation_step_size;
    auto validator = [&](const Eigen::VectorXd& q) { return model_.colliding(q) ? params_.collision_penalty : 0.0; };
    costs.setZero(values.cols());
    validity = true;
    std::vector<std::pair<long, long>> invalid_windows;
    bool in_invalid_window = false;
    for (int timestep = 0; timestep < values.cols(); ++timestep)
    {
      const Eigen::VectorXd current = values.col(timestep);
      costs(timestep) += validator(current);
      bool found_invalid_state = costs(timestep) > 0.0;  // also true with a penalty carried over from the segment before

      // a valid waypoint: check the straight segment to the next one, at least at its middle
      if (!found_invalid_state && timestep < values.cols() - 1 && step_size > 0.0)
      {
        const Eigen::VectorXd next = values.col(timestep + 1);
        const double interpolation_step = std::min(0.5, step_size / (next - current).norm());
        for (double f = interpolation_step; f < 1.0; f += interpolation_step)
        {
          const Eigen::VectorXd sample = (1 - f) * current + f * next;
          const double penalty = validator(sample);
          found_invalid_state = penalty > 0.0;
          if (found_invalid_state)
          {
            costs(timestep) += (1 - f) * penalty;
            costs(timestep + 1) += f * penalty;
            break;
          }
        }
      }

      if (found_invalid_state)
      {
        validity = false;
        if (!in_invalid_window)
        {
          invalid_windows.emplace_back(timestep, timestep);
          in_invalid_window = true;
        }
        invalid_windows.back().second = timestep;
      }
      else
        in_invalid_window = false;
    }

    // spread each invalid window's total cost over its neighbourhood with a Gaussian (as stomp_moveit does)
    for (const auto& w : invalid_windows)
    {
      const long start = w.first, end = w.second;
      const double window_cost = costs(Eigen::seq(start, end)).sum();
      const double window_size = static_cast<double>(end - start) + 1;
      const double sigma = std::max(1.0, 0.5 * window_size);
      const double mu = 0.5 * (start + end);
      const long kernel_start = mu - static_cast<long>(sigma) * 4;
      const long kernel_end = mu + static_cast<long>(sigma) * 4;
      const long a = std::max(0l, kernel_start);
      const long b = std::min(static_cast<long>(values.cols()) - 1, kernel_end);
      for (long j = a; j <= b; ++j)
        costs(j) = std::exp(-std::pow(j - mu, 2) / (2 * std::pow(sigma, 2))) / (sigma * std::sqrt(2 * M_PI));
      const double cost_sum = costs(Eigen::seq(a, b)).sum();
      costs(Eigen::seq(a, b)) *= window_cost / cost_sum;
    }
    return true;
  }

  bool computeNoisyCosts(const Eigen::MatrixXd& parameters, std::size_t, std::size_t, int, int, Eigen::VectorXd& costs,
                         bool& validity) override
  {
    return cost(parameters, costs, validity);
  }

  bool computeCosts(const Eigen::MatrixXd& parameters, std::size_t, std::size_t, int, Eigen::VectorXd& costs,
                    bool& validity) override
  {
    return cost(parameters, costs, validity);
  }

  // filter_functions.hpp: chain({simpleSmoothingMatrix, enforcePositionBounds}).
  bool filterParameterUpdates(std::size_t, std::size_t, int, const Eigen::MatrixXd& parameters,
                              Eigen::MatrixXd& updates) override
  {
    for (int i = 0; i < updates.rows(); ++i) updates.row(i).transpose() = smoothing_ * updates.row(i).transpose();
    if (params_.literal_update_filter)
    {
      // stomp_moveit as written: its chain hands the smoothed UPDATES to enforcePositionBounds, so the joint bounds are
      // applied to the update itself, and the smoothed update is not zero at the first and last timestep.
      for (int i = 0; i < updates.rows(); ++i)
        updates.row(i) = updates.row(i).cwiseMax(model_.lower(i)).cwiseMin(model_.upper(i));
      return true;
    }
    // DIFFERS (1): the start and the goal stay fixed. DIFFERS (2): the bounds are applied to the updated positions.
    updates.leftCols(1).setZero();
    updates.rightCols(1).setZero();
    for (int i = 0; i < updates.rows(); ++i)
      updates.row(i) =
          (parameters.row(i) + updates.row(i)).cwiseMax(model_.lower(i)).cwiseMin(model_.upper(i)) - parameters.row(i);
    return true;
  }

  void done(bool success, int total_iterations, double final_cost, const Eigen::MatrixXd&) override
  {
    success_ = success;
    iterations_ = total_iterations;
    final_cost_ = final_cost;
  }

  bool success_ = false;
  int iterations_ = 0;
  double final_cost_ = 0.0;

private:
  const Model& model_;
  const Params& params_;
  std::mt19937 rng_;
  std::vector<std::normal_distribution<double>> normal_;
  Eigen::MatrixXd cholesky_, smoothing_;
};

// ---------------------------------------------------------------- the protocol
static bool read_model(int n, Model& m)
{
  m = Model();
  std::vector<std::array<double, 3>> limits;
  std::string line;
  for (int i = 0; i < n; ++i)
  {
    if (!std::getline(std::cin, line)) return false;
    std::istringstream in(line);
    std::string kind;
    in >> kind;
    if (kind == "dof")
      in >> m.dof;
    else if (kind == "joint")
    {
      Joint j;
      double a[3], M[12];
      in >> j.parent >> j.type >> j.dof >> j.fixed >> a[0] >> a[1] >> a[2];
      for (double& v : M) in >> v;
      j.axis = Eigen::Vector3d(a[0], a[1], a[2]);
      j.origin.setIdentity();
      for (int r = 0; r < 3; ++r)
      {
        for (int c = 0; c < 3; ++c) j.origin.linear()(r, c) = M[4 * r + c];
        j.origin.translation()(r) = M[4 * r + 3];
      }
      if (!in || j.parent < 0 || j.parent > static_cast<int>(m.joints.size())) return false;
      m.joints.push_back(j);
    }
    else if (kind == "sphere")
    {
      RobotSphere s;
      double c[3];
      in >> s.frame >> c[0] >> c[1] >> c[2] >> s.r;
      s.c = Eigen::Vector3d(c[0], c[1], c[2]);
      if (!in) return false;
      m.spheres.push_back(s);
    }
    else if (kind == "pair")
    {
      int a, b;
      in >> a >> b;
      if (!in) return false;
      m.pairs.emplace_back(a, b);
    }
    else if (kind == "limit")
    {
      std::array<double, 3> l;
      in >> l[0] >> l[1] >> l[2];
      if (!in) return false;
      limits.push_back(l);
    }
    else
      return false;
  }
  if (m.dof <= 0) return false;
  m.lower = Eigen::VectorXd::Constant(m.dof, -1e30);
  m.upper = Eigen::VectorXd::Constant(m.dof, 1e30);
  for (const auto& l : limits)
  {
    if (l[0] < 0 || l[0] >= m.dof) return false;
    m.lower(static_cast<int>(l[0])) = l[1];
    m.upper(static_cast<int>(l[0])) = l[2];
  }
  for (const Joint& j : m.joints)
    if (j.dof >= m.dof) return false;
  for (const RobotSphere& s : m.spheres)
    if (s.frame < 0 || s.frame > static_cast<int>(m.joints.size())) return false;
  for (const auto& ab : m.pairs)
    if (ab.first < 0 || ab.second < 0 || ab.first >= static_cast<int>(m.spheres.size()) ||
        ab.second >= static_cast<int>(m.spheres.size()))
      return false;
  return true;
}

static Eigen::Matrix3d rotation(double qx, double qy, double qz, double qw)
{
  return Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix();
}

int main()
{
  std::ios::sync_with_stdio(false);
  std::cout.precision(17);
  Model model;
  Params params;
  bool have_model = false, have_scene = false;
  std::cout << "ready stomp_driver" << std::endl;
  std::string line;
  while (std::getline(std::cin, line))
  {
    std::istringstream in(line);
    std::string cmd;
    in >> cmd;
    if (cmd == "quit") break;
    if (cmd == "model")
    {
      int n = 0;
      in >> n;
      have_model = read_model(n, model);
      have_scene = false;
      if (have_model) params.stddev.assign(model.dof, 0.1);
      std::cout << (have_model ? "ok" : "fail bad model") << std::endl;
    }
    else if (cmd == "param")
    {
      std::string k;
      double v;
      in >> k >> v;
      std::cout << (in && set_param(params, k, v) ? "ok" : "fail unknown parameter " + k) << std::endl;
    }
    else if (cmd == "stddev")
    {
      std::vector<double> s;
      double v;
      while (in >> v) s.push_back(v);
      if (!have_model || static_cast<int>(s.size()) != model.dof)
        std::cout << "fail stddev needs one value per joint" << std::endl;
      else
      {
        params.stddev = s;
        std::cout << "ok" << std::endl;
      }
    }
    else if (cmd == "scene")
    {
      int n = 0;
      in >> n;
      model.obstacles.clear();
      bool good = true;
      for (int i = 0; i < n; ++i)
      {
        std::getline(std::cin, line);
        std::istringstream o(line);
        std::string kind;
        double px, py, pz, qx, qy, qz, qw;
        o >> kind;
        Obstacle ob;
        ob.R.setIdentity();
        ob.half.setZero();
        ob.r = ob.length = 0;
        if (kind == "box")
        {
          double sx, sy, sz;
          o >> px >> py >> pz >> qx >> qy >> qz >> qw >> sx >> sy >> sz;
          ob.kind = 0;
          ob.R = rotation(qx, qy, qz, qw);
          ob.half = Eigen::Vector3d(sx / 2, sy / 2, sz / 2);
        }
        else if (kind == "sphere")
        {
          o >> px >> py >> pz >> ob.r;
          ob.kind = 1;
        }
        else if (kind == "cylinder")
        {
          o >> px >> py >> pz >> qx >> qy >> qz >> qw >> ob.r >> ob.length;
          ob.kind = 2;
          ob.R = rotation(qx, qy, qz, qw);
        }
        else
          good = false;
        if (!o) good = false;
        ob.p = Eigen::Vector3d(px, py, pz);
        if (good) model.obstacles.push_back(ob);
      }
      have_scene = good;
      std::cout << (good ? "ok" : "fail bad obstacle line") << std::endl;
    }
    else if (cmd == "check")
    {
      int n = 0;
      in >> n;
      std::ostringstream out;
      out.precision(17);
      bool good = have_model && have_scene;
      for (int i = 0; i < n; ++i)
      {
        std::getline(std::cin, line);
        if (!good) continue;
        std::istringstream qs(line);
        Eigen::VectorXd q(model.dof);
        for (int k = 0; k < model.dof; ++k) qs >> q(k);
        if (!qs)
        {
          good = false;
          continue;
        }
        double scene, self;
        model.distances(q, scene, self);
        out << (model.colliding(q) ? 0 : 1) << " " << scene << " " << self << "\n";
      }
      if (good)
        std::cout << "ok " << n << "\n" << out.str() << std::flush;
      else
        std::cout << "fail check needs a model, a scene and one configuration per line" << std::endl;
    }
    else if (cmd == "plan")
    {
      if (!have_model || !have_scene)
      {
        std::cout << "fail 0 0 0 no model or no scene" << std::endl;
        continue;
      }
      const int n = model.dof;
      unsigned long seed = 0;
      Eigen::VectorXd s(n), g(n);
      in >> seed;
      for (int k = 0; k < n; ++k) in >> s(k);
      for (int k = 0; k < n; ++k) in >> g(k);
      if (!in)
      {
        std::cout << "fail 0 0 0 plan needs a seed, a start and a goal" << std::endl;
        continue;
      }
      params.config.num_dimensions = n;
      auto task = std::make_shared<SharedModelTask>(model, params, seed);
      auto stomp = std::make_shared<stomp::Stomp>(params.config, task);

      // the time limit, as stomp_moveit_planning_context.cpp does it: another thread cancels the optimiser
      std::mutex mutex;
      std::condition_variable cv;
      bool finished = false;
      std::atomic<bool> timed_out(false);
      std::thread timer([&] {
        std::unique_lock<std::mutex> lock(mutex);
        if (!cv.wait_for(lock, std::chrono::duration<double>(params.planning_time_limit), [&] { return finished; }))
        {
          timed_out = true;
          stomp->cancel();
        }
      });
      const auto t0 = std::chrono::steady_clock::now();
      Eigen::MatrixXd waypoints;
      bool ok = false;
      std::string why;
      try
      {
        ok = stomp->solve(s, g, waypoints);
      }
      catch (const std::exception& e)
      {
        why = std::string("exception: ") + e.what();
      }
      const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      {
        std::unique_lock<std::mutex> lock(mutex);
        finished = true;
        cv.notify_all();
      }
      timer.join();
      if (!ok)
      {
        if (why.empty())
          why = timed_out ? "STOMP timed out without a valid trajectory" :
                            "STOMP found no valid trajectory within its iterations";
        std::cout << "fail " << dt << " " << task->iterations_ << " " << task->final_cost_ << " " << why << std::endl;
        continue;
      }
      // the driver's own check of what it returns: STOMP's cost function says valid (every waypoint and the
      // interpolated states between them are collision-free), every waypoint is within the joint limits, and the
      // ends are the start and the goal
      Eigen::VectorXd costs;
      bool valid = false;
      task->cost(waypoints, costs, valid);
      for (int t = 0; t < waypoints.cols(); ++t) valid = valid && model.within_limits(waypoints.col(t));
      valid = valid && (waypoints.col(0) - s).cwiseAbs().maxCoeff() < 1e-9 &&
              (waypoints.col(waypoints.cols() - 1) - g).cwiseAbs().maxCoeff() < 1e-9;
      std::ostringstream out;
      out.precision(17);
      out << "ok " << waypoints.cols() << " " << dt << " " << task->iterations_ << " " << task->final_cost_ << " "
          << (valid ? 1 : 0) << "\n";
      for (int t = 0; t < waypoints.cols(); ++t)
      {
        for (int k = 0; k < n; ++k) out << (k ? " " : "") << waypoints(k, t);
        out << "\n";
      }
      std::cout << out.str() << std::flush;
    }
    else if (!cmd.empty())
      std::cout << "fail unknown command " << cmd << std::endl;
  }
  return 0;
}
