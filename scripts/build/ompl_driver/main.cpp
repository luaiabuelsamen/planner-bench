// planner-bench, diagnostic D4 (docs/runs.md): what OMPL's planning time is without a Python call per collision check.
//
// The benchmark's OMPL entries drive OMPL 2.0.1 through its Python bindings; every state OMPL wants checked is a call
// from C++ into Python and from there into VAMP's compiled collision checker. This program plans the same queries with
// the OMPL C++ library and calls the same VAMP checker directly. Everything else is kept as in the Python adapter
// (src/planner_bench/planners/ompl_planner.py): RRT-Connect with OMPL's defaults, one state checked at a time, motions
// checked by OMPL's own discrete motion validator at the same resolution, then OMPL's simplifySolution().
// It is not a benchmark entry: its paths are not timed, gated or measured. It reports planning time and check counts.
//
//   ompl_driver < problems.txt      (written by scripts/diagnostics/ompl_overhead.py)      one RESULT line per run on stdout
#include <array>
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <vamp/collision/factory.hh>
#include <vamp/planning/validate.hh>
#include <vamp/robots/panda.hh>
#include <vamp/robots/ur5.hh>
#include <vamp/robots/ur5e_paper.hh>
#include <vamp/robots/ur5e_rail.hh>

#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/util/Console.h>
#include <ompl/util/RandomNumbers.h>

namespace ob = ompl::base;
namespace og = ompl::geometric;
using Clock = std::chrono::steady_clock;
static constexpr std::size_t rake = vamp::FloatVectorWidth;
using EnvironmentInput = vamp::collision::Environment<float>;
using EnvironmentVector = vamp::collision::Environment<vamp::FloatVector<rake>>;

template <typename Robot>
struct Checker : public ob::StateValidityChecker
{
    Checker(const ob::SpaceInformationPtr &si, const EnvironmentVector &env) : ob::StateValidityChecker(si), env(env) {}

    bool isValid(const ob::State *state) const override
    {
        ++checks;
        alignas(Robot::Configuration::S::Alignment)
            std::array<typename Robot::Configuration::S::ScalarT, Robot::Configuration::num_scalars> buffer{};
        const auto *v = state->as<ob::RealVectorStateSpace::StateType>();
        for (std::size_t i = 0; i < Robot::dimension; ++i)
            buffer[i] = static_cast<float>(v->values[i]);
        const typename Robot::Configuration c(buffer.data());
        return vamp::planning::validate_motion<Robot, rake, 1>(c, c, env);
    }

    const EnvironmentVector &env;
    mutable unsigned long checks{0};
};

static std::array<float, 3> read3(std::istream &in)
{
    std::array<float, 3> a{};
    in >> a[0] >> a[1] >> a[2];
    return a;
}

template <typename Robot>
int run(std::istream &in, double resolution, double time_limit, int runs)
{
    const std::size_t n = Robot::dimension;
    std::string word;
    std::size_t dof = 0;
    in >> word >> dof;                                        // bounds DOF lo... hi...
    if (word != "bounds" || dof != n)
    {
        std::cerr << "expected 'bounds " << n << "', got '" << word << " " << dof << "'\n";
        return 2;
    }
    std::vector<double> lo(n), hi(n);
    for (auto &x : lo) in >> x;
    for (auto &x : hi) in >> x;
    auto space = std::make_shared<ob::RealVectorStateSpace>(n);
    ob::RealVectorBounds bounds(n);
    for (std::size_t i = 0; i < n; ++i)
    {
        bounds.setLow(i, lo[i]);
        bounds.setHigh(i, hi[i]);
    }
    space->setBounds(bounds);

    std::size_t problems = 0;
    in >> word >> problems;                                   // problems N
    for (std::size_t p = 0; p < problems; ++p)
    {
        std::string name;
        std::vector<double> start(n), goal(n);
        in >> name;
        for (auto &x : start) in >> x;
        for (auto &x : goal) in >> x;
        struct Box { std::array<float, 3> c, e, h; };
        struct Ball { std::array<float, 3> c; float r; };
        struct Cyl { std::array<float, 3> c, e; float r, l; };
        std::vector<Box> boxes;
        std::vector<Ball> balls;
        std::vector<Cyl> cyls;
        std::size_t count = 0;
        in >> count;                                          // boxes: centre, Euler XYZ, half extents
        for (std::size_t i = 0; i < count; ++i)
        {
            Box b;
            b.c = read3(in); b.e = read3(in); b.h = read3(in);
            boxes.push_back(b);
        }
        in >> count;                                          // spheres: centre, radius
        for (std::size_t i = 0; i < count; ++i)
        {
            Ball b;
            b.c = read3(in);
            in >> b.r;
            balls.push_back(b);
        }
        in >> count;                                          // cylinders: centre, Euler XYZ, radius, length
        for (std::size_t i = 0; i < count; ++i)
        {
            Cyl c;
            c.c = read3(in); c.e = read3(in);
            in >> c.r >> c.l;
            cyls.push_back(c);
        }

        for (int k = 0; k < runs; ++k)
        {
            const auto t0 = Clock::now();                     // timed from here, like the Python adapter: the environment is built per plan
            EnvironmentInput environment;
            for (const auto &b : boxes)
                environment.cuboids.emplace_back(vamp::collision::factory::cuboid::array(b.c, b.e, b.h));
            for (const auto &b : balls)
                environment.spheres.emplace_back(vamp::collision::factory::sphere::array(b.c, b.r));
            for (const auto &c : cyls)                        // checked as capsules, as VAMP's own planners and the adapter do
                environment.capsules.emplace_back(vamp::collision::factory::cylinder::center::array(c.c, c.e, c.r, c.l));
            environment.sort();
            const EnvironmentVector env(environment);
            og::SimpleSetup ss(space);
            auto si = ss.getSpaceInformation();
            auto checker = std::make_shared<Checker<Robot>>(si, env);
            ss.setStateValidityChecker(checker);
            si->setStateValidityCheckingResolution(resolution / space->getMaximumExtent());
            ob::ScopedState<> s(space), g(space);
            for (std::size_t i = 0; i < n; ++i)
            {
                s[i] = start[i];
                g[i] = goal[i];
            }
            ss.setStartAndGoalStates(s, g);
            ss.setPlanner(std::make_shared<og::RRTConnect>(si));
            ss.solve(time_limit);
            const bool solved = ss.haveExactSolutionPath();
            const auto t1 = Clock::now();
            const unsigned long checks_solve = checker->checks;
            double raw = 0;
            std::size_t waypoints = 0;
            if (solved)
            {
                raw = ss.getSolutionPath().length();
                ss.simplifySolution();
                waypoints = ss.getSolutionPath().getStateCount();
            }
            const auto t2 = Clock::now();
            const double plan = std::chrono::duration<double>(t2 - t0).count();
            const double solve = std::chrono::duration<double>(t1 - t0).count();
            std::cout << "RESULT " << name << " " << k << " " << (solved ? 1 : 0) << " " << plan << " " << solve << " "
                      << checker->checks << " " << checks_solve << " " << waypoints << " " << raw << std::endl;
        }
    }
    return 0;
}

int main()
{
    ompl::msg::setLogLevel(ompl::msg::LOG_ERROR);
    std::string word, robot;
    unsigned long seed = 1;
    double resolution = 0.02, time_limit = 30.0;
    int runs = 1;
    // header: robot NAME seed S resolution R time_limit T runs K
    std::cin >> word >> robot >> word >> seed >> word >> resolution >> word >> time_limit >> word >> runs;
    ompl::RNG::setSeed(seed);
    if (robot == "panda") return run<vamp::robots::Panda>(std::cin, resolution, time_limit, runs);
    if (robot == "ur5") return run<vamp::robots::UR5>(std::cin, resolution, time_limit, runs);
    if (robot == "ur5e_paper") return run<vamp::robots::UR5ePaper>(std::cin, resolution, time_limit, runs);
    if (robot == "ur5e_rail") return run<vamp::robots::UR5eRail>(std::cin, resolution, time_limit, runs);
    std::cerr << "unknown robot module '" << robot << "'\n";
    return 2;
}
