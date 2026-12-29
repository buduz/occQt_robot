#include "rrt_planner.h"

#include <cmath>
#include <iostream>
#include <limits>

#define CHECK(condition)                                                                           \
    do                                                                                             \
    {                                                                                              \
        if (!(condition))                                                                          \
        {                                                                                          \
            std::cerr << "Failed at line " << __LINE__ << ": " << #condition << '\n';              \
            return 1;                                                                              \
        }                                                                                          \
    } while (false)

int main()
{
    using namespace planning;
    const QVector3D start;
    const QVector3D middle(0.25f, 0, 0);
    const QVector3D goal(0.5f, 0, 0);
    const Path waypoints{start, goal};
    const Joints joints{0.0};
    const auto reachable = [](const QVector3D &p, const Joints &previous, Joints &next)
    {
        next = {p.x()};
        return std::abs(previous.first() - p.x()) <= 0.250001;
    };
    std::mt19937 random(47);
    Parameters params;
    params.maxIterations = 2;
    params.step = 0.25;
    params.goalTolerance = 0;
    params.goalBias = 1;

    // A goal reached on the final allowed iteration counts as a success.
    const Result straight = plan(waypoints, joints, false, params, random, reachable);
    CHECK(straight.succeeded());
    CHECK(straight.iterations == 2);
    CHECK(straight.raw == Path({start, middle, goal}));
    CHECK(straight.optimized == waypoints);
    CHECK(length(straight.raw) == 0.5);
    CHECK(length({}) == 0);
    CHECK(plan({start, start}, joints, false, params, random, reachable).optimized == Path{start});

    // Close targets must not be overshot. A required waypoint must survive optimization.
    const QVector3D close(0.1f, 0, 0);
    const Path multi{start, close, close, goal};
    CHECK(plan(multi, joints, false, params, random, reachable).optimized ==
          Path({start, close, goal}));

    // Coarse 100 mm expansions miss the obstacle inside the second leg.
    // Replay the optimized path at motion resolution before publishing it.
    Parameters coarse = params;
    coarse.step = 0.1;
    const QVector3D first(0.08f, 0, 0);
    const QVector3D second(0.16f, 0, 0);
    const auto smallObstacle = [&](const QVector3D &p, const Joints &q, Joints &next)
    { return std::abs(p.x() - 0.12f) > 0.0026f && reachable(p, q, next); };
    std::mt19937 coarseRandom(7);
    const auto unsafe =
        plan({start, first, second}, joints, false, coarse, coarseRandom, smallObstacle);
    CHECK(!unsafe.succeeded() && unsafe.raw.isEmpty());

    // Force the simplifier to fall back to its tree edge. The intermediate
    // obstacle must still be detected when replaying that edge.
    int endpointChecks = 0;
    const auto fallback = [&](const QVector3D &p, const Joints &q, Joints &next)
    {
        if (p == second && ++endpointChecks == 2)
            return false;
        return smallObstacle(p, q, next);
    };
    CHECK(!plan({first, second}, joints, false, coarse, coarseRandom, fallback).succeeded());
    CHECK(endpointChecks == 2);

    // Never skip validation between the tolerance boundary and the exact goal.
    params.goalTolerance = 0.26;
    const auto blockedGoal = [&](const QVector3D &p, const Joints &q, Joints &next)
    { return p != goal && reachable(p, q, next); };
    const Result blocked = plan({start, middle, goal}, joints, false, params, random, blockedGoal);
    CHECK(!blocked.succeeded());
    CHECK(blocked.raw.isEmpty());
    CHECK(plan(waypoints, joints, false, params, random, reachable).iterations == 1);

    // Keep the prescribed weld straight and validate its interior.
    const Path weld{start, middle, QVector3D(0.25f, 0.5f, 0), start};
    params.maxIterations = 20;
    CHECK(plan(weld, joints, true, params, random, reachable).optimized == weld);
    const auto blockedWeld = [&](const QVector3D &p, const Joints &q, Joints &next)
    { return p != QVector3D(0.25f, 0.25f, 0) && reachable(p, q, next); };
    CHECK(!plan(weld, joints, true, params, random, blockedWeld).succeeded());
    CHECK(!plan(waypoints, joints, true, params, random, reachable).succeeded());

    // A bounded search must terminate even if every expansion collides.
    int rejected = 0;
    auto onlyStart = [&](const QVector3D &p, const Joints &q, Joints &next)
    { return p == start && reachable(p, q, next); };
    const auto observer = [&](const QVector3D &, const QVector3D &, bool ok)
    {
        if (!ok)
            ++rejected;
    };
    CHECK(!plan(waypoints, joints, false, params, random, onlyStart, observer).succeeded());
    CHECK(rejected == params.maxIterations);

    // Random exploration can detour around an obstacle. Greedy shortcuts cannot cut across it.
    params.maxIterations = 2000;
    params.goalBias = 0.2;
    params.step = 0.05;
    params.goalTolerance = 0.04;
    const auto obstacle = [&](const QVector3D &p, const Joints &q, Joints &next)
    { return p.distanceToPoint(middle) >= 0.12f && reachable(p, q, next); };
    const Result detour = plan(waypoints, joints, false, params, random, obstacle);
    CHECK(detour.succeeded());
    CHECK(detour.optimized.first() == start && detour.optimized.last() == goal);
    CHECK(detour.optimized.size() > 2);
    CHECK(length(detour.optimized) <= length(detour.raw) + 1e-6);

    CHECK(!plan({}, joints, false, params, random, reachable).succeeded());
    CHECK(!plan({start}, joints, false, params, random, reachable).succeeded());
    CHECK(!plan(waypoints, {}, false, params, random, reachable).succeeded());
    CHECK(!plan(waypoints, joints, false, params, random, {}).succeeded());
    CHECK(!plan({start, QVector3D(std::numeric_limits<float>::infinity(), 0, 0)}, joints, false,
                params, random, reachable)
               .succeeded());
    const auto malformed = [](const QVector3D &, const Joints &, Joints &next)
    {
        next = {std::numeric_limits<double>::quiet_NaN()};
        return true;
    };
    CHECK(!plan(waypoints, joints, false, params, random, malformed).succeeded());
    params.maxIterations = 0;
    CHECK(!plan(waypoints, joints, false, params, random, reachable).succeeded());
    params.maxIterations = 1;
    params.goalTolerance = -1;
    CHECK(!plan(waypoints, joints, false, params, random, reachable).succeeded());
    params.goalTolerance = 0;
    params.goalBias = 1.1;
    CHECK(!plan(waypoints, joints, false, params, random, reachable).succeeded());
    params.goalBias = 1;
    params.step = 0;
    CHECK(!plan(waypoints, joints, false, params, random, reachable).succeeded());
    params.step = std::numeric_limits<double>::quiet_NaN();
    CHECK(!plan(waypoints, joints, false, params, random, reachable).succeeded());
    return 0;
}
