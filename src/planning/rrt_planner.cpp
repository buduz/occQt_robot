#include "rrt_planner.h"

#include <algorithm>
#include <cmath>

namespace planning
{
namespace
{

struct Node
{
    QVector3D position;
    Joints joints;
    int parent;
};

bool finite(const QVector3D &point)
{
    return std::isfinite(point.x()) && std::isfinite(point.y()) && std::isfinite(point.z());
}

bool finiteJoints(const Joints &joints)
{
    return std::all_of(joints.begin(), joints.end(), [](double q) { return std::isfinite(q); });
}

bool resolve(const PoseCheck &check, const QVector3D &point, const Joints &previous, Joints &next)
{
    return finite(point) && check(point, previous, next) && next.size() == previous.size() &&
           finiteJoints(next);
}

// Sample the entire edge, including the endpoint, with spacing at most one step.
// Carry the last accepted IK solution forward to select a continuous branch.
bool checkEdge(const Node &from, const QVector3D &target, double step, const PoseCheck &check,
               Joints &finalJoints)
{
    const double samples = std::ceil(from.position.distanceToPoint(target) / step);
    // Reject implausible coordinates/step combinations before converting to int.
    if (!std::isfinite(samples) || samples > 1000000)
        return false;

    Joints previous = from.joints;
    const int count = std::max(1, static_cast<int>(samples));
    for (int i = 1; i <= count; ++i)
    {
        const QVector3D point =
            i == count ? target
                       : from.position + (target - from.position) * (static_cast<float>(i) / count);
        Joints next;
        if (!resolve(check, point, previous, next))
            return false;
        previous.swap(next);
    }
    finalJoints = previous;
    return true;
}

QVector3D sample(const QVector3D &goal, double goalBias, std::mt19937 &random)
{
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    if (unit(random) < goalBias)
        return goal;

    // Original workspace for IRB120 and XB7.
    const float x = -0.3 + 1.3 * unit(random);
    const float y = -0.7 + 1.4 * unit(random);
    const float z = unit(random);
    return QVector3D(x, y, z);
}

int nearest(const QVector<Node> &tree, const QVector3D &samplePoint)
{
    int best = 0;
    float bestSquared = (tree.first().position - samplePoint).lengthSquared();
    for (int i = 1; i < tree.size(); ++i)
    {
        const float squared = (tree[i].position - samplePoint).lengthSquared();
        if (squared < bestSquared)
        {
            bestSquared = squared;
            best = i;
        }
    }
    return best;
}

QVector<Node> search(const Node &start, const QVector3D &goal, const Parameters &params,
                     std::mt19937 &random, const PoseCheck &check, const ExpansionObserver &observe,
                     qint64 &iterations)
{
    QVector<Node> tree{start};
    for (int i = 0; i < params.maxIterations; ++i)
    {
        ++iterations;
        const QVector3D target = sample(goal, params.goalBias, random);
        const int parent = nearest(tree, target);
        const Node &from = tree.at(parent);
        const float distance = from.position.distanceToPoint(target);
        if (distance == 0 || !std::isfinite(distance))
            continue;

        const QVector3D candidate =
            distance <= params.step
                ? target
                : from.position +
                      (target - from.position) * static_cast<float>(params.step / distance);
        if (candidate == from.position)
            continue;

        Joints joints;
        const bool accepted = resolve(check, candidate, from.joints, joints);
        if (observe)
            observe(from.position, candidate, accepted);
        if (!accepted)
            continue;
        tree.append(Node{candidate, joints, parent});

        if (candidate.distanceToPoint(goal) > params.goalTolerance)
            continue;

        // Proximity alone does not guarantee that we can reach the exact goal.
        if (candidate != goal)
        {
            Joints goalJoints;
            if (!checkEdge(tree.last(), goal, params.step, check, goalJoints))
                continue;
            tree.append(Node{goal, goalJoints, tree.size() - 1});
        }

        QVector<Node> route;
        for (int n = tree.size() - 1; n >= 0; n = tree.at(n).parent)
            route.append(tree.at(n));
        std::reverse(route.begin(), route.end());
        return route;
    }
    return {};
}

QVector<Node> simplify(const QVector<Node> &route, double step, const PoseCheck &check)
{
    QVector<Node> result{route.first()};
    int start = 0;
    while (start < route.size() - 1)
    {
        int end = route.size() - 1;
        Joints joints;
        while (end > start && !checkEdge(result.last(), route[end].position, step, check, joints))
            --end;
        // A shortcut may change the IK branch and block every subsequent edge.
        // Fall back to the tree route, which still needs the final motion check.
        if (end == start)
            return route;
        result.append(Node{route[end].position, joints, -1});
        start = end;
    }
    return result;
}

} // namespace

Result plan(const Path &waypoints, const Joints &initialJoints, bool welding,
            const Parameters &parameters, std::mt19937 &random, const PoseCheck &check,
            const ExpansionObserver &observe)
{
    if (!check || initialJoints.isEmpty() || !finiteJoints(initialJoints) || waypoints.size() < 2 ||
        !std::all_of(waypoints.begin(), waypoints.end(), finite) || parameters.maxIterations <= 0 ||
        !std::isfinite(parameters.step) || parameters.step <= 0 ||
        !std::isfinite(parameters.goalTolerance) || parameters.goalTolerance < 0 ||
        !std::isfinite(parameters.goalBias) || parameters.goalBias < 0 || parameters.goalBias > 1)
        return {};
    if (welding &&
        (waypoints.size() < 4 || waypoints.size() % 2 || waypoints.first() != waypoints.last()))
        return {};

    Joints joints;
    if (!resolve(check, waypoints.first(), initialJoints, joints))
        return {};

    Node verified{waypoints.first(), joints, -1};
    Result result;
    result.raw.append(waypoints.first());
    result.optimized.append(waypoints.first());
    for (int i = 1; i < waypoints.size(); ++i)
    {
        const Node start{waypoints[i - 1], joints, -1};
        const QVector3D goal = waypoints[i];
        if (start.position == goal)
            continue;

        if (welding && i % 2 == 0)
        {
            if (!checkEdge(start, goal, parameters.step, check, joints))
                return {};
            result.raw.append(goal);
            result.optimized.append(goal);
            continue;
        }

        const QVector<Node> route =
            search(start, goal, parameters, random, check, observe, result.iterations);
        if (route.isEmpty())
            return {}; // Never publish a partial path after a failed leg.
        const QVector<Node> optimized = simplify(route, parameters.step, check);
        for (int n = 1; n < route.size(); ++n)
            result.raw.append(route[n].position);
        for (int n = 1; n < optimized.size(); ++n)
            result.optimized.append(optimized[n].position);
        joints = optimized.last().joints;
    }

    // Replay every published edge in order, including straight welds and any
    // unsimplified tree legs. A coarse RRT step can skip intervening obstacles.
    constexpr double motionStep = 0.005; // Match MoveL's maximum spacing, in metres.
    const double spacing = std::min(parameters.step, motionStep);
    for (int i = 1; i < result.optimized.size(); ++i)
    {
        Joints next;
        if (!checkEdge(verified, result.optimized[i], spacing, check, next))
            return {};
        verified.position = result.optimized[i];
        verified.joints.swap(next);
    }
    return result;
}

double length(const Path &path)
{
    double metres = 0;
    for (int i = 1; i < path.size(); ++i)
        metres += path[i - 1].distanceToPoint(path[i]);
    return metres;
}

} // namespace planning
