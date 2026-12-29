#ifndef RRTPLANNER_H
#define RRTPLANNER_H

#include <QVector3D>
#include <QVector>
#include <functional>
#include <random>

namespace planning
{

using Path = QVector<QVector3D>;
using Joints = QVector<double>;

// Coordinates, step and tolerance are in metres. Joint angles are in radians.
struct Parameters
{
    int maxIterations = 1000; // Per leg.
    double step = 0.020;
    double goalTolerance = 0.018;
    double goalBias = 0.20;
};

struct Result
{
    Path raw;
    Path optimized;
    qint64 iterations = 0;

    bool succeeded() const
    {
        return !optimized.isEmpty();
    }
};

// Resolve the next pose relative to the preceding joint solution and reject collisions.
using PoseCheck = std::function<bool(const QVector3D &, const Joints &, Joints &)>;
using ExpansionObserver = std::function<void(const QVector3D &, const QVector3D &, bool)>;

// With welding enabled, waypoints are [safe, start1, end1, ..., safe].
// Welds remain straight. Only the approach, transfer and return legs use RRT.
// Recheck the final path at intervals of at most 5 mm before returning success.
Result plan(const Path &waypoints, const Joints &initialJoints, bool welding,
            const Parameters &parameters, std::mt19937 &random, const PoseCheck &check,
            const ExpansionObserver &observe = ExpansionObserver());

double length(const Path &path);

} // namespace planning

#endif
