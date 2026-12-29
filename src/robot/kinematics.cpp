#include "kinematics.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace kinematics
{
namespace
{
constexpr double pi = 3.14159265358979323846;
constexpr double singularityTolerance = 1e-10;

// Standard DH transform: Rz(theta + q) Tz(d) Tx(a) Rx(alpha).
Eigen::Matrix4d jointTransform(const DhParameters &dh, int index, double angle)
{
    const double theta = angle + dh.theta[index];
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    const double ca = std::cos(dh.alpha[index]);
    const double sa = std::sin(dh.alpha[index]);
    Eigen::Matrix4d transform;
    // clang-format off
    transform << c, -s * ca,  s * sa, dh.a[index] * c,
                 s,  c * ca, -c * sa, dh.a[index] * s,
                 0,      sa,      ca, dh.d[index],
                 0,       0,       0, 1;
    // clang-format on
    return transform;
}

void solveWrist(const DhParameters &dh, const Eigen::Matrix3d &rotation, Solutions &result, int row)
{
    Eigen::Matrix3d arm = Eigen::Matrix3d::Identity();
    for (int i = 0; i < 3; ++i)
    {
        arm *= jointTransform(dh, i, result(row, i)).topLeftCorner<3, 3>();
    }
    const Eigen::Matrix3d wrist = arm.transpose() * rotation;
    const double sinMagnitude = std::hypot(wrist(0, 2), wrist(1, 2));
    for (int branch = 0; branch < 2; ++branch)
    {
        const double sign = branch == 0 ? 1.0 : -1.0;
        result(row + branch, 4) = std::atan2(sign * sinMagnitude, wrist(2, 2));
        if (sinMagnitude < singularityTolerance)
        {
            // J4 and J6 are coupled. Fix J4 at zero and solve the remaining rotation.
            result(row + branch, 3) = 0;
            result(row + branch, 5) = std::atan2(-wrist(1, 0), -wrist(1, 1));
        }
        else
        {
            result(row + branch, 3) = std::atan2(-sign * wrist(1, 2), -sign * wrist(0, 2));
            result(row + branch, 5) = std::atan2(sign * wrist(2, 1), -sign * wrist(2, 0));
        }
    }
}

struct AxisOrder
{
    int first, middle, last, parity;
};

AxisOrder axes(const std::string &order)
{
    if (order == "xyz" || order == "arm")
        return {0, 1, 2, 1};
    if (order == "zyx" || order == "vehicle")
        return {2, 1, 0, -1};
    if (order == "yxz" || order == "camera")
        return {1, 0, 2, -1};
    throw std::invalid_argument("Unknown rotation order: " + order);
}
} // namespace

Frames forward(const DhParameters &dh, const Joints &q, const Eigen::Matrix4d &base)
{
    Frames frames;
    frames[0] = base;
    for (int i = 0; i < jointCount; ++i)
    {
        frames[i + 1] = frames[i] * jointTransform(dh, i, q[i]);
    }
    return frames;
}

Solutions inverse(const DhParameters &dh, const Eigen::Matrix4d &base,
                  const Eigen::Matrix4d &flange)
{
    Solutions result = Solutions::Zero();
    const Eigen::Matrix4d target = base.inverse() * flange;
    if (!target.allFinite() || dh.a[1] == 0)
        return result;
    const Eigen::Vector3d wrist = target.topRightCorner<3, 1>() - dh.d[5] * target.col(2).head<3>();
    const double height = wrist.z() - dh.d[0];
    const double azimuth = std::atan2(wrist.y(), wrist.x());
    bool reachable[2] = {false, false};
    for (int shoulder = 0; shoulder < 2; ++shoulder)
    {
        const double q1 = azimuth + shoulder * pi;
        const double radius = wrist.x() * std::cos(q1) + wrist.y() * std::sin(q1) - dh.a[0];
        const double distanceSquared = radius * radius + height * height;
        const double projection =
            (distanceSquared + dh.a[1] * dh.a[1] - dh.a[2] * dh.a[2] - dh.d[3] * dh.d[3]) /
            (2 * dh.a[1]);
        const double discriminant = distanceSquared - projection * projection;
        if (discriminant < -1e-12)
            continue;
        reachable[shoulder] = true;
        const double offset = std::sqrt(std::max(0.0, discriminant));
        for (int elbow = 0; elbow < 2; ++elbow)
        {
            const int row = shoulder * 4 + elbow * 2;
            const double q2 =
                std::atan2(projection, elbow == 0 ? offset : -offset) - std::atan2(height, radius);
            const double x = radius - dh.a[1] * std::sin(q2);
            const double z = height - dh.a[1] * std::cos(q2);
            const double q3 = std::atan2(dh.a[2] * x - dh.d[3] * z, dh.a[2] * z + dh.d[3] * x) - q2;
            result.block<2, 1>(row, 0).setConstant(q1);
            result.block<2, 1>(row, 1).setConstant(q2);
            result.block<2, 1>(row, 2).setConstant(q3);
            solveWrist(dh, target.topLeftCorner<3, 3>(), result, row);
        }
    }
    // The XB7 shoulder offset can make just one side unreachable. Preserve the
    // eight-row API without feeding a fictitious zero pose to nearestSolution.
    if (!reachable[0] && reachable[1])
        result.topRows<4>() = result.bottomRows<4>();
    if (!reachable[1] && reachable[0])
        result.bottomRows<4>() = result.topRows<4>();
    return result;
}

int nearestSolution(const Solutions &solutions, const Joints &current)
{
    Eigen::Index index = 0;
    (solutions.rowwise() - current).cwiseAbs().rowwise().sum().minCoeff(&index);
    return static_cast<int>(index);
}

bool nearestWithinLimits(const Solutions &solutions, const Joints &current,
                         const JointLimits &limits, Joints &selected)
{
    constexpr double turn = 2 * pi;
    constexpr double tolerance = 1e-8; // radians, for roundoff at the joint stops
    if (solutions.isZero() || !solutions.allFinite() || !current.allFinite() ||
        !limits.lower.allFinite() || !limits.upper.allFinite() ||
        (limits.lower.array() > limits.upper.array()).any())
        return false;

    double best = std::numeric_limits<double>::infinity();
    Joints bestJoints;
    for (int row = 0; row < solutions.rows(); ++row)
    {
        Joints candidate = solutions.row(row);
        bool feasible = true;
        for (int i = 0; i < jointCount; ++i)
        {
            // All physically equivalent angles have the form q + k * 2π.
            const double lo = limits.lower[i], hi = limits.upper[i];
            const double first = std::ceil((lo - tolerance - candidate[i]) / turn);
            const double last = std::floor((hi + tolerance - candidate[i]) / turn);
            if (first > last)
            {
                feasible = false;
                break;
            }
            const double nearest = std::round((current[i] - candidate[i]) / turn);
            candidate[i] += turn * std::max(first, std::min(last, nearest));
            candidate[i] = std::max(lo, std::min(hi, candidate[i]));
        }
        if (!feasible)
            continue;
        const double distance = (candidate - current).cwiseAbs().sum();
        if (distance < best)
        {
            best = distance;
            bestJoints = candidate;
        }
    }
    if (!std::isfinite(best))
        return false;
    selected = bestJoints;
    return true;
}

Eigen::Matrix3d rotationFromRpy(const Eigen::Vector3d &angles, const std::string &order)
{
    const AxisOrder axis = axes(order);
    return (Eigen::AngleAxisd(angles[2], Eigen::Vector3d::Unit(axis.first)) *
            Eigen::AngleAxisd(angles[1], Eigen::Vector3d::Unit(axis.middle)) *
            Eigen::AngleAxisd(angles[0], Eigen::Vector3d::Unit(axis.last)))
        .toRotationMatrix();
}

Eigen::Vector3d rpyFromRotation(const Eigen::Matrix3d &rotation, const std::string &order)
{
    const AxisOrder axis = axes(order);
    const int i = axis.first, j = axis.middle, k = axis.last, sign = axis.parity;
    const double cosPitch = std::hypot(rotation(i, i), rotation(i, j));
    const double pitch = std::atan2(sign * rotation(i, k), cosPitch);
    if (cosPitch < singularityTolerance)
    {
        return {0, pitch, std::atan2(sign * rotation(k, j), rotation(j, j))};
    }
    return {std::atan2(-sign * rotation(i, j), rotation(i, i)), pitch,
            std::atan2(-sign * rotation(j, k), rotation(k, k))};
}

Eigen::Matrix4d interpolatePose(const Eigen::Matrix4d &start, const Eigen::Matrix4d &end,
                                double fraction)
{
    Eigen::Matrix4d result = Eigen::Matrix4d::Identity();
    const Eigen::Quaterniond first(start.topLeftCorner<3, 3>());
    const Eigen::Quaterniond last(end.topLeftCorner<3, 3>());
    result.topLeftCorner<3, 3>() = first.slerp(fraction, last).normalized().toRotationMatrix();
    result.topRightCorner<3, 1>() =
        (1 - fraction) * start.topRightCorner<3, 1>() + fraction * end.topRightCorner<3, 1>();
    return result;
}
} // namespace kinematics
