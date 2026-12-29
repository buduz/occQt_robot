#pragma once

#include <Eigen/Dense>
#include <array>
#include <string>

// All distances are in metres and all angles in radians. Joint vectors use J1..J6.
namespace kinematics
{
constexpr int jointCount = 6;
using Joints = Eigen::Matrix<double, 1, jointCount>;
using Solutions = Eigen::Matrix<double, 8, jointCount>;
using Frames = std::array<Eigen::Matrix4d, jointCount + 1>;

struct JointLimits
{
    Joints lower;
    Joints upper;
};

struct DhParameters
{
    Joints theta;
    Joints d;
    Joints a;
    Joints alpha;
};

// Frames[0] is the world-from-base transform. Frames[6] is the flange, without a tool.
Frames forward(const DhParameters &dh, const Joints &q, const Eigen::Matrix4d &base);

// Analytic spherical-wrist solver for the IRB120 and XB7 DH conventions.
// Rows are ordered by shoulder, elbow and wrist. A zero matrix denotes no solution.
// Use nearestWithinLimits to select a configuration for motion.
Solutions inverse(const DhParameters &dh, const Eigen::Matrix4d &base,
                  const Eigen::Matrix4d &flange);

int nearestSolution(const Solutions &solutions, const Joints &current);

// Select the closest in-range equivalent angles, accounting for full turns.
// Returns false without changing selected when no branch is feasible.
bool nearestWithinLimits(const Solutions &solutions, const Joints &current,
                         const JointLimits &limits, Joints &selected);

// The teach panel uses Rx(angles[2]) * Ry(angles[1]) * Rz(angles[0]) for "xyz".
Eigen::Matrix3d rotationFromRpy(const Eigen::Vector3d &angles, const std::string &order);
Eigen::Vector3d rpyFromRotation(const Eigen::Matrix3d &rotation, const std::string &order);
Eigen::Matrix4d interpolatePose(const Eigen::Matrix4d &start, const Eigen::Matrix4d &end,
                                double fraction);
} // namespace kinematics
