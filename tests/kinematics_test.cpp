#include "kinematics.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace
{
using namespace kinematics;
constexpr double pi = 3.14159265358979323846;

void check(bool condition, const char *message)
{
    if (!condition)
        throw std::runtime_error(message);
}

// The same offsets as the two robot_config.json files, in radians and metres.
DhParameters parameters(bool xb7)
{
    DhParameters dh;
    dh.theta << 0, -pi / 2, 0, 0, 0, pi;
    dh.alpha << -pi / 2, 0, -pi / 2, pi / 2, -pi / 2, 0;
    if (xb7)
    {
        dh.a << 0.030, 0.340, 0.035, 0, 0, 0;
        dh.d << 0.380, 0, 0, 0.335, 0, 0.083;
    }
    else
    {
        dh.a << 0, 0.270, 0.070, 0, 0, 0;
        dh.d << 0.290, 0, 0, 0.302, 0, 0.072;
    }
    return dh;
}

void checkRoundTrip(const DhParameters &dh, const Eigen::Matrix4d &base, const Joints &q)
{
    const Frames frames = forward(dh, q, base);
    check(frames.front().isApprox(base), "Incorrect base frame");
    const Solutions solutions = inverse(dh, base, frames.back());
    check(solutions.allFinite() && !solutions.isZero(), "Missing inverse solution");
    for (int row = 0; row < solutions.rows(); ++row)
    {
        const Eigen::Matrix4d pose = forward(dh, solutions.row(row), base).back();
        check(pose.isApprox(frames.back(), 1e-9), "Inverse result gives the wrong flange pose");
    }
}

void checkModel(bool xb7)
{
    const DhParameters dh = parameters(xb7);
    Eigen::Matrix4d base = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d home;
    // clang-format off
    home <<  0, 0, 1, xb7 ? 0.448 : 0.374,
             0, 1, 0, 0,
            -1, 0, 0, xb7 ? 0.755 : 0.630,
             0, 0, 0, 1;
    // clang-format on
    check(forward(dh, Joints::Zero(), base).back().isApprox(home), "Incorrect home pose");
    checkRoundTrip(dh, base, Joints::Zero());

    Joints q;
    q << 0.25, -0.3, 0.2, -0.6, 0.7, 0.1;
    checkRoundTrip(dh, base, q);
    // Independent reference from the original Rz * Tz * Tx * Rx chain.
    Eigen::Matrix4d reference;
    // clang-format off
    reference << -0.4658353375943, -0.1035850847667,  0.8787875559328, xb7 ? 0.3242319927436 : 0.2703413640539,
                 -0.4773994981283,  0.8656089993873, -0.1510323785374, xb7 ? 0.0516298543911 : 0.0419989782212,
                 -0.7450417152316, -0.4898889572073, -0.4526827279354, xb7 ? 0.7355110802455 : 0.6151476790494,
                  0,                0,                0,                1;
    // clang-format on
    check(forward(dh, q, base).back().isApprox(reference, 1e-12), "Incorrect nonzero pose");
    const Solutions solutions = inverse(dh, base, forward(dh, q, base).back());
    check(solutions.row(nearestSolution(solutions, q)).isApprox(q), "Nearest solution changed");
    base.topLeftCorner<3, 3>() =
        Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitY()).toRotationMatrix();
    base.topRightCorner<3, 1>() << 0.5, 0.2, -0.45;
    checkRoundTrip(dh, base, q);
    q[4] = 0;
    checkRoundTrip(dh, base, q);
    q[4] = pi;
    checkRoundTrip(dh, base, q);

    // At full stretch only one of the XB7 shoulder branches is reachable.
    q << 0, pi / 2, -std::atan2(dh.d[3], dh.a[2]), 0, 0.25, 0;
    checkRoundTrip(dh, base, q);
    home(0, 3) = 10;
    check(inverse(dh, base, home).isZero(), "Unreachable target returned a solution");
}

void checkModelLimits(bool xb7)
{
    JointLimits limits;
    if (xb7)
    {
        limits.lower << -170, -96, -195, -170, -120, -360;
        limits.upper << 170, 135, 65, 170, 120, 360;
    }
    else
    {
        limits.lower << -165, -110, -110, -160, -120, -400;
        limits.upper << 165, 110, 70, 160, 120, 400;
    }
    limits.lower *= pi / 180;
    limits.upper *= pi / 180;

    const auto dh = parameters(xb7);
    const Eigen::Matrix4d base = Eigen::Matrix4d::Identity();
    const auto home = forward(dh, Joints::Zero(), base).back();
    Joints selected;
    check(nearestWithinLimits(inverse(dh, base, home), Joints::Zero(), limits, selected) &&
              selected.isZero(1e-8),
          "Home pose must be feasible at the wrist singularity");

    // Spintec tool offset with its rounded Y rotation normalized to a rigid transform.
    Eigen::Matrix4d tool = Eigen::Matrix4d::Identity();
    tool.topLeftCorner<3, 3>() = rotationFromRpy({0, std::atan2(0.6157, 0.7880), 0}, "xyz");
    tool.topRightCorner<3, 1>() << 0.0318, 0, 0.229757;
    Joints q;
    q << 0.25, -0.3, 0.2, -0.6, 0.7, 6.1;
    const Eigen::Matrix4d tcp = forward(dh, q, base).back() * tool;
    check(nearestWithinLimits(inverse(dh, base, tcp * tool.inverse()), q, limits, selected) &&
              selected.isApprox(q, 1e-9),
          "Tool offset or multi-turn J6 changed the selected pose");
}

void checkLimits()
{
    const JointLimits limits{Joints::Constant(-1), Joints::Constant(1)};
    Solutions rows = Solutions::Zero();
    rows.col(0).setConstant(1.1);
    Joints selected = Joints::Ones();
    check(!nearestWithinLimits(rows, Joints::Zero(), limits, selected) && selected.isOnes(),
          "Out-of-range solutions must leave the output unchanged");
    check(!nearestWithinLimits(Solutions::Zero(), Joints::Zero(), limits, selected),
          "Unreachable pose sentinel must not become a zero-joint command");

    // The closest row is above its mechanical stop. Select a farther valid solution.
    rows.row(3).setConstant(0.5);
    rows(3, 0) += 2 * pi;
    rows(3, 1) -= 2 * pi;
    check(nearestWithinLimits(rows, Joints::Zero(), limits, selected) &&
              selected.isApprox(Joints::Constant(0.5)),
          "Limit filtering must precede nearest-solution selection");

    rows.row(3).setZero();
    rows(3, 0) = 1 + 5e-9;
    rows(3, 1) = -1 - 5e-9;
    check(nearestWithinLimits(rows, Joints::Zero(), limits, selected) && selected[0] == 1 &&
              selected[1] == -1,
          "Numerical noise at a joint stop must be snapped to the stop");
    rows(3, 0) = 1 + 1e-6;
    check(!nearestWithinLimits(rows, Joints::Zero(), limits, selected),
          "A real limit violation must not be clamped into a solution");
}

void checkOrientation()
{
    for (const char *order : {"xyz", "zyx", "yxz"})
    {
        for (double pitch : {0.2, -pi / 2, pi / 2})
        {
            const Eigen::Matrix3d rotation = rotationFromRpy({0.7, pitch, -0.4}, order);
            const Eigen::Vector3d angles = rpyFromRotation(rotation, order);
            check(rotationFromRpy(angles, order).isApprox(rotation),
                  "Euler angle round trip failed");
        }
    }
    Eigen::Matrix4d start = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d end = start;
    end.topLeftCorner<3, 3>() = rotationFromRpy({pi / 2, 0, 0}, "xyz");
    end(0, 3) = 0.01;
    const Eigen::Matrix4d mid = interpolatePose(start, end, 0.5);
    check(std::abs(mid(0, 3) - 0.005) < 1e-12, "Incorrect position interpolation");
    check(mid.topLeftCorner<3, 3>().isApprox(rotationFromRpy({pi / 4, 0, 0}, "xyz")),
          "Incorrect rotation interpolation");
    check(interpolatePose(start, end, 1).isApprox(end), "MoveL does not reach the target");
}
} // namespace

int main()
{
    try
    {
        checkModel(false);
        checkModel(true);
        checkModelLimits(false);
        checkModelLimits(true);
        checkLimits();
        checkOrientation();
        kinematics::Solutions tied = kinematics::Solutions::Ones();
        tied.row(4).setZero();
        tied.row(6).setZero();
        check(kinematics::nearestSolution(tied, kinematics::Joints::Zero()) == 4,
              "Equidistant rows must select the first match");
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
    std::cout << "IRB120 and XB7 kinematics checks passed\n";
    return 0;
}
