#include "relatedmath.h"
#include <QtMath>
#include <stdexcept>

Eigen::Matrix4d RelatedMath::occ2eigen(const gp_Trsf &transform)
{
    Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
    for (int row = 0; row < 3; ++row)
    {
        for (int col = 0; col < 4; ++col)
        {
            matrix(row, col) = transform.Value(row + 1, col + 1);
        }
    }
    return matrix;
}

gp_Trsf RelatedMath::eigen2occ(const Eigen::Matrix4d &matrix)
{
    gp_Trsf transform;
    transform.SetValues(matrix(0, 0), matrix(0, 1), matrix(0, 2), matrix(0, 3), matrix(1, 0),
                        matrix(1, 1), matrix(1, 2), matrix(1, 3), matrix(2, 0), matrix(2, 1),
                        matrix(2, 2), matrix(2, 3));
    return transform;
}

Eigen::Vector3d RelatedMath::tr2rpy(const Eigen::Matrix4d &transform, const std::string &order,
                                    bool deg)
{
    Eigen::Vector3d rpy = kinematics::rpyFromRotation(transform.topLeftCorner<3, 3>(), order);
    if (deg)
        rpy *= qRadiansToDegrees(1.0);
    return rpy;
}

Eigen::Matrix3d RelatedMath::rpy2tr(const Eigen::Vector3d &rpy, const std::string &order, bool deg)
{
    return kinematics::rotationFromRpy(rpy * (deg ? qDegreesToRadians(1.0) : 1.0), order);
}

Eigen::MatrixXd RelatedMath::rad2deg(const Eigen::MatrixXd &radians)
{
    return radians * qRadiansToDegrees(1.0);
}

kinematics::Joints RelatedMath::jointValues(const QVector<double> &values)
{
    if (values.size() != kinematics::jointCount)
    {
        throw std::invalid_argument("Expected six joint values");
    }
    return Eigen::Map<const kinematics::Joints>(values.constData());
}

int RelatedMath::Find_the_nearest_inverse_solution(const kinematics::Solutions &solutions,
                                                   const QVector<double> &currentQ)
{
    return kinematics::nearestSolution(solutions, jointValues(currentQ));
}
