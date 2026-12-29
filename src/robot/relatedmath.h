#pragma once

#include "kinematics.h"

#include <QVector>
#include <gp_Trsf.hxx>

// Adapters for code that exchanges OpenCASCADE transforms and Qt joint arrays.
class RelatedMath
{
public:
    static Eigen::Matrix4d occ2eigen(const gp_Trsf &transform);
    static gp_Trsf eigen2occ(const Eigen::Matrix4d &matrix);
    static Eigen::MatrixXd rad2deg(const Eigen::MatrixXd &radians);
    static Eigen::Vector3d tr2rpy(const Eigen::Matrix4d &transform,
                                  const std::string &order = "xyz", bool deg = false);
    static Eigen::Matrix3d rpy2tr(const Eigen::Vector3d &rpy, const std::string &order = "xyz",
                                  bool deg = false);
    static kinematics::Joints jointValues(const QVector<double> &values);
    static int Find_the_nearest_inverse_solution(const kinematics::Solutions &solutions,
                                                 const QVector<double> &currentQ);
};
