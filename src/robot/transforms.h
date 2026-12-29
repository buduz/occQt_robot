#pragma once

#include "kinematics.h"

#include <QVector>
#include <gp_Trsf.hxx>

// Adapters for code that exchanges OpenCASCADE transforms and Qt joint arrays.
class Transforms
{
public:
    static Eigen::Matrix4d toMatrix(const gp_Trsf &transform);
    static gp_Trsf toTransform(const Eigen::Matrix4d &matrix);
    static Eigen::Vector3d toRpy(const Eigen::Matrix4d &transform, const std::string &order = "xyz",
                                 bool deg = false);
    static Eigen::Matrix3d fromRpy(const Eigen::Vector3d &rpy, const std::string &order = "xyz",
                                   bool deg = false);
    static kinematics::Joints jointValues(const QVector<double> &values);
};
