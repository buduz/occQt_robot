#ifndef RELATEDMATH_H
#define RELATEDMATH_H

#include <Eigen>
#include <NCollection_Mat4.hxx>
#include <gp_Trsf.hxx>
#include <QVector>

class RelatedMath
{
public:
    RelatedMath();
    static Eigen::Matrix4d occ2eigen(gp_Trsf T);
    static gp_Trsf eigen2occ(Eigen::Matrix4d T);
    static Eigen::MatrixXd rad2deg(const Eigen::MatrixXd& radians);
    static Eigen::Vector3d tr2rpy(const Eigen::Matrix4d& rotationMatrix, const std::string& order = "xyz", bool deg = false);
    static Eigen::Matrix3d rpy2tr(const Eigen::Vector3d& rpy, const std::string& order = "xyz", bool deg = false);
    static int Find_the_nearest_inverse_solution(Eigen::Matrix<double,8,6>,QVector<Standard_Real> currentQ);

};

#endif // RELATEDMATH_H
