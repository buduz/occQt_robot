#include "relatedmath.h"

RelatedMath::RelatedMath()
{

}

Eigen::Matrix4d RelatedMath::occ2eigen(gp_Trsf T)
{
    NCollection_Mat4<double> m;
    T.GetMat4(m);
    Eigen::Matrix4d TR;
    TR <<  m.myMat[0],m.myMat[4],m.myMat[8],m.myMat[12],
           m.myMat[1],m.myMat[5],m.myMat[9],m.myMat[13],
           m.myMat[2],m.myMat[6],m.myMat[10],m.myMat[14],
           m.myMat[3],m.myMat[7],m.myMat[11],m.myMat[15];
    return TR;
}

gp_Trsf RelatedMath::eigen2occ(Eigen::Matrix4d T)
{
    gp_Trsf t;
    t.SetValues(T(0,0),T(0,1),T(0,2),T(0,3),
                T(1,0),T(1,1),T(1,2),T(1,3),
                T(2,0),T(2,1),T(2,2),T(2,3));
    return t;
}


Eigen::Vector3d RelatedMath::tr2rpy(const Eigen::Matrix4d& rotationMatrix, const std::string& order, bool deg) {
    Eigen::Vector3d rpy;
    if (order == "xyz" || order == "arm") {
        if (std::abs(std::abs(rotationMatrix(0, 2)) - 1) < 1e-6) {
            rpy(0) = 0;
            if (rotationMatrix(0, 2) > 0) {
                rpy(2) = std::atan2(rotationMatrix(2, 1), rotationMatrix(1, 1)); // R+Y
            } else {
                rpy(2) = -std::atan2(rotationMatrix(1, 0), rotationMatrix(2, 0)); // R-Y
            }
            rpy(1) = std::asin(rotationMatrix(0, 2));
        } else {
            rpy(0) = -std::atan2(rotationMatrix(0, 1), rotationMatrix(0, 0));
            rpy(2) = -std::atan2(rotationMatrix(1, 2), rotationMatrix(2, 2));
//            int k = 0;
//            if (std::abs(rotationMatrix(1, 1)) > std::abs(rotationMatrix(0, 1))) k = 1;
//            if (std::abs(rotationMatrix(2, 2)) > std::abs(rotationMatrix(1, 2))) k = 2;

//            switch (k) {
//            case 0:
//                rpy(1) = std::atan(rotationMatrix(0, 2) * std::cos(rpy(0)) / rotationMatrix(0, 0));
//                break;
//            case 1:
//                rpy(1) = -std::atan(rotationMatrix(0, 2) * std::sin(rpy(0)) / rotationMatrix(0, 1));
//                break;
//            case 2:
//                rpy(1) = -std::atan(rotationMatrix(0, 2) * std::sin(rpy(2)) / rotationMatrix(1, 2));
//                break;
//            }
            int k = 0,max=std::abs(rotationMatrix(0, 0));
            if (std::abs(rotationMatrix(0, 1)) > max)
            {
                k = 1;
                max=std::abs(rotationMatrix(0, 1));
            }
            if (std::abs(rotationMatrix(1, 2)) > max)
            {
                k = 2;
                max=std::abs(rotationMatrix(1, 2));
            }
            if (std::abs(rotationMatrix(2, 2)) > max)
            {
                k = 3;
                max=std::abs(rotationMatrix(1, 2));
            }
            switch (k) {
                case 0:
                    rpy(1) = std::atan(rotationMatrix(0, 2) * std::cos(rpy(0)) / rotationMatrix(0, 0));
                    break;
                case 1:
                    rpy(1) = -std::atan(rotationMatrix(0, 2) * std::sin(rpy(0)) / rotationMatrix(0, 1));
                    break;
                case 2:
                    rpy(1) = -std::atan(rotationMatrix(0, 2) * std::sin(rpy(2)) / rotationMatrix(1, 2));
                    break;
                case 3:
                    rpy(1) = std::atan(rotationMatrix(0, 2) * std::cos(rpy(2)) / rotationMatrix(2, 2));
                    break;
            }
        }
    } else if (order == "zyx" || order == "vehicle") {
        if (std::abs(std::abs(rotationMatrix(2, 1)) - 1) < 1e-6) {
            rpy(0) = 0;
            if (rotationMatrix(2, 1) < 0) {
                rpy(2) = -std::atan2(rotationMatrix(0, 1), rotationMatrix(0, 2)); // R-Y
            } else {
                rpy(2) = std::atan2(-rotationMatrix(0, 1), -rotationMatrix(0, 2)); // R+Y
            }
            rpy(1) = -std::asin(rotationMatrix(2, 1));
        } else {
            rpy(0) = std::atan2(rotationMatrix(2, 0), rotationMatrix(2, 2));
            rpy(2) = std::atan2(rotationMatrix(0, 1), rotationMatrix(1, 1));

            int k = 0;
            if (std::abs(rotationMatrix(0, 0)) > std::abs(rotationMatrix(1, 0))) k = 1;
            if (std::abs(rotationMatrix(1, 1)) > std::abs(rotationMatrix(2, 1))) k = 2;

            switch (k) {
                case 0:
                    rpy(1) = -std::atan(rotationMatrix(2, 1) * std::cos(rpy(2)) / rotationMatrix(0, 0));
                    break;
                case 1:
                    rpy(1) = -std::atan(rotationMatrix(2, 1) * std::sin(rpy(2)) / rotationMatrix(1, 0));
                    break;
                case 2:
                    rpy(1) = -std::atan(rotationMatrix(2, 1) * std::sin(rpy(0)) / rotationMatrix(2, 0));
                    break;
            }
        }
    } else if (order == "yxz" || order == "camera") {
        if (std::abs(std::abs(rotationMatrix(1, 2)) - 1) < 1e-6) {
            rpy(0) = 0;
            if (rotationMatrix(1, 2) < 0) {
                rpy(2) = -std::atan2(rotationMatrix(2, 0), rotationMatrix(0, 0)); // R-Y
            } else {
                rpy(2) = std::atan2(-rotationMatrix(2, 0), -rotationMatrix(2, 1)); // R+Y
            }
            rpy(1) = -std::asin(rotationMatrix(1, 2));
        } else {
            rpy(0) = std::atan2(rotationMatrix(1, 0), rotationMatrix(1, 1));
            rpy(2) = std::atan2(rotationMatrix(0, 2), rotationMatrix(2, 2));

            int k = 0;
            if (std::abs(rotationMatrix(0, 1)) > std::abs(rotationMatrix(1, 1))) k = 1;
            if (std::abs(rotationMatrix(2, 2)) > std::abs(rotationMatrix(0, 2))) k = 2;

            switch (k) {
                case 0:
                    rpy(1) = -std::atan(rotationMatrix(1, 2) * std::sin(rpy(0)) / rotationMatrix(1, 0));
                    break;
                case 1:
                    rpy(1) = -std::atan(rotationMatrix(1, 2) * std::cos(rpy(0)) / rotationMatrix(1, 1));
                    break;
                case 2:
                    rpy(1) = -std::atan(rotationMatrix(1, 2) * std::sin(rpy(2)) / rotationMatrix(0, 2));
                    break;
            }
        }
    }

    if (deg) {
        rpy = rpy * 180 / M_PI;
    }

    return rpy;
}

Eigen::Matrix3d RelatedMath::rpy2tr(const Eigen::Vector3d& rpy, const std::string& order, bool deg) {
    Eigen::Matrix3d R;

    if (deg) {
        Eigen::Vector3d rpy_rad = rpy * M_PI / 180.0;
        if (order == "xyz" || order == "arm") {
            R = Eigen::AngleAxisd(rpy_rad(0), Eigen::Vector3d::UnitX())
                    * Eigen::AngleAxisd(rpy_rad(1), Eigen::Vector3d::UnitY())
                    * Eigen::AngleAxisd(rpy_rad(2), Eigen::Vector3d::UnitZ());
        } else if (order == "zyx" || order == "vehicle") {
            R = Eigen::AngleAxisd(rpy_rad(2), Eigen::Vector3d::UnitZ())
                    * Eigen::AngleAxisd(rpy_rad(1), Eigen::Vector3d::UnitY())
                    * Eigen::AngleAxisd(rpy_rad(0), Eigen::Vector3d::UnitX());
        } else if (order == "yxz" || order == "camera") {
            R = Eigen::AngleAxisd(rpy_rad(1), Eigen::Vector3d::UnitY())
                    * Eigen::AngleAxisd(rpy_rad(0), Eigen::Vector3d::UnitX())
                    * Eigen::AngleAxisd(rpy_rad(2), Eigen::Vector3d::UnitZ());
        }
    } else {
        if (order == "xyz" || order == "arm") {
            R = Eigen::AngleAxisd(rpy(2), Eigen::Vector3d::UnitX())
                    * Eigen::AngleAxisd(rpy(1), Eigen::Vector3d::UnitY())
                    * Eigen::AngleAxisd(rpy(0), Eigen::Vector3d::UnitZ());
        } else if (order == "zyx" || order == "vehicle") {
            R = Eigen::AngleAxisd(rpy(2), Eigen::Vector3d::UnitZ())
                    * Eigen::AngleAxisd(rpy(1), Eigen::Vector3d::UnitY())
                    * Eigen::AngleAxisd(rpy(0), Eigen::Vector3d::UnitX());
        } else if (order == "yxz" || order == "camera") {
            R = Eigen::AngleAxisd(rpy(2), Eigen::Vector3d::UnitY())
                    * Eigen::AngleAxisd(rpy(1), Eigen::Vector3d::UnitX())
                    * Eigen::AngleAxisd(rpy(0), Eigen::Vector3d::UnitZ());
        }
    }

    return R;
}


Eigen::MatrixXd RelatedMath::rad2deg(const Eigen::MatrixXd& radians) {
    return radians * (180.0 / M_PI);
}

int RelatedMath::Find_the_nearest_inverse_solution(Eigen::Matrix<double,8,6> q_arr,QVector<Standard_Real> currentQ)
{
    Eigen::Matrix<double,1,6> Q;
    Q<<currentQ[0],currentQ[1],currentQ[2],currentQ[3],currentQ[4],currentQ[5];
    Eigen::MatrixXd Q_arr(8,6);
    Q_arr<<Q,
           Q,
           Q,
           Q,
           Q,
           Q,
           Q,
           Q;
    Eigen::MatrixXd Q_sub=Q_arr-q_arr;
    Eigen::VectorXd rowSums = Q_sub.cwiseAbs().rowwise().sum();
    double minVal=rowSums.minCoeff();
    int minIndex = (rowSums.array() == minVal).select(Eigen::VectorXd::LinSpaced(rowSums.size(), 0, rowSums.size() - 1), 0).sum();
    return minIndex;

}
