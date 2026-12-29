#pragma once

#include "occView.h"
#include "relatedmath.h"
#include "robottypes.h"

#include <AIS_Shape.hxx>
#include <QObject>
#include <TopoDS_Shape.hxx>

// Bridges a model's kinematics, OpenCASCADE presentations and pose notifications.
// The main window owns the models, including the attached tool and equipment.
class robot : public QObject
{
    Q_OBJECT
signals:
    void poseChanged();

public:
    robot(const QString &filePath, OccView *occView);
    void dispLinks();
    void dispTool();

    QVector<gp_Trsf> linkTransforms(const QVector<double> &q) const;
    Eigen::Matrix4d forwardkinematic(const QVector<double> &q, bool isTCP = true) const;
    Eigen::Matrix4d flangeFromTcp(const Eigen::Matrix4d &tcp) const;
    kinematics::Solutions inverkinematic() const;
    kinematics::Solutions inverkinematic(const Eigen::Matrix4d &flange) const;

    bool solveTarget(const Eigen::Matrix4d &targetTcp, QVector<double> &next) const;
    bool solveTarget(const Eigen::Matrix4d &targetTcp, const QVector<double> &previous,
                     QVector<double> &next) const;

    void MoveJ(const QVector<double> &targetQ);
    void MoveJ(const Eigen::Matrix4d &targetTcp);
    void clearMotionTrace();
    // On failure the arm stays at the last successfully simulated pose.
    bool MoveL(const Eigen::Matrix4d &targetTcp);
    void setWeldSeam(weldSeam seam);
    void setWeldTaskInfo(const weldTaskInfo &task);
    void setPathPoints(const QVector<pathPoint> &points);
    void setGOPath(const QVector<QVector3D> &path);

    QString filePath;
    QString robotName;
    QString modelKind;
    QString modelFileType;
    QVector<double> theta, d, a, alpha;
    QVector<double> currentQ; // radians
    int DOF = 0;
    QString kind;
    QVector<QVector<double>> maxangle; // degrees
    QVector<double> velmax;
    QVector<double> accelmax;
    double linear_velmax = 1.0;
    gp_Trsf T0;  // base pose in world, or tool offset relative to flange
    gp_Trsf T06; // flange pose in world
    QVector<TopoDS_Shape> links;
    QVector<Handle(AIS_Shape)> displinks;
    robot *tool = nullptr;
    gp_Trsf TCP;
    Eigen::Vector3d rpy = Eigen::Vector3d::Zero();
    QVector<robot *> equipment;
    QVector<weldSeam> myweldSeam;
    QVector<weldTaskInfo> myweldTaskInfo;
    QVector<pathPoint> myPathPoints;
    QVector<QVector3D> myGOPath;
    bool isTheFirstDraw = true;
    bool isHaveDrawBase = false;
    OccView *myoccView = nullptr;
private:
    void readAllLinks();
    kinematics::DhParameters dhParameters() const;
    void displayLink(int index, const gp_Trsf &transform);
    void updateToolPose();
    void moveJoints(const QVector<double> &targetQ, double samplesPerDegree);
    void drawMotionStep();
    QVector<Handle(AIS_Shape)> motionTrace;
};
