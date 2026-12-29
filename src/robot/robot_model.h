#pragma once

#include "occ_view.h"
#include "robot_types.h"
#include "transforms.h"

#include <AIS_Shape.hxx>
#include <QObject>
#include <TopoDS_Shape.hxx>

// Bridges a model's kinematics, OpenCASCADE presentations and pose notifications.
// The main window owns the models, including the attached tool and equipment.
class RobotModel : public QObject
{
    Q_OBJECT
signals:
    void poseChanged();

public:
    RobotModel(const QString &filePath, OccView *occView);
    void displayLinks();
    void displayTool();

    QVector<gp_Trsf> linkTransforms(const QVector<double> &q) const;
    Eigen::Matrix4d forwardKinematics(const QVector<double> &q, bool isTCP = true) const;
    Eigen::Matrix4d flangeFromTcp(const Eigen::Matrix4d &tcp) const;
    kinematics::Solutions inverseKinematics() const;
    kinematics::Solutions inverseKinematics(const Eigen::Matrix4d &flange) const;

    bool solveTarget(const Eigen::Matrix4d &targetTcp, QVector<double> &next) const;
    bool solveTarget(const Eigen::Matrix4d &targetTcp, const QVector<double> &previous,
                     QVector<double> &next) const;

    void moveJ(const QVector<double> &targetQ);
    void moveJ(const Eigen::Matrix4d &targetTcp);
    void clearMotionTrace();
    // On failure the arm stays at the last successfully simulated pose.
    bool moveL(const Eigen::Matrix4d &targetTcp);
    void addWeldSeam(WeldSeam seam);
    void addWeldTask(const WeldTaskInfo &task);
    void setWaypoints(const QVector<PathPoint> &points);
    void setPlannedPath(const QVector<QVector3D> &path);

    QString filePath;
    QString robotName;
    QString modelKind;
    QString modelFileType;
    QVector<double> theta, d, a, alpha;
    QVector<double> currentQ; // radians
    int dof = 0;
    QString kind;
    QVector<QVector<double>> jointLimits; // degrees
    QVector<double> maxSpeeds;
    QVector<double> maxAccelerations;
    double maxLinearSpeed = 1.0;
    gp_Trsf basePose;   // base pose in world, or tool offset relative to flange
    gp_Trsf flangePose; // flange pose in world
    QVector<TopoDS_Shape> links;
    QVector<Handle(AIS_Shape)> linkShapes;
    RobotModel *tool = nullptr;
    gp_Trsf tcpPose;
    Eigen::Vector3d rpy = Eigen::Vector3d::Zero();
    QVector<RobotModel *> equipment;
    QVector<WeldSeam> weldSeams;
    QVector<WeldTaskInfo> weldTasks;
    QVector<PathPoint> waypoints;
    QVector<QVector3D> plannedPath;
    bool firstDraw = true;
    bool baseDisplayed = false;
    OccView *view = nullptr;

private:
    void readAllLinks();
    kinematics::DhParameters dhParameters() const;
    void displayLink(int index, const gp_Trsf &transform);
    void updateToolPose();
    void moveJoints(const QVector<double> &targetQ, double samplesPerDegree);
    void drawMotionStep();
    QVector<Handle(AIS_Shape)> motionTrace;
};
