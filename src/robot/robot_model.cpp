#include "robot_model.h"

#include "model_config.h"
#include "model_io.h"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <Precision.hxx>
#include <QCoreApplication>
#include <QDir>
#include <QEventLoop>
#include <QtMath>
#include <TopoDS_Edge.hxx>
#include <algorithm>
#include <gp_Pnt.hxx>
#include <limits>
#include <stdexcept>

namespace
{
QString linkFile(const QDir &directory, int index, const QString &fileType)
{
    const QString fileName = QStringLiteral("link%1.%2").arg(index).arg(fileType);
    if (directory.exists(fileName))
        return directory.filePath(fileName);

    // Some exported models use upper-case file extensions on case-sensitive hosts.
    const QStringList matches = directory.entryList(QStringList(fileName), QDir::Files);
    if (matches.size() == 1)
        return directory.filePath(matches.front());
    throw std::runtime_error(QStringLiteral("Missing or ambiguous model: %1")
                                 .arg(directory.filePath(fileName))
                                 .toStdString());
}

} // namespace

RobotModel::RobotModel(const QString &filePath, OccView *occView)
    : filePath(filePath), view(occView)
{
    const ModelConfig config = ModelConfig::load(filePath + "/robot_config.json");
    robotName = config.robotName;
    modelKind = config.modelKind;
    modelFileType = config.modelFileType;
    dof = config.dof;
    basePose = config.basePose;
    if (modelKind == "robot")
    {
        theta = config.theta;
        d = config.d;
        a = config.a;
        alpha = config.alpha;
        kind = config.kind;
        jointLimits = config.jointLimits;
        maxSpeeds = config.maxSpeeds;
        maxLinearSpeed = config.maxLinearSpeed;
        currentQ.fill(0, dof);
        for (double velocity : maxSpeeds)
            maxAccelerations.append(velocity / 0.1);
    }
    readAllLinks();
}

void RobotModel::readAllLinks()
{
    const QDir directory(QDir(filePath).filePath(modelFileType.toLower()));
    const auto read =
        modelFileType.toLower() == "stl" ? ReadModel::readStlModel : ReadModel::readStepModel;
    QVector<TopoDS_Shape> shapes;
    QVector<Handle(AIS_Shape)> presentations;
    for (int i = 0; i <= dof; ++i)
    {
        const QString file = linkFile(directory, i, modelFileType);
        const TopoDS_Shape shape = read(file.toUtf8().constData());
        shapes.append(shape);
        presentations.append(new AIS_Shape(shape));
    }
    links.swap(shapes);
    linkShapes.swap(presentations);
}

kinematics::DhParameters RobotModel::dhParameters() const
{
    return {Transforms::jointValues(theta), Transforms::jointValues(d), Transforms::jointValues(a),
            Transforms::jointValues(alpha)};
}

QVector<gp_Trsf> RobotModel::linkTransforms(const QVector<double> &q) const
{
    const auto frames = kinematics::forward(dhParameters(), Transforms::jointValues(q),
                                            Transforms::toMatrix(basePose));
    QVector<gp_Trsf> result;
    result.reserve(kinematics::jointCount + 1);
    for (const auto &frame : frames)
        result.append(Transforms::toTransform(frame));
    return result;
}

Eigen::Matrix4d RobotModel::forwardKinematics(const QVector<double> &q, bool isTCP) const
{
    const auto frames = kinematics::forward(dhParameters(), Transforms::jointValues(q),
                                            Transforms::toMatrix(basePose));
    if (isTCP && tool)
        return frames.back() * Transforms::toMatrix(tool->basePose);
    return frames.back();
}

Eigen::Matrix4d RobotModel::flangeFromTcp(const Eigen::Matrix4d &tcp) const
{
    if (tool)
        return tcp * Transforms::toMatrix(tool->basePose).inverse();
    return tcp;
}

kinematics::Solutions RobotModel::inverseKinematics() const
{
    return inverseKinematics(Transforms::toMatrix(flangePose));
}

kinematics::Solutions RobotModel::inverseKinematics(const Eigen::Matrix4d &flange) const
{
    return kinematics::inverse(dhParameters(), Transforms::toMatrix(basePose), flange);
}

void RobotModel::displayLink(int index, const gp_Trsf &transform)
{
    const auto &context = view->getContext();
    const auto &presentation = linkShapes.at(index);
    presentation->SetShape(BRepBuilderAPI_Transform(links.at(index), transform).Shape());
    if (context->IsDisplayed(presentation))
    {
        context->Redisplay(presentation, false);
    }
    else
    {
        context->Display(presentation, false);
    }
}

void RobotModel::updateToolPose()
{
    tcpPose = flangePose;
    if (tool)
    {
        tool->displayLink(0, flangePose);
        tcpPose = flangePose * tool->basePose;
    }
    rpy = Transforms::toRpy(Transforms::toMatrix(tcpPose));
    emit poseChanged();
}

void RobotModel::displayLinks()
{
    const QVector<gp_Trsf> transforms = linkTransforms(currentQ);
    for (int i = baseDisplayed ? 1 : 0; i <= dof; ++i)
    {
        displayLink(i, transforms.at(i));
    }
    baseDisplayed = true;
    flangePose = transforms.last();
    updateToolPose();
    if (firstDraw)
    {
        view->fitAll();
        firstDraw = false;
    }
    else
    {
        view->redraw();
    }
}

void RobotModel::displayTool()
{
    updateToolPose();
    view->redraw();
}

void RobotModel::clearMotionTrace()
{
    for (const auto &segment : motionTrace)
        view->getContext()->Remove(segment, false);
    motionTrace.clear();
}

void RobotModel::drawMotionStep()
{
    const gp_Pnt previous(tcpPose.TranslationPart());
    displayLinks();
    const gp_Pnt current(tcpPose.TranslationPart());
    if (current.Distance(previous) > Precision::Confusion())
    {
        const Handle(AIS_Shape) segment =
            new AIS_Shape(BRepBuilderAPI_MakeEdge(previous, current).Edge());
        motionTrace.append(segment);
        view->getContext()->Display(segment, true);
    }
    QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
}

bool RobotModel::solveTarget(const Eigen::Matrix4d &targetTcp, QVector<double> &next) const
{
    return solveTarget(targetTcp, currentQ, next);
}

bool RobotModel::solveTarget(const Eigen::Matrix4d &targetTcp, const QVector<double> &previous,
                             QVector<double> &next) const
{
    if (dof != kinematics::jointCount || previous.size() != dof || jointLimits.size() != dof)
        return false;
    kinematics::JointLimits limits;
    for (int i = 0; i < dof; ++i)
    {
        const auto &range = jointLimits.at(i);
        if (range.size() != 2)
            return false;
        limits.lower[i] = qDegreesToRadians(range[0]);
        limits.upper[i] = qDegreesToRadians(range[1]);
    }
    const auto solutions = inverseKinematics(flangeFromTcp(targetTcp));
    kinematics::Joints selected;
    if (!kinematics::nearestWithinLimits(solutions, Transforms::jointValues(previous), limits,
                                         selected))
        return false;
    next.resize(dof);
    for (int i = 0; i < dof; ++i)
        next[i] = selected[i];
    return true;
}

void RobotModel::moveJoints(const QVector<double> &targetQ, double samplesPerDegree)
{
    const auto start = Transforms::jointValues(currentQ);
    const kinematics::Joints delta = Transforms::jointValues(targetQ) - start;
    const double distance = delta.cwiseAbs().maxCoeff();
    if (!delta.allFinite() || distance == 0)
        return;
    const int steps = std::max(1, qCeil(qRadiansToDegrees(distance) * samplesPerDegree));
    for (int i = 1; i <= steps; ++i)
    {
        const double fraction = static_cast<double>(i) / steps;
        for (int joint = 0; joint < dof; ++joint)
        {
            currentQ[joint] = start[joint] + fraction * delta[joint];
        }
        drawMotionStep();
    }
}

void RobotModel::moveJ(const QVector<double> &targetQ)
{
    moveJoints(targetQ, 2.0);
}

void RobotModel::moveJ(const Eigen::Matrix4d &targetTcp)
{
    QVector<double> targetQ;
    if (solveTarget(targetTcp, targetQ))
        moveJoints(targetQ, 1.0);
}

bool RobotModel::moveL(const Eigen::Matrix4d &targetTcp)
{
    constexpr double stepLength = 0.005; // metres
    const Eigen::Matrix4d start = Transforms::toMatrix(tcpPose);
    if (!targetTcp.allFinite())
        return false;
    if (start.isApprox(targetTcp))
        return true;
    const double distance =
        (targetTcp.topRightCorner<3, 1>() - start.topRightCorner<3, 1>()).norm();
    if (!std::isfinite(distance) || distance / stepLength >= std::numeric_limits<int>::max() - 1)
        return false;
    const int steps = std::max(1, qCeil(distance / stepLength));
    for (int i = 1; i <= steps; ++i)
    {
        const double fraction = static_cast<double>(i) / steps;
        const auto pose = kinematics::interpolatePose(start, targetTcp, fraction);
        if (!solveTarget(pose, currentQ))
            return false;
        drawMotionStep();
    }
    return true;
}

void RobotModel::addWeldSeam(WeldSeam seam)
{
    seam.weldSeamIndex = weldSeams.size() + 1;
    weldSeams.append(seam);
}

void RobotModel::addWeldTask(const WeldTaskInfo &task)
{
    weldTasks.append(task);
}

void RobotModel::setWaypoints(const QVector<PathPoint> &points)
{
    waypoints = points;
}

void RobotModel::setPlannedPath(const QVector<QVector3D> &path)
{
    plannedPath = path;
}
