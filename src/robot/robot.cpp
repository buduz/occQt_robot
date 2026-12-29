#include "robot.h"

#include "configurationreader.h"
#include "readmodel.h"
#include "teachwidget.h"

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

// The UI displays millimetres and degrees while poses use metres and radians.
kinematics::Joints displayedPose(const gp_Trsf &tcp)
{
    const Eigen::Matrix4d transform = RelatedMath::occ2eigen(tcp);
    kinematics::Joints values;
    values.head<3>() = transform.topRightCorner<3, 1>().transpose() * 1000;
    values.tail<3>() = RelatedMath::tr2rpy(transform, "xyz", true).transpose();
    return values;
}
} // namespace

robot::robot(const QString &filePath, OccView *occView) : filePath(filePath), myoccView(occView)
{
    const ModelConfig config = ModelConfig::load(filePath + "/robot_config.json");
    robotName = config.robotName;
    modelKind = config.modelKind;
    modelFileType = config.modelFileType;
    DOF = config.DOF;
    T0 = config.T0;
    if (modelKind == "robot")
    {
        theta = config.theta;
        d = config.d;
        a = config.a;
        alpha = config.alpha;
        kind = config.kind;
        maxangle = config.maxangle;
        velmax = config.velmax;
        linear_velmax = config.linear_velmax;
        currentQ.fill(0, DOF);
        for (double velocity : velmax)
            accelmax.append(velocity / 0.1);
    }
    readAllLinks(filePath.toUtf8().constData());
}

TopoDS_Shape robot::readSingleLink(Standard_CString path) const
{
    if (modelFileType.compare("stl", Qt::CaseInsensitive) == 0)
    {
        return ReadModel::readStlModel(path);
    }
    if (modelFileType.compare("step", Qt::CaseInsensitive) == 0)
    {
        return ReadModel::readStepModel(path);
    }
    throw std::runtime_error(("Unsupported model type: " + modelFileType).toStdString());
}

void robot::readAllLinks(Standard_CString path)
{
    const QDir directory(QDir(QString::fromUtf8(path)).filePath(modelFileType.toLower()));
    QVector<TopoDS_Shape> shapes;
    QVector<Handle(AIS_Shape)> presentations;
    for (int i = 0; i <= DOF; ++i)
    {
        const QString file = linkFile(directory, i, modelFileType);
        const TopoDS_Shape shape = readSingleLink(file.toUtf8().constData());
        shapes.append(shape);
        presentations.append(new AIS_Shape(shape));
    }
    links.swap(shapes);
    displinks.swap(presentations);
}

kinematics::DhParameters robot::dhParameters() const
{
    return {RelatedMath::jointValues(theta), RelatedMath::jointValues(d),
            RelatedMath::jointValues(a), RelatedMath::jointValues(alpha)};
}

QVector<gp_Trsf> robot::linkTransforms(const QVector<double> &q) const
{
    const auto frames = kinematics::forward(dhParameters(), RelatedMath::jointValues(q),
                                            RelatedMath::occ2eigen(T0));
    QVector<gp_Trsf> result;
    result.reserve(kinematics::jointCount + 1);
    for (const auto &frame : frames)
        result.append(RelatedMath::eigen2occ(frame));
    return result;
}

Eigen::Matrix4d robot::forwardkinematic(const QVector<double> &q, bool isTCP) const
{
    const auto frames = kinematics::forward(dhParameters(), RelatedMath::jointValues(q),
                                            RelatedMath::occ2eigen(T0));
    if (isTCP && isHaveTool && tool)
        return frames.back() * RelatedMath::occ2eigen(tool->T0);
    return frames.back();
}

Eigen::Matrix4d robot::flangeFromTcp(const Eigen::Matrix4d &tcp) const
{
    if (isHaveTool && tool)
        return tcp * RelatedMath::occ2eigen(tool->T0).inverse();
    return tcp;
}

kinematics::Solutions robot::inverkinematic() const
{
    return inverkinematic(RelatedMath::occ2eigen(T06));
}

kinematics::Solutions robot::inverkinematic(const Eigen::Matrix4d &flange) const
{
    return kinematics::inverse(dhParameters(), RelatedMath::occ2eigen(T0), flange);
}

void robot::displayLink(int index, const gp_Trsf &transform)
{
    const auto &context = myoccView->getContext();
    const auto &presentation = displinks.at(index);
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

void robot::updateToolPose()
{
    TCP = T06;
    if (isHaveTool && tool)
    {
        tool->displayLink(0, T06);
        TCP = T06 * tool->T0;
    }
    rpy = RelatedMath::tr2rpy(RelatedMath::occ2eigen(TCP));
}

void robot::dispLinks()
{
    const QVector<gp_Trsf> transforms = linkTransforms(currentQ);
    for (int i = isHaveDrawBase ? 1 : 0; i <= DOF; ++i)
    {
        displayLink(i, transforms.at(i));
    }
    isHaveDrawBase = true;
    T06 = transforms.last();
    updateToolPose();
    if (isTheFirstDraw)
    {
        myoccView->fitAll();
        isTheFirstDraw = false;
    }
    else
    {
        myoccView->Redraw();
    }
}

void robot::dispTool()
{
    updateToolPose();
    myoccView->Redraw();
}

void robot::disEquipment()
{
    if (equipment.isEmpty())
        return;
    robot *model = equipment.last();
    model->displayLink(0, model->T0);
    myoccView->Redraw();
}

void robot::clearMotionTrace()
{
    for (const auto &segment : motionTrace)
        myoccView->getContext()->Remove(segment, false);
    motionTrace.clear();
}

void robot::drawMotionStep()
{
    const gp_Pnt previous(TCP.TranslationPart());
    dispLinks();
    updataTeachWidget1();
    updataTeachWidget2();
    updataCurrentPosDock();

    const gp_Pnt current(TCP.TranslationPart());
    if (current.Distance(previous) > Precision::Confusion())
    {
        const Handle(AIS_Shape) segment =
            new AIS_Shape(BRepBuilderAPI_MakeEdge(previous, current).Edge());
        motionTrace.append(segment);
        myoccView->getContext()->Display(segment, true);
    }
    QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
}

bool robot::solveTarget(const Eigen::Matrix4d &targetTcp, QVector<double> &next) const
{
    return solveTarget(targetTcp, currentQ, next);
}

bool robot::solveTarget(const Eigen::Matrix4d &targetTcp, const QVector<double> &previous,
                        QVector<double> &next) const
{
    if (DOF != kinematics::jointCount || previous.size() != DOF || maxangle.size() != DOF)
        return false;
    kinematics::JointLimits limits;
    for (int i = 0; i < DOF; ++i)
    {
        const auto &range = maxangle.at(i);
        if (range.size() != 2)
            return false;
        limits.lower[i] = qDegreesToRadians(range[0]);
        limits.upper[i] = qDegreesToRadians(range[1]);
    }
    const auto solutions = inverkinematic(flangeFromTcp(targetTcp));
    kinematics::Joints selected;
    if (!kinematics::nearestWithinLimits(solutions, RelatedMath::jointValues(previous), limits,
                                         selected))
        return false;
    next.resize(DOF);
    for (int i = 0; i < DOF; ++i)
        next[i] = selected[i];
    return true;
}

void robot::moveJoints(const QVector<double> &targetQ, double samplesPerDegree)
{
    const auto start = RelatedMath::jointValues(currentQ);
    const kinematics::Joints delta = RelatedMath::jointValues(targetQ) - start;
    const double distance = delta.cwiseAbs().maxCoeff();
    if (!delta.allFinite() || distance == 0)
        return;
    const int steps = std::max(1, qCeil(qRadiansToDegrees(distance) * samplesPerDegree));
    for (int i = 1; i <= steps; ++i)
    {
        const double fraction = static_cast<double>(i) / steps;
        for (int joint = 0; joint < DOF; ++joint)
        {
            currentQ[joint] = start[joint] + fraction * delta[joint];
        }
        drawMotionStep();
    }
}

void robot::MoveJ(const QVector<double> &targetQ)
{
    moveJoints(targetQ, 2.0);
}

void robot::MoveJ(const Eigen::Matrix4d &targetTcp)
{
    QVector<double> targetQ;
    if (solveTarget(targetTcp, targetQ))
        moveJoints(targetQ, 1.0);
}

bool robot::MoveL(const Eigen::Matrix4d &targetTcp, bool /*isPriorityComputationSequence*/)
{
    constexpr double stepLength = 0.005; // metres
    const Eigen::Matrix4d start = RelatedMath::occ2eigen(TCP);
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

void robot::getTeach(teachWidget *joints, teachWidget *pose)
{
    teachwidget1 = joints;
    teachwidget2 = pose;
}

void robot::getCurrentPosDock(QTableWidget *table)
{
    TableQWidget = table;
}

void robot::updataTeachWidget1()
{
    if (!teachwidget1)
        return;
    for (int i = 0; i < DOF; ++i)
    {
        teachwidget1->setValue(i, qRadiansToDegrees(currentQ.at(i)));
    }
}

void robot::updataTeachWidget2()
{
    if (!teachwidget2)
        return;
    const auto values = displayedPose(TCP);
    for (int i = 0; i < values.size(); ++i)
        teachwidget2->setValue(i, values[i]);
}

void robot::updataCurrentPosDock()
{
    if (!TableQWidget)
        return;
    const auto values = displayedPose(TCP);
    for (int i = 0; i < values.size(); ++i)
    {
        auto *item = TableQWidget->item(1, i);
        if (!item)
        {
            item = new QTableWidgetItem;
            item->setTextAlignment(Qt::AlignCenter);
            TableQWidget->setItem(1, i, item);
        }
        item->setText(QString::number(values[i], 'f', 3));
    }
}

void robot::setWeldSeam(weldSeam seam)
{
    seam.weldSeamIndex = myweldSeam.size() + 1;
    myweldSeam.append(seam);
}

void robot::setWeldTaskInfo(const weldTaskInfo &task)
{
    myweldTaskInfo.append(task);
}

void robot::setPathPoints(const QVector<pathPoint> &points)
{
    myPathPoints = points;
}

void robot::setGOPath(const QVector<QVector3D> &path)
{
    myGOPath = path;
}
