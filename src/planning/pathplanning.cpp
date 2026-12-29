#include "pathplanning.h"

#include "modeling.h"
#include "occQt.h"
#include "occView.h"
#include "robot.h"

#include <AIS_Line.hxx>
#include <AIS_Point.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <Geom_CartesianPoint.hxx>
#include <Precision.hxx>
#include <Prs3d_PointAspect.hxx>
#include <Standard_Failure.hxx>
#include <TopOpeBRep_ShapeIntersector.hxx>

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QProgressDialog>
#include <QPushButton>
#include <QSpinBox>
#include <QVBoxLayout>
#include <stdexcept>

namespace
{

bool intersects(const TopoDS_Shape &link, const gp_Trsf &transform,
                const QVector<TopoDS_Shape> &obstacles)
{
    const TopoDS_Shape placed = BRepBuilderAPI_Transform(link, transform).Shape();
    for (const auto &obstacle : obstacles)
    {
        TopOpeBRep_ShapeIntersector intersector;
        intersector.InitIntersection(placed, obstacle);
        if (intersector.MoreIntersection())
            return true;
    }
    return false;
}

// A planning run keeps the first waypoint's TCP orientation. Geometry is
// transformed transiently and never inserted into the interactive scene.
class RobotPoseCheck
{
public:
    RobotPoseCheck(robot &arm, const QVector<newModel> &models) : arm(arm)
    {
        if (arm.DOF != 6 || arm.links.size() < 7 || arm.myPathPoints.size() < 2 ||
            arm.myPathPoints.first().Q.size() != 6 ||
            (arm.isHaveTool && (!arm.tool || arm.tool->links.isEmpty())))
            throw std::runtime_error("请检查六轴机器人、工具和起点关节角。");

        tcp = arm.forwardkinematic(arm.myPathPoints.first().Q);
        for (const auto *equipment : arm.equipment)
        {
            if (!equipment || equipment->displinks.isEmpty())
                throw std::runtime_error("工件模型尚未加载。");
            addObstacle(equipment->displinks.first());
        }
        for (const auto &model : models)
            addObstacle(model.shape);
    }

    bool operator()(const QVector3D &point, const planning::Joints &previous,
                    planning::Joints &next) const
    {
        Eigen::Matrix4d target = tcp;
        target(0, 3) = point.x();
        target(1, 3) = point.y();
        target(2, 3) = point.z();
        if (!arm.solveTarget(target, previous, next))
            return false;

        if (obstacles.isEmpty())
            return true;

        const auto transforms = arm.linkTransforms(next);
        if (transforms.size() != 7)
            return false;
        // As in the original simulation, the base and the first link are excluded.
        for (int i = 2; i < transforms.size(); ++i)
        {
            if (intersects(arm.links[i], transforms[i], obstacles))
                return false;
        }
        return !arm.isHaveTool ||
               !intersects(arm.tool->links.first(), transforms.last(), obstacles);
    }

private:
    void addObstacle(const Handle(AIS_Shape) & shape)
    {
        if (shape.IsNull() || shape->Shape().IsNull())
            throw std::runtime_error("障碍物模型无效。");
        obstacles.append(shape->Shape());
    }

    robot &arm;
    Eigen::Matrix4d tcp;
    QVector<TopoDS_Shape> obstacles;
};

struct Statistics
{
    int successes = 0;
    double iterations = 0;
    double seconds = 0;
    double rawMetres = 0;
    double optimizedMetres = 0;
    double rawPoints = 0;
    double optimizedPoints = 0;

    void add(const planning::Result &path, double duration)
    {
        ++successes;
        iterations += path.iterations;
        seconds += duration;
        rawMetres += planning::length(path.raw);
        optimizedMetres += planning::length(path.optimized);
        rawPoints += path.raw.size();
        optimizedPoints += path.optimized.size();
    }
};

QDoubleSpinBox *distanceField(double minimum, double metres)
{
    auto *field = new QDoubleSpinBox;
    field->setRange(minimum, 100);
    field->setSuffix(" mm");
    field->setValue(metres * 1000);
    return field;
}

QLineEdit *resultField(QGridLayout *layout, int row, int column, const QString &label)
{
    auto *field = new QLineEdit;
    field->setReadOnly(true);
    layout->addWidget(new QLabel(label), row, column);
    layout->addWidget(field, row, column + 1);
    return field;
}

Handle(Geom_CartesianPoint) geometryPoint(const QVector3D &point)
{
    return new Geom_CartesianPoint(point.x(), point.y(), point.z());
}

Handle(AIS_Line) lineBetween(const QVector3D &from, const QVector3D &to, Quantity_NameOfColor color)
{
    Handle(AIS_Line) line = new AIS_Line(geometryPoint(from), geometryPoint(to));
    line->SetColor(color);
    line->SetWidth(3.);
    return line;
}

} // namespace

PathPlanning::PathPlanning(QWidget *parent, robot *arm, occQt *window)
    : QDialog(parent), arm(arm), window(window)
{
    if (!arm || !window || !window->myOccView)
    {
        deleteLater();
        return;
    }
    setWindowTitle("路径规划");
    setAttribute(Qt::WA_DeleteOnClose);
    setWindowModality(Qt::WindowModal);
    auto *layout = new QVBoxLayout(this);
    auto *selection = new QFormLayout;
    auto *mode = new QComboBox;
    mode->addItems({"RRT", "RRT_test（200 次统计）"});
    selection->addRow("当前操纵的机器人", new QLabel(arm->robotName));
    selection->addRow("当前路径规划算法", mode);
    layout->addLayout(selection);

    const planning::Parameters defaults;
    auto *parameters = new QGroupBox("算法参数");
    auto *fields = new QGridLayout(parameters);
    auto *tolerance = distanceField(0, defaults.goalTolerance);
    auto *step = distanceField(0.01, defaults.step);
    auto *limit = new QSpinBox;
    limit->setRange(1, 100000);
    limit->setValue(defaults.maxIterations);
    auto *bias = new QSpinBox;
    bias->setRange(0, 100);
    bias->setSuffix("%");
    bias->setValue(qRound(defaults.goalBias * 100));
    auto *start = new QPushButton("开始路径规划");
    fields->addWidget(new QLabel("阈值"), 0, 0);
    fields->addWidget(tolerance, 0, 1);
    fields->addWidget(new QLabel("步长"), 0, 2);
    fields->addWidget(step, 0, 3);
    fields->addWidget(new QLabel("每段最大迭代次数"), 1, 0);
    fields->addWidget(limit, 1, 1);
    fields->addWidget(new QLabel("目标偏置概率"), 1, 2);
    fields->addWidget(bias, 1, 3);
    fields->addWidget(start, 2, 0, 1, 4);
    layout->addWidget(parameters);

    results = new QGroupBox("路径规划结果");
    auto *grid = new QGridLayout(results);
    iterations = resultField(grid, 0, 0, "实际迭代次数");
    elapsed = resultField(grid, 0, 2, "路径规划时间");
    rawLength = resultField(grid, 1, 0, "优化前路径长度");
    rawCount = resultField(grid, 1, 2, "关键点数量");
    optimizedLength = resultField(grid, 2, 0, "优化后路径长度");
    optimizedCount = resultField(grid, 2, 2, "关键点数量");
    layout->addWidget(results);

    connect(start, &QPushButton::clicked, this,
            [=]
            {
                planning::Parameters options;
                options.maxIterations = limit->value();
                options.step = step->value() / 1000;
                options.goalTolerance = tolerance->value() / 1000;
                options.goalBias = bias->value() / 100.;
                start->setEnabled(false);
                try
                {
                    run(options, mode->currentIndex() == 1);
                }
                catch (const Standard_Failure &error)
                {
                    QMessageBox::warning(this, "几何计算失败",
                                         QString::fromUtf8(error.GetMessageString()));
                }
                catch (const std::exception &error)
                {
                    QMessageBox::warning(this, "路径规划失败", QString::fromUtf8(error.what()));
                }
                start->setEnabled(true);
            });
    connect(this, &QDialog::finished, this, &PathPlanning::clearSearchGraphics);
    show();
}

void PathPlanning::run(const planning::Parameters &parameters, bool benchmark)
{
    for (auto *field : results->findChildren<QLineEdit *>())
        field->clear();
    results->setTitle("路径规划结果");
    clearSearchGraphics();
    if (!benchmark)
        window->invalidatePlan();

    const RobotPoseCheck check(*arm, window->currentExistModel);
    planning::Path waypoints;
    for (const auto &point : arm->myPathPoints)
        waypoints.append(point.position);
    const bool welding = !arm->myweldSeam.isEmpty() && arm->myPathPoints.at(1).Q.isEmpty() &&
                         waypoints.size() == 2 * arm->myweldSeam.size() + 2 &&
                         waypoints.first() == waypoints.last();
    const auto initialJoints = arm->myPathPoints.first().Q;
    planning::ExpansionObserver observe;
    if (!benchmark)
    {
        observe = [this](const QVector3D &from, const QVector3D &point, bool accepted)
        { drawExpansion(from, point, accepted); };
    }

    const int trials = benchmark ? 200 : 1;
    QProgressDialog progress("正在统计 RRT 规划结果…", "取消", 0, trials, this);
    progress.setWindowModality(Qt::WindowModal);
    if (benchmark)
        progress.show();

    Statistics stats;
    std::mt19937 random(std::random_device{}());
    int completed = 0;
    for (; completed < trials; ++completed)
    {
        if (benchmark)
        {
            progress.setValue(completed);
            if (progress.wasCanceled())
                break;
        }
        QElapsedTimer timer;
        timer.start();
        const auto path = planning::plan(waypoints, initialJoints, welding, parameters, random,
                                         std::cref(check), observe);
        if (!path.succeeded())
            continue;
        stats.add(path, timer.nsecsElapsed() * 1e-9);
        if (!benchmark)
        {
            drawPath(path.raw, false);
            drawPath(path.optimized, true);
            arm->setGOPath(path.optimized);
        }
    }
    window->myOccView->Redraw();
    if (benchmark)
        results->setTitle(
            QString("成功 %1/%2 次，以下为成功样本均值").arg(stats.successes).arg(completed));
    if (!stats.successes)
    {
        iterations->setText(completed ? "路径规划失败" : "已取消");
        return;
    }
    const double n = stats.successes;
    iterations->setText(QString::number(stats.iterations / n));
    elapsed->setText(QString::number(stats.seconds / n) + " s");
    rawLength->setText(QString::number(stats.rawMetres * 1000 / n) + " mm");
    optimizedLength->setText(QString::number(stats.optimizedMetres * 1000 / n) + " mm");
    rawCount->setText(QString::number(stats.rawPoints / n));
    optimizedCount->setText(QString::number(stats.optimizedPoints / n));
}

void PathPlanning::clearSearchGraphics()
{
    for (const auto &item : searchGraphics)
        window->myOccView->getContext()->Remove(item, Standard_False);
    searchGraphics.clear();
    window->myOccView->Redraw();
}

void PathPlanning::drawExpansion(const QVector3D &from, const QVector3D &point, bool accepted)
{
    const auto color = accepted ? Quantity_NOC_BLUE : Quantity_NOC_GREEN;
    Handle(AIS_Point) marker = new AIS_Point(geometryPoint(point));
    marker->Attributes()->SetPointAspect(new Prs3d_PointAspect(Aspect_TOM_BALL, color, 1));
    window->myOccView->getContext()->Display(marker, Standard_False);
    searchGraphics.append(marker);
    if (accepted && from.distanceToPoint(point) > Precision::Confusion())
    {
        const auto line = lineBetween(from, point, color);
        window->myOccView->getContext()->Display(line, Standard_False);
        searchGraphics.append(line);
    }
}

void PathPlanning::drawPath(const planning::Path &path, bool optimized)
{
    for (int i = 1; i < path.size(); ++i)
    {
        if (path[i - 1].distanceToPoint(path[i]) <= Precision::Confusion())
            continue;
        const auto line =
            lineBetween(path[i - 1], path[i], optimized ? Quantity_NOC_YELLOW : Quantity_NOC_RED);
        window->myOccView->getContext()->Display(line, Standard_False);
        if (optimized)
            window->plannedPathLines.append(line);
        else
            searchGraphics.append(line);
    }
}
