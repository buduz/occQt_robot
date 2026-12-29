#include "main_window.h"
#include "model_config.h"
#include "model_io.h"
#include "path_planning.h"
#include "robot_model.h"
#include "tcp_server.h"
#include "ui_main_window.h"
#include "weld_information.h"

#include <BRepBuilderAPI_Transform.hxx>
#include <Geom_CartesianPoint.hxx>
#include <Prs3d_PointAspect.hxx>
#include <QDir>
#include <QMessageBox>
#include <QtMath>
#include <TopOpeBRep_ShapeIntersector.hxx>
#include <algorithm>

void MainWindow::openWeldInformation()
{
    if (!requireRobot())
        return;
    const bool hasStep = std::any_of(equipment.begin(), equipment.end(),
                                     [](const std::unique_ptr<RobotModel> &model)
                                     { return model->modelFileType.toLower() == "step"; });
    if (!hasStep)
    {
        QMessageBox::warning(this, tr("注意"), tr("请先导入 STEP 工件"));
        return;
    }
    if (!weldWindow)
    {
        weldWindow = new WeldInformation(this, currentRobot.get(), view);
        weldWindow->setAttribute(Qt::WA_DeleteOnClose);
        connect(weldWindow.data(), &WeldInformation::seamsChanged, this,
                &MainWindow::invalidatePlan);
    }
    weldWindow->show();
    weldWindow->raise();
}

void MainWindow::invalidatePlan()
{
    if (serverWindow)
        serverWindow->cancelTransfer();
    for (const auto &line : plannedPathLines)
        view->getContext()->Remove(line, false);
    plannedPathLines.clear();
    if (currentRobot)
    {
        currentRobot->clearMotionTrace();
        currentRobot->setPlannedPath({});
    }
    view->redraw();
}

void MainWindow::clearPath()
{
    for (const auto &point : pathPoints)
        view->getContext()->Remove(point.aisPoint, false);
    pathPoints.clear();
    currentRobot->setWaypoints({});
    invalidatePlan();
}

void MainWindow::setPathPoint()
{
    if (!requireRobot())
        return;
    if (sender() == ui->actionsetStartPoint)
        clearPath();
    else
        invalidatePlan();
    PathPoint point;
    const auto &pos = currentRobot->tcpPose.TranslationPart();
    point.position = QVector3D(pos.X(), pos.Y(), pos.Z());
    point.joints = currentRobot->currentQ;
    point.aisPoint = new AIS_Point(new Geom_CartesianPoint(gp_Pnt(pos)));
    point.aisPoint->Attributes()->SetPointAspect(
        new Prs3d_PointAspect(Aspect_TOM_BALL, Quantity_NOC_YELLOW, 3));
    view->getContext()->Display(point.aisPoint, true);
    pathPoints.append(point);
    currentRobot->setWaypoints(pathPoints);
}

void MainWindow::openPathPlanning()
{
    if (!requireRobot())
        return;
    // Keep manually taught points separate from the generated welding route.
    auto route = pathPoints;
    if (route.size() == 1 && !currentRobot->weldSeams.isEmpty())
    {
        for (const auto &seam : currentRobot->weldSeams)
        {
            PathPoint start, end;
            start.position = seam.globalStartPointPos;
            end.position = seam.globalEndPointPos;
            route << start << end;
        }
        route << pathPoints.first();
    }
    if (route.size() < 2)
    {
        QMessageBox::warning(this, tr("注意"), tr("请设置起点和终点，或设置安全起点和焊缝信息"));
        return;
    }
    currentRobot->setWaypoints(route);
    auto *planner = new PathPlanning(this, *currentRobot, sceneShapes);
    connect(planner, &PathPlanning::planningStarted, this, &MainWindow::invalidatePlan);
    connect(planner, &PathPlanning::pathLineCreated, this,
            [this](const Handle(AIS_Line) & line) { plannedPathLines.append(line); });
    planner->show();
}

void MainWindow::openTransmitPoint()
{
    if (!requireRobot())
        return;
    if (!serverWindow)
        serverWindow = new TcpServer(this, currentRobot.get());
    serverWindow->show();
    serverWindow->raise();
}

void MainWindow::on_actioninit_triggered()
{
    if (!requireRobot())
        return;
    const double degrees[] = {-0.57, -8.41, -19.38, -0.92, 79.40, 2.60};
    for (int i = 0; i < 6; ++i)
        currentRobot->currentQ[i] = qDegreesToRadians(degrees[i]);
    currentRobot->displayLinks();
}

void MainWindow::on_actionsimulate_triggered()
{
    if (!requireRobot())
        return;
    if (pathPoints.isEmpty() || currentRobot->plannedPath.isEmpty())
    {
        QMessageBox::warning(this, tr("注意"), tr("请先完成路径规划"));
        return;
    }
    // Reposition the simulated arm without inventing a move back to the start.
    currentRobot->clearMotionTrace();
    currentRobot->currentQ = pathPoints.first().joints;
    currentRobot->displayLinks();
    auto target = currentRobot->forwardKinematics(pathPoints.first().joints);
    for (int i = 1; i < currentRobot->plannedPath.size(); ++i)
    {
        const auto &point = currentRobot->plannedPath.at(i);
        target(0, 3) = point.x();
        target(1, 3) = point.y();
        target(2, 3) = point.z();
        if (!currentRobot->moveL(target))
        {
            invalidatePlan();
            QMessageBox::warning(this, tr("仿真中止"),
                                 tr("第 %1 个路径点无法到达，请重新规划。").arg(i + 1));
            return;
        }
    }
}

void MainWindow::collisionDetectionTest()
{
    try
    {
        const auto load = [](const QString &name)
        {
            const auto path =
                QDir(modelDirectory()).filePath("工件&障碍物/" + name + "/step/link0.STEP");
            return ReadModel::readStepModel(path.toUtf8().constData());
        };
        const auto shape = load("01");
        Handle(AIS_Shape) fixed = new AIS_Shape(load("05"));
        Handle(AIS_Shape) moving = new AIS_Shape(shape);
        const auto &context = view->getContext();
        context->Display(fixed, false);
        context->Display(moving, false);
        for (int i = 0; i <= 200; ++i)
        {
            gp_Trsf placement;
            placement.SetTranslation(gp_Vec(0, -0.5 + i * 0.005, 0));
            moving->SetShape(BRepBuilderAPI_Transform(shape, placement).Shape());
            context->Redisplay(moving, false);
            TopOpeBRep_ShapeIntersector intersector;
            intersector.InitIntersection(moving->Shape(), fixed->Shape());
            const auto color =
                intersector.MoreIntersection() ? Quantity_NOC_RED : Quantity_NOC_GRAY50;
            context->SetColor(moving, color, false);
            context->SetColor(fixed, color, false);
            if (i == 0)
                view->fitAll();
            view->redraw();
        }
    }
    catch (const std::exception &e)
    {
        showError(e.what());
    }
    catch (const Standard_Failure &e)
    {
        showError(e.GetMessageString());
    }
}
