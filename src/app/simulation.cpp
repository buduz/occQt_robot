#include "occQt.h"
#include "ui_occQt.h"
#include "configurationreader.h"
#include "pathplanning.h"
#include "readmodel.h"
#include "robot.h"
#include "tcpserver.h"
#include "weldinformation.h"

#include <BRepBuilderAPI_Transform.hxx>
#include <Geom_CartesianPoint.hxx>
#include <Prs3d_PointAspect.hxx>
#include <QDir>
#include <QMessageBox>
#include <QtMath>
#include <TopOpeBRep_ShapeIntersector.hxx>
#include <algorithm>

void occQt::openWeldInformation()
{
    if (!requireRobot()) return;
    const bool hasStep = std::any_of(equipment.begin(),equipment.end(),
        [](const std::unique_ptr<robot> &model) { return model->modelFileType.toLower()=="step"; });
    if (!hasStep) {
        QMessageBox::warning(this,tr("注意"),tr("请先导入 STEP 工件"));
        return;
    }
    if (!weldWindow) {
        weldWindow = new WeldInformation(this,currentRobot.get(),myOccView);
        weldWindow->setAttribute(Qt::WA_DeleteOnClose);
        connect(weldWindow.data(),&WeldInformation::seamsChanged,this,&occQt::invalidatePlan);
    }
    weldWindow->show();
    weldWindow->raise();
}

void occQt::invalidatePlan()
{
    if (serverWindow) serverWindow->cancelTransfer();
    for (const auto &line : plannedPathLines)
        myOccView->getContext()->Remove(line,false);
    plannedPathLines.clear();
    if (currentRobot) { currentRobot->clearMotionTrace(); currentRobot->setGOPath({}); }
    myOccView->Redraw();
}

void occQt::clearPath()
{
    for (const auto &point : pathPoints)
        myOccView->getContext()->Remove(point.aisPoint,false);
    pathPoints.clear();
    currentRobot->setPathPoints({});
    invalidatePlan();
}

void occQt::setPathPoint()
{
    if (!requireRobot()) return;
    if (sender()==ui->actionsetStartPoint) clearPath();
    else invalidatePlan();
    pathPoint point;
    const auto &pos = currentRobot->TCP.TranslationPart();
    point.position = QVector3D(pos.X(),pos.Y(),pos.Z());
    point.Q = currentRobot->currentQ;
    point.aisPoint = new AIS_Point(new Geom_CartesianPoint(gp_Pnt(pos)));
    point.aisPoint->Attributes()->SetPointAspect(
        new Prs3d_PointAspect(Aspect_TOM_BALL,Quantity_NOC_YELLOW,3));
    myOccView->getContext()->Display(point.aisPoint,true);
    pathPoints.append(point);
    currentRobot->setPathPoints(pathPoints);
}

void occQt::openPathPlanning()
{
    if (!requireRobot()) return;
    // Keep manually taught points separate from the generated welding route.
    auto route = pathPoints;
    if (route.size()==1 && !currentRobot->myweldSeam.isEmpty()) {
        for (const auto &seam : currentRobot->myweldSeam) {
            pathPoint start, end;
            start.position = seam.globalStartPointPos;
            end.position = seam.globalEndPointPos;
            route << start << end;
        }
        route << pathPoints.first();
    }
    if (route.size()<2) {
        QMessageBox::warning(this,tr("注意"),tr("请设置起点和终点，或设置安全起点和焊缝信息"));
        return;
    }
    currentRobot->setPathPoints(route);
    auto *planner = new PathPlanning(this, *currentRobot, currentExistModel);
    connect(planner,&PathPlanning::planningStarted,this,&occQt::invalidatePlan);
    connect(planner,&PathPlanning::pathLineCreated,this,[this](const Handle(AIS_Line) &line) {
        plannedPathLines.append(line);
    });
    planner->show();
}

void occQt::openTransmitPoint()
{
    if (!requireRobot()) return;
    if (!serverWindow)
        serverWindow = new TCPServer(this,currentRobot.get());
    serverWindow->show();
    serverWindow->raise();
}

void occQt::on_actioninit_triggered()
{
    if (!requireRobot()) return;
    const double degrees[] = {-0.57,-8.41,-19.38,-0.92,79.40,2.60};
    for (int i=0; i<6; ++i)
        currentRobot->currentQ[i] = qDegreesToRadians(degrees[i]);
    currentRobot->dispLinks();
}

void occQt::on_actionsimulate_triggered()
{
    if (!requireRobot()) return;
    if (pathPoints.isEmpty() || currentRobot->myGOPath.isEmpty()) {
        QMessageBox::warning(this,tr("注意"),tr("请先完成路径规划"));
        return;
    }
    // Reposition the simulated arm without inventing a move back to the start.
    currentRobot->clearMotionTrace();
    currentRobot->currentQ = pathPoints.first().Q;
    currentRobot->dispLinks();
    auto target = currentRobot->forwardkinematic(pathPoints.first().Q);
    for (int i = 1; i < currentRobot->myGOPath.size(); ++i) {
        const auto &point = currentRobot->myGOPath.at(i);
        target(0,3)=point.x();
        target(1,3)=point.y();
        target(2,3)=point.z();
        if (!currentRobot->MoveL(target)) {
            invalidatePlan();
            QMessageBox::warning(this,tr("仿真中止"),tr("第 %1 个路径点无法到达，请重新规划。").arg(i+1));
            return;
        }
    }
}

void occQt::collisionDetectionTest()
{
    try {
        const auto load = [](const QString &name) {
            const auto path = QDir(modelDirectory()).filePath("工件&障碍物/"+name+"/step/link0.STEP");
            return ReadModel::readStepModel(path.toUtf8().constData());
        };
        const auto shape = load("01");
        Handle(AIS_Shape) fixed = new AIS_Shape(load("05"));
        Handle(AIS_Shape) moving = new AIS_Shape(shape);
        const auto &context = myOccView->getContext();
        context->Display(fixed,false);
        context->Display(moving,false);
        for (int i=0; i<=200; ++i) {
            gp_Trsf placement;
            placement.SetTranslation(gp_Vec(0,-0.5+i*0.005,0));
            moving->SetShape(BRepBuilderAPI_Transform(shape,placement).Shape());
            context->Redisplay(moving,false);
            TopOpeBRep_ShapeIntersector intersector;
            intersector.InitIntersection(moving->Shape(),fixed->Shape());
            const auto color = intersector.MoreIntersection() ? Quantity_NOC_RED : Quantity_NOC_GRAY50;
            context->SetColor(moving,color,false);
            context->SetColor(fixed,color,false);
            if (i==0) myOccView->fitAll();
            myOccView->Redraw();
        }
    } catch (const std::exception &e) {
        showError(e.what());
    } catch (const Standard_Failure &e) {
        showError(e.GetMessageString());
    }
}
