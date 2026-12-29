/*
*    Copyright (c) 2018 Shing Liu All Rights Reserved.
*
*           File : occQt.cpp
*         Author : Shing Liu(eryar@163.com)
*           Date : 2018-01-08 21:00
*        Version : OpenCASCADE7.2.0 & Qt5.7.1
*
*    Description : Qt main window for OpenCASCADE.
*/
#include "occQt.h"
#include "ui_occQt.h"
#include "examples.h"
#include "occView.h"
#include "robot.h"
#include "teachwidget.h"

#include <AIS_Trihedron.hxx>
#include <Geom_Axis2Placement.hxx>
#include <QDockWidget>
#include <QHeaderView>
#include <QMessageBox>
#include <QTableWidget>
#include <QToolBar>
#include <QTreeWidget>
#include <QtMath>

occQt::occQt(QWidget *parent) : QMainWindow(parent), ui(new Ui::occQtClass)
{
    ui->setupUi(this);
    myOccView = new OccView(this);
    setCentralWidget(myOccView);
    Handle(Geom_Axis2Placement) axes = new Geom_Axis2Placement(gp::XOY());
    myOccView->getContext()->Display(new AIS_Trihedron(axes), true);
    createActions();
    createToolBars();
    initPositionDock();
    initTreeDockWidget();
}

occQt::~occQt() = default;

bool occQt::requireRobot()
{
    if (currentRobot) return true;
    QMessageBox::warning(this, tr("注意"), tr("请先导入一个机器人"));
    return false;
}

void occQt::showError(const char *message)
{
    QMessageBox::warning(this, tr("操作失败"), QString::fromUtf8(message));
}

void occQt::createActions( void )
{
    // File
    connect(ui->actionExit, &QAction::triggered, this, &QWidget::close);

    // View
    connect(ui->actionZoom, &QAction::triggered, myOccView, &OccView::zoom);
    connect(ui->actionPan, &QAction::triggered, myOccView, &OccView::pan);
    connect(ui->actionRotate, &QAction::triggered, myOccView, &OccView::rotate);

    connect(ui->actionReset, &QAction::triggered, myOccView, &OccView::reset);
    connect(ui->actionFitAll, &QAction::triggered, myOccView, &OccView::fitAll);

    // teach
    connect(ui->actionteach,&QAction::triggered,this,&occQt::openTeach);

    // Weld information
    connect(ui->actionWeldInformation,&QAction::triggered,this,&occQt::openWeldInformation);

    // displaymode
    connect(ui->actionShaded,&QAction::triggered,this,[=](){
        myOccView->getContext()->SetDisplayMode(AIS_Shaded, Standard_True);
    }); //实体显示
    connect(ui->actionWireFrame,&QAction::triggered,this,[=](){
        myOccView->getContext()->SetDisplayMode(AIS_WireFrame,true);
    });

    const auto primitive = [this](QAction *action, void (*create)(OccView *, Modeling::OnCreated)) {
        connect(action, &QAction::triggered, this, [this, create] {
            create(myOccView, [this](newModel model) {
                model.Id += QString::number(currentExistModel.size()+1);
                currentExistModel.append(model);
                createTreeNode();
            });
        });
    };
    const auto example = [this](QAction *action, void (*draw)(const Handle(AIS_InteractiveContext) &)) {
        connect(action, &QAction::triggered, this, [this, draw] {
            try { draw(myOccView->getContext()); }
            catch (const Standard_Failure &e) { showError(e.GetMessageString()); }
        });
    };
    primitive(ui->actionBox, &Modeling::makeBox);
    primitive(ui->actionCone, &Modeling::makeCone);
    primitive(ui->actionSphere, &Modeling::makeSphere);
    primitive(ui->actionCylinder, &Modeling::makeCylinder);
    primitive(ui->actionTorus, &Modeling::makeTorus);
    example(ui->actionFillet, &Examples::makeFillet);
    example(ui->actionChamfer, &Examples::makeChamfer);
    example(ui->actionExtrude, &Examples::makeExtrude);
    example(ui->actionRevolve, &Examples::makeRevol);
    example(ui->actionLoft, &Examples::makeLoft);
    example(ui->actionCut, &Examples::testCut);
    example(ui->actionFuse, &Examples::testFuse);
    example(ui->actionCommon, &Examples::testCommon);
    example(ui->actionHelix, &Examples::testHelix);
    connect(ui->actionAbout, &QAction::triggered, this, &occQt::about);
    const auto model = [this](QAction *action, const QString &folder, const QString &kind) {
        connect(action, &QAction::triggered, this, [this, folder, kind] { loadModel(folder, kind); });
    };
    model(ui->actionIRB120, "ABB/IRB120", "robot");
    model(ui->actionXB7, "ROKAE/XB7", "robot");
    model(ui->actionSpintecTool, "end_tools/SpintecTool", "endtool");
    model(ui->actionecustModel, "end_tools/华理工具数模", "endtool");
    model(ui->action01_2, "工件&障碍物/01", "equipment");
    model(ui->action02, "工件&障碍物/02", "equipment");
    model(ui->action05, "工件&障碍物/05", "equipment");
    model(ui->action06, "工件&障碍物/06", "equipment");
    model(ui->action_2, "工件&障碍物/平衡梁1", "equipment");
    model(ui->action3, "工件&障碍物/平衡梁2", "equipment");
    connect(ui->actiondeleteModel,&QAction::triggered,this,&occQt::openTreeWidget);


    connect(ui->actionrobot_tool,&QAction::triggered,this,&occQt::exportRobot);
    connect(ui->actionequipment_or_others,&QAction::triggered,this,&occQt::exportModel);


    connect(ui->actionothers,&QAction::triggered,this,&occQt::importModel);

    //pathPlanning
    connect(ui->actionsetStartPoint,&QAction::triggered,this,&occQt::setPathPoint);
    connect(ui->actionsetEndPoint,&QAction::triggered,this,&occQt::setPathPoint);
    connect(ui->actionTransitionPoint,&QAction::triggered,this,&occQt::setPathPoint);
    connect(ui->actionpathPlanning,&QAction::triggered,this,&occQt::openPathPlanning);
    connect(ui->actiontransmitPoint,&QAction::triggered,this,&occQt::openTransmitPoint);


    connect(ui->actionCollisionDetection,&QAction::triggered,this,&occQt::collisionDetectionTest);
}

void occQt::createToolBars( void )
{
    QToolBar* aToolBar = addToolBar(tr("&Navigate"));
    aToolBar->addAction(ui->actionZoom);
    aToolBar->addAction(ui->actionPan);
    aToolBar->addAction(ui->actionRotate);

    aToolBar = addToolBar(tr("&View"));
    aToolBar->addAction(ui->actionReset);
    aToolBar->addAction(ui->actionFitAll);

    aToolBar = addToolBar(tr("&Tree"));
    aToolBar->addAction(ui->actiondeleteModel);

    aToolBar = addToolBar(tr("&teach"));
    aToolBar->addAction(ui->actionteach);

    aToolBar = addToolBar(tr("&Weld information"));
    aToolBar->addAction(ui->actionWeldInformation);

    aToolBar = addToolBar(tr("Path Planning"));
    aToolBar->addAction(ui->actionsetStartPoint);
    aToolBar->addAction(ui->actionTransitionPoint);
    aToolBar->addAction(ui->actionsetEndPoint);
    aToolBar->addAction(ui->actionpathPlanning);
    aToolBar->addAction(ui->actiontransmitPoint);

    aToolBar = addToolBar(tr("Simulation"));
    aToolBar->addAction(ui->actionsimulate);

    aToolBar = addToolBar(tr("&Primitive"));
    aToolBar->addAction(ui->actionBox);
    aToolBar->addAction(ui->actionCone);
    aToolBar->addAction(ui->actionSphere);
    aToolBar->addAction(ui->actionCylinder);
    aToolBar->addAction(ui->actionTorus);

    aToolBar = addToolBar(tr("&Modeling"));
    aToolBar->addAction(ui->actionFillet);
    aToolBar->addAction(ui->actionChamfer);
    aToolBar->addAction(ui->actionExtrude);
    aToolBar->addAction(ui->actionRevolve);
    aToolBar->addAction(ui->actionLoft);
    aToolBar->addSeparator();
    aToolBar->addAction(ui->actionCut);
    aToolBar->addAction(ui->actionFuse);
    aToolBar->addAction(ui->actionCommon);
    aToolBar->addSeparator();
    aToolBar->addAction(ui->actionHelix);

    aToolBar = addToolBar(tr("Help"));
    aToolBar->addAction(ui->actionAbout);

}

void occQt::about()
{
    QMessageBox::about(this, tr("关于 occQt-robot"),
        tr("<h2>occQt-robot 1.0</h2>"
        "<p>Copyright &copy; 2974117694@qq.com"
        "<p>occQt-robot是一款基于Qt框架和OpenCASCADE三维建模框架的工业机器人仿真软件"));
}

void occQt::initPositionDock()
{
    auto *dock = new QDockWidget(tr("当前位姿"), this);
    positionTable = new QTableWidget(2,6,dock);
    positionTable->verticalHeader()->hide();
    positionTable->horizontalHeader()->hide();
    positionTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
    const QStringList headers = {"X(mm)", "Y(mm)", "Z(mm)", "EX(°)", "EY(°)", "EZ(°)"};
    for (int i=0; i<headers.size(); ++i) {
        auto *item = new QTableWidgetItem(headers[i]);
        item->setTextAlignment(Qt::AlignCenter);
        positionTable->setItem(0,i,item);
        auto *value = new QTableWidgetItem;
        value->setTextAlignment(Qt::AlignCenter);
        positionTable->setItem(1,i,value);
    }
    dock->setMaximumHeight(122);
    dock->setWidget(positionTable);
    addDockWidget(Qt::BottomDockWidgetArea,dock);
}

void occQt::initTeach()
{
    const auto makeDock = [this](const QString &title, teachWidget::Panel panel, QDockWidget *&dock) {
        dock = new QDockWidget(title, this);
        auto *editor = new teachWidget(dock,*currentRobot,panel);
        dock->setMinimumWidth(480);
        dock->setWidget(editor);
        addDockWidget(Qt::LeftDockWidgetArea,dock);
        dock->hide();
        return editor;
    };
    auto *joints = makeDock(tr("关节角"), teachWidget::Panel::Joints, jointDock);
    auto *pose = makeDock(tr("位姿"), teachWidget::Panel::Pose, poseDock);
    connect(joints, &teachWidget::baseMoved, this, &occQt::clearPath);
    const auto updatePanels = [this, joints, pose] {
        const auto tcp = RelatedMath::occ2eigen(currentRobot->TCP);
        for (int i=0; i<6; ++i) {
            joints->setValue(i,qRadiansToDegrees(currentRobot->currentQ.at(i)));
            const double value = i<3 ? tcp(i,3)*1000 : qRadiansToDegrees(currentRobot->rpy[i-3]);
            pose->setValue(i,value);
            positionTable->item(1,i)->setText(QString::number(value,'f',3));
        }
    };
    connect(currentRobot.get(), &robot::poseChanged, this, updatePanels);
    updatePanels();
}

void occQt::openTeach()
{
    if (!requireRobot()) return;
    const bool showBoth = jointDock->isHidden() || poseDock->isHidden();
    jointDock->setVisible(showBoth);
    poseDock->setVisible(showBoth);
}

void occQt::initTreeDockWidget()
{
    treeDock = new QDockWidget(tr("结构图"),this);
    tree = new QTreeWidget(treeDock);
    tree->setHeaderHidden(true);
    connect(tree,&QTreeWidget::itemClicked,this,&occQt::onTreeWidgetItemClicked);
    treeDock->setWidget(tree);
    addDockWidget(Qt::LeftDockWidgetArea,treeDock);
    treeDock->hide();
}

void occQt::openTreeWidget()
{
    treeDock->setVisible(treeDock->isHidden());
}

void occQt::createTreeNode(robot *model)
{
    if (!model) {
        invalidatePlan();
        const int index = currentExistModel.size()-1;
        auto *node = new QTreeWidgetItem(tree,{currentExistModel.at(index).Id});
        node->setIcon(0,QIcon(":/Resources/box.png"));
        node->setData(0, Qt::UserRole, index);
        return;
    }
    auto &node = modelNodes[model];
    if (model == tool.get()) {
        node = new QTreeWidgetItem(modelNodes.value(currentRobot.get()),{model->robotName});
        node->setIcon(0,QIcon(":/Resources/tree末端执行器.png"));
    } else {
        node = new QTreeWidgetItem(tree,{model->robotName});
        if (model == currentRobot.get()) {
            node->setIcon(0,QIcon(":/Resources/tree机械臂.png"));
            for (int i=0; i<model->links.size(); ++i) {
                auto *link = new QTreeWidgetItem(node,{QString("link%1").arg(i)});
                link->setIcon(0,QIcon(":/Resources/tree关节.png"));
                link->setData(0,Qt::UserRole,i);
            }
        } else {
            node->setIcon(0,QIcon(":/Resources/tree工件.png"));
        }
    }
    tree->expandAll();
}

void occQt::onTreeWidgetItemClicked(QTreeWidgetItem *item)
{
    const auto &context = myOccView->getContext();
    const auto index = item->data(0,Qt::UserRole);
    if (index.isValid()) {
        const auto &shapes = currentExistModel;
        const auto shape = item->parent() ? currentRobot->displinks.at(index.toInt()) : shapes.at(index.toInt()).shape;
        context->SetSelected(shape, true);
    } else if (tool && item == modelNodes.value(tool.get())) {
        context->SetSelected(tool->displinks.first(), true);
    } else if (currentRobot && item == modelNodes.value(currentRobot.get())) {
        context->ClearSelected(false);
        for (const auto &shape : currentRobot->displinks)
            context->AddOrRemoveSelected(shape,false);
        context->UpdateCurrentViewer();
    } else {
        for (const auto &model : equipment)
            if (item == modelNodes.value(model.get())) context->SetSelected(model->displinks.first(),true);
    }
}
