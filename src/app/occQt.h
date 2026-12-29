// Copyright (c) 2018 Shing Liu (eryar@163.com)
#pragma once

#include "modeling.h"
#include "robottypes.h"
#include <QMainWindow>
#include <QHash>
#include <QPointer>
#include <memory>
#include <vector>

namespace Ui { class occQtClass; }
class OccView;
class QTableWidget;
class QTreeWidget;
class QTreeWidgetItem;
class robot;
class WeldInformation;
class TCPServer;

class occQt : public QMainWindow
{
    Q_OBJECT
public:
    explicit occQt(QWidget *parent = nullptr);
    ~occQt() override;

    bool hasPlannedPath() const { return !plannedPathLines.isEmpty(); }
    int shapeCount() const { return currentExistModel.size(); }

private:
    void removeModel(const robot &model);
    QHash<const robot*,QTreeWidgetItem*> modelNodes;
    void createTreeNode(robot *model = nullptr);
    void invalidatePlan();
    QVector<newModel> currentExistModel;
    QVector<Handle(AIS_Line)> plannedPathLines;
    OccView *myOccView = nullptr;

private slots:
    void on_actioninit_triggered();
    void on_actionsimulate_triggered();

private:
    void createActions();
    void createToolBars();
    void initPositionDock();
    void initTreeDockWidget();
    void initTeach();
    void openTreeWidget();
    void openTeach();
    void about();
    bool requireRobot();
    void showError(const char *message);
    void loadModel(const QString &folder, const QString &kind);
    void clearRobot();
    void onTreeWidgetItemClicked(QTreeWidgetItem *item);
    void exportRobot();
    void exportModel();
    void importModel();
    void openWeldInformation();
    void setPathPoint();
    void clearPath();
    void openPathPlanning();
    void openTransmitPoint();
    void collisionDetectionTest();

    std::unique_ptr<Ui::occQtClass> ui;
    QDockWidget *jointDock = nullptr;
    QDockWidget *poseDock = nullptr;
    QDockWidget *treeDock = nullptr;
    QTableWidget *positionTable = nullptr;
    QTreeWidget *tree = nullptr;
    QPointer<WeldInformation> weldWindow;
    QPointer<TCPServer> serverWindow;

    // The scene owns the models. Editors and the planner borrow their addresses.
    std::unique_ptr<robot> currentRobot;
    std::unique_ptr<robot> tool;
    std::vector<std::unique_ptr<robot>> equipment;
    QVector<pathPoint> pathPoints;
};
