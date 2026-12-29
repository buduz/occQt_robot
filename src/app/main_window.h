// Copyright (c) 2018 Shing Liu (eryar@163.com)
#pragma once

#include "modeling.h"
#include "robot_types.h"
#include <QHash>
#include <QMainWindow>
#include <QPointer>
#include <memory>
#include <vector>

namespace Ui
{
class MainWindow;
}
class OccView;
class QTableWidget;
class QTreeWidget;
class QTreeWidgetItem;
class RobotModel;
class WeldInformation;
class TcpServer;

class MainWindow : public QMainWindow
{
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow() override;

    bool hasPlannedPath() const
    {
        return !plannedPathLines.isEmpty();
    }
    int shapeCount() const
    {
        return sceneShapes.size();
    }

private slots:
    void on_actioninit_triggered();
    void on_actionsimulate_triggered();

private:
    void removeModel(const RobotModel &model);
    void createTreeNode(RobotModel *model = nullptr);
    void invalidatePlan();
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

    std::unique_ptr<Ui::MainWindow> ui;
    OccView *view = nullptr;
    QHash<const RobotModel *, QTreeWidgetItem *> modelNodes;
    QVector<SceneShape> sceneShapes;
    QVector<Handle(AIS_Line)> plannedPathLines;
    QDockWidget *jointDock = nullptr;
    QDockWidget *poseDock = nullptr;
    QDockWidget *treeDock = nullptr;
    QTableWidget *positionTable = nullptr;
    QTreeWidget *tree = nullptr;
    QPointer<WeldInformation> weldWindow;
    QPointer<TcpServer> serverWindow;

    // The scene owns the models. Editors and the planner borrow their addresses.
    std::unique_ptr<RobotModel> currentRobot;
    std::unique_ptr<RobotModel> tool;
    std::vector<std::unique_ptr<RobotModel>> equipment;
    QVector<PathPoint> pathPoints;
};
