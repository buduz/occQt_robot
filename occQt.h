/*
*    Copyright (c) 2018 Shing Liu All Rights Reserved.
*
*           File : occQt.h
*         Author : Shing Liu(eryar@163.com)
*           Date : 2018-01-08 20:00
*        Version : OpenCASCADE7.2.0 & Qt5.7.1
*
*    Description : OpenCASCADE in Qt.
*/

#ifndef OCCQT_H
#define OCCQT_H
#pragma execution_character_set("utf-8")

#include "ui_occQt.h"
#include "robot.h"
#include "modeling.h"
#include "ptextract.h"
#include "weldinformation.h"

#include <AIS_InteractiveContext.hxx>
#include <QTableWidget>
#include <QTreeWidgetItem>
#include <QDir>
#include <teachwidget.h>
#include <relatedmath.h>


// 定义一个结构体，包含一个 TopoDS_Shape 对象和一个 QString 对象
struct pathPoint {
    Handle(AIS_Point) aisPoint;
    QVector3D position;
    QVector<Standard_Real> Q;
};

class OccView;
class teachWidget;
//! Qt main window which include OpenCASCADE for its central widget.
class occQt : public QMainWindow
{
    Q_OBJECT

public:
    //! constructor/destructor.
    occQt(QWidget *parent = nullptr);
    ~occQt();
    //! 创建节点
    void createTreeNode(robot* tempRobot=nullptr);

    QVector<newModel> currentExistModel;
    // wrapped the widget for occ.
    OccView* myOccView;

protected:
    //! create all the actions.
    void createActions(void);

    //! create all the menus.
    void createMenus(void);

    //! create the toolbar.
    void createToolBars(void);

    //! make cylindrical helix.
    void makeCylindricalHelix(void);

    //! make conical helix.
    void makeConicalHelix(void);

    //! make toroidal helix.
    void makeToroidalHelix(void);

    //! Initialize the file path and other information
    void init(void);

    //!
    void updateTableMessage(void);

private slots:
    //! show about box.
    void about(void);

    //! make box test.
    void makeBox(void);

    //! make cone test.
    void makeCone(void);

    //! make sphere test.
    void makeSphere(void);

    //! make cylinder test.
    void makeCylinder(void);

    //! make torus test.
    void makeTorus(void);

    //! fillet test.
    void makeFillet(void);

    //! chamfer test.
    void makeChamfer(void);

    //! test extrude algorithm.
    void makeExtrude(void);

    //! test revol algorithm.
    void makeRevol(void);

    //! test loft algorithm.
    void makeLoft(void);

    //! test boolean operation cut.
    void testCut(void);

    //! test boolean operation fuse.
    void testFuse(void);

    //! test boolean operation common.
    void testCommon(void);

    //! test helix shapes.
    void testHelix(void);

    //! 读取ABB120文件
    void ABBIRB120(void);

    //! 读取XB7文件
    void ROKAEXB7(void);

    //! 读取焊枪
    void SpintecTool(void);

    //! 读取华理数模
    void EcustModel(void);

    //! 读取工件01
    void Equipment01(void);

    //! 读取工件02
    void Equipment02(void);

    //! 读取工件05
    void Equipment05(void);

    //! 读取工件06
    void Equipment06(void);

    //! 读取平衡梁
    void EquipmentBeam1(void);
    void EquipmentBeam2(void);

    //! 打开示教器
    void openTeach(void);

    //! 打开焊接信息设计模块
    void openWeldInformation(void);

    //! 初始化示教器
    void initTeach(void);

    //! 导出机器人与末端执行器等模型文件
    void saveRobot_ToolModelFile(void);

    //! 导出工件与其它系统建模的模型文件
    void saveEquipment_Others(void);

    //! 导入模型/障碍物
    void exportModel(void);

    //! 初始化结构树状图
    void initTreeDockWidget(void);

    //! 启动/关闭树状图
    void openTreeWidget(void);

    //! 树状图节点点击槽函数
    void onTreeWidgetItemClicked(QTreeWidgetItem *clickedItem, int column);

    //! 设置起点，过渡点，终点
    void setPathPoint();

    //! 路径规划器
    void openPathPlanning();

    //! 打开信息传输模块
    void openTransmitPoint();


    //!test
    void test(void);
    //! 碰撞检测测试
    void collisionDetectionTest(void);


    void on_actioninit_triggered();

    void on_actionsimulate_triggered();

private:
    Ui::occQtClass ui;

    QDockWidget *teachDockWidget_Angle;
    QDockWidget *teachDockWidget_Pose;
    QDockWidget *DockWidget_currentPos;
    QDockWidget *treeDockWidget;
    QTableWidget *TableQWidget;
    QTreeWidget *myTreeWidget;
    QVector<pathPoint> pathPoints;



    // 当前文件路径
    QString currentPath = "D:/occQt-master";
    // 当前操作的机器人
    robot* currentRobot;

    bool isHaveRobot=false;

    bool flag=true;


    //仿射变换的函数
    gp_Trsf rotx(Standard_Real theta);
    gp_Trsf rotz(Standard_Real theta);
    gp_Trsf transl(gp_Vec vec);

    //工件初始位置修改函数
    void equipmentWidget(QVector<robot*>& equipment,robot* tempEquipment);

};

#endif // OCCQT_H
