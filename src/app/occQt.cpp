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
#pragma execution_character_set("utf-8")

#include <qobject.h>

#include "occQt.h"
#include "occView.h"
#include "teachwidget.h"
#include "readmodel.h"
#include "pathplanning.h"
#include "tcpserver.h"

#include <QToolBar>
#include <QTreeView>
#include <QMessageBox>
#include <QDockWidget>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QInputDialog>
#include <QFileDialog>
#include <QCheckBox>
#include <QTreeWidget>
#include <QDebug>
#include <QTime>
#include <QTcpSocket>
#include <QTcpServer>
#include <iostream>

#include <gp_Circ.hxx>  //描述圆的类
#include <gp_Elips.hxx> //描述椭圆的类
#include <gp_Pln.hxx>   //描述平面的类

#include <gp_Lin2d.hxx> //描述2D直线的类

#include <Geom_ConicalSurface.hxx>     //描述圆锥曲面的类
#include <Geom_ToroidalSurface.hxx>    //描述环面曲面的类
#include <Geom_CylindricalSurface.hxx> //描述圆柱曲面的类

#include <GCE2d_MakeSegment.hxx>       //2D平面上创建线段的类

#include <TopoDS.hxx>                  //用于表示和操作拓扑数据的类
#include <TopExp.hxx>                  //用于拓扑数据探索的类和函数
#include <TopExp_Explorer.hxx>
#include <TColgp_Array1OfPnt2d.hxx>    //描述2D点的数组类

#include <BRepLib.hxx>                 //用于构建和修改几何模型的实用函数

#include <BRepBuilderAPI_MakeVertex.hxx>  //创建点的类
#include <BRepBuilderAPI_MakeEdge.hxx>    //创建边的类
#include <BRepBuilderAPI_MakeWire.hxx>    //创建线的类
#include <BRepBuilderAPI_MakeFace.hxx>    //创建面的类
#include <BRepBuilderAPI_Transform.hxx>   //进行几何变换的类
#include <BRepBuilderAPI_MakePolygon.hxx> //创建多边形的类

#include <BRepPrimAPI_MakeBox.hxx>        //创建立方体的类
#include <BRepPrimAPI_MakeCone.hxx>       //创建圆锥体的类
#include <BRepPrimAPI_MakeSphere.hxx>     //创建球体的类
#include <BRepPrimAPI_MakeCylinder.hxx>   //创建圆柱体的类
#include <BRepPrimAPI_MakeTorus.hxx>      //创建圆环体的类
#include <BRepPrimAPI_MakePrism.hxx>      //创建棱柱体的类
#include <BRepPrimAPI_MakeRevol.hxx>      //创建旋转体的类

#include <BRepFilletAPI_MakeFillet.hxx>   //创建倒角的类
#include <BRepFilletAPI_MakeChamfer.hxx>  //创建倒棱的类

#include <BRepOffsetAPI_MakePipe.hxx>     //创建管道的类
#include <BRepOffsetAPI_ThruSections.hxx> //通过截面创建几何体的类

#include <BRepAlgoAPI_Cut.hxx>            //进行几何体的类
#include <BRepAlgoAPI_Fuse.hxx>           //进行几何体融合的类
#include <BRepAlgoAPI_Common.hxx>         //进行几何体求交的类

#include <AIS_Shape.hxx>                  //用于可视化几何体的类
#include <AIS_Point.hxx>

#include <AIS_Axis.hxx>                   //引入坐标轴
#include <Geom_Line.hxx>
#include <Quantity_Color.hxx>
#include <Geom_Axis2Placement.hxx>
#include <AIS_Trihedron.hxx>
//#include <AIS_InteractiveContext.hxx>
//#include <Prs3d_Drawer.hxx>

#include <STEPControl_Reader.hxx>
#include <StlAPI_Reader.hxx>
#include <QElapsedTimer>                //用于计时
#include <Eigen>
#include <QVBoxLayout>
#include <QPushButton>

#include <Resource_Unicode.hxx>
#include <AIS_TextLabel.hxx>
#include <QLabel>
#include <Geom_BSplineCurve.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <Prs3d_LineAspect.hxx>
#include <Geom_CartesianPoint.hxx>
#include <Geom_Line.hxx>
#include <gce_MakeLin.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <GC_MakeSegment.hxx>

#include <TopOpeBRep_ShapeIntersector.hxx>

occQt::occQt(QWidget *parent)
    : QMainWindow(parent)
{
    ui.setupUi(this);

    myOccView = new OccView(this);

    //绘制坐标系
    gp_Pnt oPnt(0, 0, 0);  // 原点

    gp_Vec vX(1, 0, 0);  // X 轴向量
    gp_Dir aixX(vX / vX.Magnitude());  // X 轴方向

    gp_Vec vZ(0, 0, 1);  // Z 轴向量
    gp_Dir aixZ(vZ / vZ.Magnitude());  // Z 轴方向

    gp_Vec vY = vZ.Crossed(vX);  // Y 轴向量，通过 Z 轴和 X 轴的叉乘计算
    gp_Dir aixY(vY / vY.Magnitude());  // Y 轴方向

    gp_Ax2 ax = gp_Ax2(oPnt, aixZ, aixX);  // 使用标准的 X、Y、Z 轴方向创建坐标系
    Handle(Geom_Axis2Placement) TrihedronAxis = new Geom_Axis2Placement(ax);
    Handle(AIS_Trihedron) partTrihedron = new AIS_Trihedron(TrihedronAxis);
    myOccView->getContext()->Display(partTrihedron, Standard_True);

    setCentralWidget(myOccView);
    init();
    createActions();
    createMenus();
    createToolBars();
    initTreeDockWidget();
}

occQt::~occQt()
{

}

void occQt::createActions( void )
{
    // File
    connect(ui.actionExit, &QAction::triggered, this, &QWidget::close);

    // View
    connect(ui.actionZoom, &QAction::triggered, myOccView, &OccView::zoom);
    connect(ui.actionPan, &QAction::triggered, myOccView, &OccView::pan);
    connect(ui.actionRotate, &QAction::triggered, myOccView, &OccView::rotate);

    connect(ui.actionReset, &QAction::triggered, myOccView, &OccView::reset);
    connect(ui.actionFitAll, &QAction::triggered, myOccView, &OccView::fitAll);

    // teach
    connect(ui.actionteach,&QAction::triggered,this,&occQt::openTeach);

    // Weld information
    connect(ui.actionWeldInformation,&QAction::triggered,this,&occQt::openWeldInformation);

    // displaymode
    connect(ui.actionShaded,&QAction::triggered,this,[=](){
        myOccView->getContext()->SetDisplayMode(AIS_Shaded, Standard_True);
    }); //实体显示
    connect(ui.actionWireFrame,&QAction::triggered,this,[=](){
        myOccView->getContext()->SetDisplayMode(AIS_WireFrame,true);
    });

    // Primitive
    connect(ui.actionBox, &QAction::triggered, this, &occQt::makeBox);
    connect(ui.actionCone, &QAction::triggered, this, &occQt::makeCone);
    connect(ui.actionSphere, &QAction::triggered, this, &occQt::makeSphere);
    connect(ui.actionCylinder, &QAction::triggered, this, &occQt::makeCylinder);
    connect(ui.actionTorus, &QAction::triggered, this, &occQt::makeTorus);

    // Modeling
    connect(ui.actionFillet, &QAction::triggered, this, &occQt::makeFillet);
    connect(ui.actionChamfer, &QAction::triggered, this, &occQt::makeChamfer);
    connect(ui.actionExtrude, &QAction::triggered, this, &occQt::makeExtrude);
    connect(ui.actionRevolve, &QAction::triggered, this, &occQt::makeRevol);
    connect(ui.actionLoft, &QAction::triggered, this, &occQt::makeLoft);

    connect(ui.actionCut, &QAction::triggered, this, &occQt::testCut);
    connect(ui.actionFuse, &QAction::triggered, this, &occQt::testFuse);
    connect(ui.actionCommon, &QAction::triggered, this, &occQt::testCommon);

    connect(ui.actionHelix, &QAction::triggered, this, &occQt::testHelix);

    // Help
    connect(ui.actionAbout, &QAction::triggered, this, &occQt::about);

    // export robot/tool
    connect(ui.actionIRB120,&QAction::triggered,this,&occQt::ABBIRB120);
    connect(ui.actionSpintecTool,&QAction::triggered,this,&occQt::SpintecTool);
    connect(ui.actionecustModel,&QAction::triggered,this,&occQt::EcustModel);
    connect(ui.actionXB7,&QAction::triggered,this,&occQt::ROKAEXB7);
    connect(ui.action01_2,&QAction::triggered,this,&occQt::Equipment01);
    connect(ui.action02,&QAction::triggered,this,&occQt::Equipment02);
    connect(ui.action05,&QAction::triggered,this,&occQt::Equipment05);
    connect(ui.action06,&QAction::triggered,this,&occQt::Equipment06);
    connect(ui.action_2,&QAction::triggered,this,&occQt::EquipmentBeam1);
    connect(ui.action3,&QAction::triggered,this,&occQt::EquipmentBeam2);

    connect(ui.actiondeleteModel,&QAction::triggered,this,&occQt::openTreeWidget);

    //save related model file
    connect(ui.actionrobot_tool,&QAction::triggered,this,&occQt::saveRobot_ToolModelFile);
    connect(ui.actionequipment_or_others,&QAction::triggered,this,&occQt::saveEquipment_Others);

    //open model file
    connect(ui.actionothers,&QAction::triggered,this,&occQt::exportModel);

    //pathPlanning
    connect(ui.actionsetStartPoint,&QAction::triggered,this,&occQt::setPathPoint);
    connect(ui.actionsetEndPoint,&QAction::triggered,this,&occQt::setPathPoint);
    connect(ui.actionTransitionPoint,&QAction::triggered,this,&occQt::setPathPoint);
    connect(ui.actionpathPlanning,&QAction::triggered,this,&occQt::openPathPlanning);
    connect(ui.actiontransmitPoint,&QAction::triggered,this,&occQt::openTransmitPoint);

    //test
    connect(ui.actiontest,&QAction::triggered,this,&occQt::test);
    connect(ui.actionCollisionDetection,&QAction::triggered,this,&occQt::collisionDetectionTest);
}

void occQt::createMenus( void )
{
}

void occQt::createToolBars( void )
{
    QToolBar* aToolBar = addToolBar(tr("&Navigate"));
    aToolBar->addAction(ui.actionZoom);
    aToolBar->addAction(ui.actionPan);
    aToolBar->addAction(ui.actionRotate);

    aToolBar = addToolBar(tr("&View"));
    aToolBar->addAction(ui.actionReset);
    aToolBar->addAction(ui.actionFitAll);

    aToolBar = addToolBar(tr("&Tree"));
    aToolBar->addAction(ui.actiondeleteModel);

    aToolBar = addToolBar(tr("&teach"));
    aToolBar->addAction(ui.actionteach);

    aToolBar = addToolBar(tr("&Weld information"));
    aToolBar->addAction(ui.actionWeldInformation);

    aToolBar = addToolBar(tr("Path Planning"));
    aToolBar->addAction(ui.actionsetStartPoint);
    aToolBar->addAction(ui.actionTransitionPoint);
    aToolBar->addAction(ui.actionsetEndPoint);
    aToolBar->addAction(ui.actionpathPlanning);
    aToolBar->addAction(ui.actiontransmitPoint);

    aToolBar = addToolBar(tr("Simulation"));
    aToolBar->addAction(ui.actionsimulate);

    aToolBar = addToolBar(tr("&Primitive"));
    aToolBar->addAction(ui.actionBox);
    aToolBar->addAction(ui.actionCone);
    aToolBar->addAction(ui.actionSphere);
    aToolBar->addAction(ui.actionCylinder);
    aToolBar->addAction(ui.actionTorus);

    aToolBar = addToolBar(tr("&Modeling"));
    aToolBar->addAction(ui.actionFillet);
    aToolBar->addAction(ui.actionChamfer);
    aToolBar->addAction(ui.actionExtrude);
    aToolBar->addAction(ui.actionRevolve);
    aToolBar->addAction(ui.actionLoft);
    aToolBar->addSeparator();
    aToolBar->addAction(ui.actionCut);
    aToolBar->addAction(ui.actionFuse);
    aToolBar->addAction(ui.actionCommon);
    aToolBar->addSeparator();
    aToolBar->addAction(ui.actionHelix);

    aToolBar = addToolBar(tr("Help"));
    aToolBar->addAction(ui.actionAbout);

}

void occQt::about()
{
    QMessageBox::about(this, tr("关于 occQt-robot"),
        tr("<h2>occQt-robot 1.0</h2>"
        "<p>Copyright &copy; 2974117694@qq.com"
        "<p>occQt-robot是一款基于Qt框架和OpenCASCADE三维建模框架的工业机器人仿真软件"));
}

void occQt::init()
{
    // 当前文件路径
    QString currentPath = "D:/tmp/occQt-master";

    qsrand(QTime::currentTime().msec());

    DockWidget_currentPos=new QDockWidget("current pos",this);
    TableQWidget=new QTableWidget(2,6);
    TableQWidget->verticalHeader()->hide();      //隐藏行表头
    TableQWidget->horizontalHeader()->hide();    //隐藏列表头
    TableQWidget->setMaximumHeight(122);
    QTableWidgetItem *headerItem1 = new QTableWidgetItem("X(mm)");
    QTableWidgetItem *headerItem2 = new QTableWidgetItem("Y(mm)");
    QTableWidgetItem *headerItem3 = new QTableWidgetItem("Z(mm)");
    QTableWidgetItem *headerItem4 = new QTableWidgetItem("EX(°)");
    QTableWidgetItem *headerItem5 = new QTableWidgetItem("EY(°)");
    QTableWidgetItem *headerItem6 = new QTableWidgetItem("EZ(°)");
    headerItem1->setTextAlignment(Qt::AlignCenter);
    headerItem2->setTextAlignment(Qt::AlignCenter);
    headerItem3->setTextAlignment(Qt::AlignCenter);
    headerItem4->setTextAlignment(Qt::AlignCenter);
    headerItem5->setTextAlignment(Qt::AlignCenter);
    headerItem6->setTextAlignment(Qt::AlignCenter);
    TableQWidget->setItem(0, 0, headerItem1);
    TableQWidget->setItem(0, 1, headerItem2);
    TableQWidget->setItem(0, 2, headerItem3);
    TableQWidget->setItem(0, 3, headerItem4);
    TableQWidget->setItem(0, 4, headerItem5);
    TableQWidget->setItem(0, 5, headerItem6);

    //TableQWidget->resize(800,100);
    DockWidget_currentPos->setMaximumHeight(122);
    DockWidget_currentPos->setFeatures(QDockWidget::DockWidgetClosable);
    DockWidget_currentPos->setAllowedAreas(Qt::RightDockWidgetArea);
//    DockWidget_currentPos->setMinimumWidth(460);
//    DockWidget_currentPos->setMaximumHeight(350);
    DockWidget_currentPos->setWidget(TableQWidget);
    addDockWidget(Qt::BottomDockWidgetArea,DockWidget_currentPos);

//    myOccView->getContext()->Deactivate();
//    myOccView->getContext()->Activate(AIS_Shape::SelectionMode(TopAbs_VERTEX));

//    connect(myOccView,&OccView::selectionChanged,[=](){
//        // 定义全局变量存储先前选定的对象
//        Handle(AIS_InteractiveObject) previousSelectedObject;

//        // 遍历当前对象列表并打印每个对象
//        std::cout << "Current objects: " << std::endl;
//        myOccView->getContext()->InitSelected();
//        while (myOccView->getContext()->MoreSelected()) {
//            Handle(AIS_InteractiveObject) currentObj = myOccView->getContext()->SelectedInteractive();
//            qDebug()<<currentObj->Type();
//            if(!currentObj.IsNull())
//            {
//                // 检查对象是否是点
//                if(currentObj->IsKind(STANDARD_TYPE(AIS_Point)))
//                {
//                    // 从选择的对象获取ID
//                    Handle(AIS_Point) selectedPoint = Handle(AIS_Point)::DownCast(currentObj);
//                    int pointId = pointIdMap.key(selectedPoint);

//                    // 现在我们有了点的ID，可以进行相应的操作
//                    qDebug() << "Selected point ID:" << pointId;

//                }
//            }



// //            // 检查当前对象是否与先前选定的对象相同
// //            if (currentObj == previousSelectedObject) {
// //                // 将选中的对象颜色修改为黑色
// //                currentObj->SetColor(Quantity_Color(0.0, 0.0, 0.0, Quantity_TOC_RGB));
// //            } else {
// //                // 将先前选定的对象的颜色恢复为原始颜色
// //                if (!previousSelectedObject.IsNull()) {
// //                    previousSelectedObject->SetColor(Quantity_NOC_AZURE);
// //                }
// //                currentObj->SetColor(Quantity_Color(0.0, 0.0, 0.0, Quantity_TOC_RGB));
// //                previousSelectedObject=currentObj;
// //            }

//            myOccView->getContext()->NextSelected();
//        }
//    });


}
//创建一个立方体
void occQt::makeBox()
{
    Modeling::makeBox(this,currentExistModel);
}

//创建圆锥体
void occQt::makeCone()
{
    Modeling::makeCone(this,currentExistModel);
}

void occQt::makeSphere()
{
    Modeling::makeSphere(this,currentExistModel);
}

void occQt::makeCylinder()
{
    Modeling::makeCylinder(this,currentExistModel);
}

void occQt::makeTorus()
{
    Modeling::makeTorus(this,currentExistModel);
//    gp_Ax2 anAxis;
//    anAxis.SetLocation(gp_Pnt(0.0, 40.0, 0.0));

//    TopoDS_Shape aTopoTorus = BRepPrimAPI_MakeTorus(anAxis, 3.0, 1.0).Shape();
//    Handle(AIS_Shape) anAisTorus = new AIS_Shape(aTopoTorus);

//    anAisTorus->SetColor(Quantity_NOC_YELLOW);

//    anAxis.SetLocation(gp_Pnt(8.0, 40.0, 0.0));
//    TopoDS_Shape aTopoElbow = BRepPrimAPI_MakeTorus(anAxis, 3.0, 1.0, M_PI_2).Shape();
//    Handle(AIS_Shape) anAisElbow = new AIS_Shape(aTopoElbow);

//    anAisElbow->SetColor(Quantity_NOC_THISTLE);

//    myOccView->getContext()->Display(anAisTorus, Standard_True);
//    myOccView->getContext()->Display(anAisElbow, Standard_True);
}

void occQt::makeFillet()
{
    gp_Ax2 anAxis;
    anAxis.SetLocation(gp_Pnt(0.0, 50.0, 0.0));

    TopoDS_Shape aTopoBox = BRepPrimAPI_MakeBox(anAxis, 3.0, 4.0, 5.0).Shape();
    BRepFilletAPI_MakeFillet MF(aTopoBox);

    // Add all the edges to fillet.
    for (TopExp_Explorer ex(aTopoBox, TopAbs_EDGE); ex.More(); ex.Next())
    {
        MF.Add(1.0, TopoDS::Edge(ex.Current()));
    }

    Handle(AIS_Shape) anAisShape = new AIS_Shape(MF.Shape());
    anAisShape->SetColor(Quantity_NOC_VIOLET);

    myOccView->getContext()->Display(anAisShape, Standard_True);
}

void occQt::makeChamfer()
{
    gp_Ax2 anAxis;
    anAxis.SetLocation(gp_Pnt(8.0, 50.0, 0.0));

    TopoDS_Shape aTopoBox = BRepPrimAPI_MakeBox(anAxis, 3.0, 4.0, 5.0).Shape();
    BRepFilletAPI_MakeChamfer MC(aTopoBox);
    TopTools_IndexedDataMapOfShapeListOfShape aEdgeFaceMap;

    TopExp::MapShapesAndAncestors(aTopoBox, TopAbs_EDGE, TopAbs_FACE, aEdgeFaceMap);

    for (Standard_Integer i = 1; i <= aEdgeFaceMap.Extent(); ++i)
    {
        TopoDS_Edge anEdge = TopoDS::Edge(aEdgeFaceMap.FindKey(i));
        TopoDS_Face aFace = TopoDS::Face(aEdgeFaceMap.FindFromIndex(i).First());

        MC.Add(0.6, 0.6, anEdge, aFace);
    }

    Handle(AIS_Shape) anAisShape = new AIS_Shape(MC.Shape());
    anAisShape->SetColor(Quantity_NOC_TOMATO);

    myOccView->getContext()->Display(anAisShape, Standard_True);
}

void occQt::makeExtrude()
{
    // prism a vertex result is an edge.
    TopoDS_Vertex aVertex = BRepBuilderAPI_MakeVertex(gp_Pnt(0.0, 60.0, 0.0));
    TopoDS_Shape aPrismVertex = BRepPrimAPI_MakePrism(aVertex, gp_Vec(0.0, 0.0, 5.0));
    Handle(AIS_Shape) anAisPrismVertex = new AIS_Shape(aPrismVertex);

    // prism an edge result is a face.
    TopoDS_Edge anEdge = BRepBuilderAPI_MakeEdge(gp_Pnt(5.0, 60.0, 0.0), gp_Pnt(10.0, 60.0, 0.0));
    TopoDS_Shape aPrismEdge = BRepPrimAPI_MakePrism(anEdge, gp_Vec(0.0, 0.0, 5.0));
    Handle(AIS_Shape) anAisPrismEdge = new AIS_Shape(aPrismEdge);

    // prism a wire result is a shell.
    gp_Ax2 anAxis;
    anAxis.SetLocation(gp_Pnt(16.0, 60.0, 0.0));

    TopoDS_Edge aCircleEdge = BRepBuilderAPI_MakeEdge(gp_Circ(anAxis, 3.0));
    TopoDS_Wire aCircleWire = BRepBuilderAPI_MakeWire(aCircleEdge);
    TopoDS_Shape aPrismCircle = BRepPrimAPI_MakePrism(aCircleWire, gp_Vec(0.0, 0.0, 5.0));
    Handle(AIS_Shape) anAisPrismCircle = new AIS_Shape(aPrismCircle);

    // prism a face or a shell result is a solid.
    anAxis.SetLocation(gp_Pnt(24.0, 60.0, 0.0));
    TopoDS_Edge aEllipseEdge = BRepBuilderAPI_MakeEdge(gp_Elips(anAxis, 3.0, 2.0));
    TopoDS_Wire aEllipseWire = BRepBuilderAPI_MakeWire(aEllipseEdge);
    TopoDS_Face aEllipseFace = BRepBuilderAPI_MakeFace(gp_Pln(gp::XOY()), aEllipseWire);
    TopoDS_Shape aPrismEllipse = BRepPrimAPI_MakePrism(aEllipseFace, gp_Vec(0.0, 0.0, 5.0));
    Handle(AIS_Shape) anAisPrismEllipse = new AIS_Shape(aPrismEllipse);

    anAisPrismVertex->SetColor(Quantity_NOC_PAPAYAWHIP);
    anAisPrismEdge->SetColor(Quantity_NOC_PEACHPUFF);
    anAisPrismCircle->SetColor(Quantity_NOC_PERU);
    anAisPrismEllipse->SetColor(Quantity_NOC_PINK);

    myOccView->getContext()->Display(anAisPrismVertex, Standard_True);
    myOccView->getContext()->Display(anAisPrismEdge, Standard_True);
    myOccView->getContext()->Display(anAisPrismCircle, Standard_True);
    myOccView->getContext()->Display(anAisPrismEllipse, Standard_True);
}

void occQt::makeRevol()
{
    gp_Ax1 anAxis;

    // revol a vertex result is an edge.
    anAxis.SetLocation(gp_Pnt(0.0, 70.0, 0.0));
    TopoDS_Vertex aVertex = BRepBuilderAPI_MakeVertex(gp_Pnt(2.0, 70.0, 0.0));
    TopoDS_Shape aRevolVertex = BRepPrimAPI_MakeRevol(aVertex, anAxis);
    Handle(AIS_Shape) anAisRevolVertex = new AIS_Shape(aRevolVertex);

    // revol an edge result is a face.
    anAxis.SetLocation(gp_Pnt(8.0, 70.0, 0.0));
    TopoDS_Edge anEdge = BRepBuilderAPI_MakeEdge(gp_Pnt(6.0, 70.0, 0.0), gp_Pnt(6.0, 70.0, 5.0));
    TopoDS_Shape aRevolEdge = BRepPrimAPI_MakeRevol(anEdge, anAxis);
    Handle(AIS_Shape) anAisRevolEdge = new AIS_Shape(aRevolEdge);

    // revol a wire result is a shell.
    anAxis.SetLocation(gp_Pnt(20.0, 70.0, 0.0));
    anAxis.SetDirection(gp::DY());

    TopoDS_Edge aCircleEdge = BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(15.0, 70.0, 0.0), gp::DZ()), 1.5));
    TopoDS_Wire aCircleWire = BRepBuilderAPI_MakeWire(aCircleEdge);
    TopoDS_Shape aRevolCircle = BRepPrimAPI_MakeRevol(aCircleWire, anAxis, M_PI_2);
    Handle(AIS_Shape) anAisRevolCircle = new AIS_Shape(aRevolCircle);

    // revol a face result is a solid.
    anAxis.SetLocation(gp_Pnt(30.0, 70.0, 0.0));
    anAxis.SetDirection(gp::DY());

    TopoDS_Edge aEllipseEdge = BRepBuilderAPI_MakeEdge(gp_Elips(gp_Ax2(gp_Pnt(25.0, 70.0, 0.0), gp::DZ()), 3.0, 2.0));
    TopoDS_Wire aEllipseWire = BRepBuilderAPI_MakeWire(aEllipseEdge);
    TopoDS_Face aEllipseFace = BRepBuilderAPI_MakeFace(gp_Pln(gp::XOY()), aEllipseWire);
    TopoDS_Shape aRevolEllipse = BRepPrimAPI_MakeRevol(aEllipseFace, anAxis, M_PI_4);
    Handle(AIS_Shape) anAisRevolEllipse = new AIS_Shape(aRevolEllipse);

    anAisRevolVertex->SetColor(Quantity_NOC_LIMEGREEN);
    anAisRevolEdge->SetColor(Quantity_NOC_LINEN);
    anAisRevolCircle->SetColor(Quantity_NOC_MAGENTA1);
    anAisRevolEllipse->SetColor(Quantity_NOC_MAROON);

    myOccView->getContext()->Display(anAisRevolVertex, Standard_True);
    myOccView->getContext()->Display(anAisRevolEdge, Standard_True);
    myOccView->getContext()->Display(anAisRevolCircle, Standard_True);
    myOccView->getContext()->Display(anAisRevolEllipse, Standard_True);
}

void occQt::makeLoft()
{
    // bottom wire.
    TopoDS_Edge aCircleEdge = BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(0.0, 80.0, 0.0), gp::DZ()), 1.5));
    TopoDS_Wire aCircleWire = BRepBuilderAPI_MakeWire(aCircleEdge);

    // top wire.
    BRepBuilderAPI_MakePolygon aPolygon;
    aPolygon.Add(gp_Pnt(-3.0, 77.0, 6.0));
    aPolygon.Add(gp_Pnt(3.0, 77.0, 6.0));
    aPolygon.Add(gp_Pnt(3.0, 83.0, 6.0));
    aPolygon.Add(gp_Pnt(-3.0, 83.0, 6.0));
    aPolygon.Close();

    BRepOffsetAPI_ThruSections aShellGenerator;
    BRepOffsetAPI_ThruSections aSolidGenerator(true);

    aShellGenerator.AddWire(aCircleWire);
    aShellGenerator.AddWire(aPolygon.Wire());

    aSolidGenerator.AddWire(aCircleWire);
    aSolidGenerator.AddWire(aPolygon.Wire());

    // translate the solid.
    gp_Trsf aTrsf;
    aTrsf.SetTranslation(gp_Vec(18.0, 0.0, 0.0));
    BRepBuilderAPI_Transform aTransform(aSolidGenerator.Shape(), aTrsf);

    Handle(AIS_Shape) anAisShell = new AIS_Shape(aShellGenerator.Shape());
    Handle(AIS_Shape) anAisSolid = new AIS_Shape(aTransform.Shape());

    anAisShell->SetColor(Quantity_NOC_OLIVEDRAB);
    anAisSolid->SetColor(Quantity_NOC_PEACHPUFF);

    myOccView->getContext()->Display(anAisShell, Standard_True);
    myOccView->getContext()->Display(anAisSolid, Standard_True);
}

void occQt::testCut()
{
    gp_Ax2 anAxis;
    anAxis.SetLocation(gp_Pnt(0.0, 90.0, 0.0));

    TopoDS_Shape aTopoBox = BRepPrimAPI_MakeBox(anAxis, 3.0, 4.0, 5.0).Shape();
    TopoDS_Shape aTopoSphere = BRepPrimAPI_MakeSphere(anAxis, 2.5).Shape();
    TopoDS_Shape aCuttedShape1 = BRepAlgoAPI_Cut(aTopoBox, aTopoSphere);
    TopoDS_Shape aCuttedShape2 = BRepAlgoAPI_Cut(aTopoSphere, aTopoBox);

    gp_Trsf aTrsf;
    aTrsf.SetTranslation(gp_Vec(8.0, 0.0, 0.0));
    BRepBuilderAPI_Transform aTransform1(aCuttedShape1, aTrsf);

    aTrsf.SetTranslation(gp_Vec(16.0, 0.0, 0.0));
    BRepBuilderAPI_Transform aTransform2(aCuttedShape2, aTrsf);

    Handle(AIS_Shape) anAisBox = new AIS_Shape(aTopoBox);
    Handle(AIS_Shape) anAisSphere = new AIS_Shape(aTopoSphere);
    Handle(AIS_Shape) anAisCuttedShape1 = new AIS_Shape(aTransform1.Shape());
    Handle(AIS_Shape) anAisCuttedShape2 = new AIS_Shape(aTransform2.Shape());

    anAisBox->SetColor(Quantity_NOC_SPRINGGREEN);
    anAisSphere->SetColor(Quantity_NOC_STEELBLUE);
    anAisCuttedShape1->SetColor(Quantity_NOC_TAN);
    anAisCuttedShape2->SetColor(Quantity_NOC_SALMON);

    myOccView->getContext()->Display(anAisBox, Standard_True);
    myOccView->getContext()->Display(anAisSphere, Standard_True);
    myOccView->getContext()->Display(anAisCuttedShape1, Standard_True);
    myOccView->getContext()->Display(anAisCuttedShape2, Standard_True);
}

void occQt::testFuse()
{
    gp_Ax2 anAxis;
    anAxis.SetLocation(gp_Pnt(0.0, 100.0, 0.0));

    TopoDS_Shape aTopoBox = BRepPrimAPI_MakeBox(anAxis, 3.0, 4.0, 5.0).Shape();
    TopoDS_Shape aTopoSphere = BRepPrimAPI_MakeSphere(anAxis, 2.5).Shape();
    TopoDS_Shape aFusedShape = BRepAlgoAPI_Fuse(aTopoBox, aTopoSphere);

    gp_Trsf aTrsf;
    aTrsf.SetTranslation(gp_Vec(8.0, 0.0, 0.0));
    BRepBuilderAPI_Transform aTransform(aFusedShape, aTrsf);

    Handle(AIS_Shape) anAisBox = new AIS_Shape(aTopoBox);
    Handle(AIS_Shape) anAisSphere = new AIS_Shape(aTopoSphere);
    Handle(AIS_Shape) anAisFusedShape = new AIS_Shape(aTransform.Shape());

    anAisBox->SetColor(Quantity_NOC_SPRINGGREEN);
    anAisSphere->SetColor(Quantity_NOC_STEELBLUE);
    anAisFusedShape->SetColor(Quantity_NOC_ROSYBROWN);

    myOccView->getContext()->Display(anAisBox, Standard_True);
    myOccView->getContext()->Display(anAisSphere, Standard_True);
    myOccView->getContext()->Display(anAisFusedShape, Standard_True);
}

void occQt::testCommon()
{
    gp_Ax2 anAxis;
    anAxis.SetLocation(gp_Pnt(0.0, 110.0, 0.0));

    TopoDS_Shape aTopoBox = BRepPrimAPI_MakeBox(anAxis, 3.0, 4.0, 5.0).Shape();
    TopoDS_Shape aTopoSphere = BRepPrimAPI_MakeSphere(anAxis, 2.5).Shape();
    TopoDS_Shape aCommonShape = BRepAlgoAPI_Common(aTopoBox, aTopoSphere);

    gp_Trsf aTrsf;
    aTrsf.SetTranslation(gp_Vec(8.0, 0.0, 0.0));
    BRepBuilderAPI_Transform aTransform(aCommonShape, aTrsf);

    Handle(AIS_Shape) anAisBox = new AIS_Shape(aTopoBox);
    Handle(AIS_Shape) anAisSphere = new AIS_Shape(aTopoSphere);
    Handle(AIS_Shape) anAisCommonShape = new AIS_Shape(aTransform.Shape());

    anAisBox->SetColor(Quantity_NOC_SPRINGGREEN);
    anAisSphere->SetColor(Quantity_NOC_STEELBLUE);
    anAisCommonShape->SetColor(Quantity_NOC_ROYALBLUE);

    myOccView->getContext()->Display(anAisBox, Standard_True);
    myOccView->getContext()->Display(anAisSphere, Standard_True);
    myOccView->getContext()->Display(anAisCommonShape, Standard_True);
}

void occQt::testHelix()
{
    makeCylindricalHelix();

    makeConicalHelix();

    makeToroidalHelix();
}

void occQt::makeCylindricalHelix()
{
    Standard_Real aRadius = 3.0;
    Standard_Real aPitch = 1.0;

    // the pcurve is a 2d line in the parametric space.
    gp_Lin2d aLine2d(gp_Pnt2d(0.0, 0.0), gp_Dir2d(aRadius, aPitch));

    Handle(Geom2d_TrimmedCurve) aSegment = GCE2d_MakeSegment(aLine2d, 0.0, M_PI * 2.0).Value();

    Handle(Geom_CylindricalSurface) aCylinder = new Geom_CylindricalSurface(gp::XOY(), aRadius);

    TopoDS_Edge aHelixEdge = BRepBuilderAPI_MakeEdge(aSegment, aCylinder, 0.0, 6.0 * M_PI).Edge();

    gp_Trsf aTrsf;
    aTrsf.SetTranslation(gp_Vec(0.0, 120.0, 0.0));
    BRepBuilderAPI_Transform aTransform(aHelixEdge, aTrsf);

    Handle(AIS_Shape) anAisHelixCurve = new AIS_Shape(aTransform.Shape());

    myOccView->getContext()->Display(anAisHelixCurve, Standard_True);

    // sweep a circle profile along the helix curve.
    // there is no curve3d in the pcurve edge, so approx one.
    BRepLib::BuildCurve3d(aHelixEdge);

    gp_Ax2 anAxis;
    anAxis.SetDirection(gp_Dir(0.0, 4.0, 1.0));
    anAxis.SetLocation(gp_Pnt(aRadius, 0.0, 0.0));

    gp_Circ aProfileCircle(anAxis, 0.3);

    TopoDS_Edge aProfileEdge = BRepBuilderAPI_MakeEdge(aProfileCircle).Edge();
    TopoDS_Wire aProfileWire = BRepBuilderAPI_MakeWire(aProfileEdge).Wire();
    TopoDS_Face aProfileFace = BRepBuilderAPI_MakeFace(aProfileWire).Face();

    TopoDS_Wire aHelixWire = BRepBuilderAPI_MakeWire(aHelixEdge).Wire();

    BRepOffsetAPI_MakePipe aPipeMaker(aHelixWire, aProfileFace);

    if (aPipeMaker.IsDone())
    {
        aTrsf.SetTranslation(gp_Vec(8.0, 120.0, 0.0));
        BRepBuilderAPI_Transform aPipeTransform(aPipeMaker.Shape(), aTrsf);

        Handle(AIS_Shape) anAisPipe = new AIS_Shape(aPipeTransform.Shape());
        anAisPipe->SetColor(Quantity_NOC_CORAL);
        myOccView->getContext()->Display(anAisPipe, Standard_True);
    }
}

/**
 * make conical helix, it is the same as the cylindrical helix,
 * the only different is the surface.
 */
void occQt::makeConicalHelix()
{
    Standard_Real aRadius = 3.0;
    Standard_Real aPitch = 1.0;

    // the pcurve is a 2d line in the parametric space.
    gp_Lin2d aLine2d(gp_Pnt2d(0.0, 0.0), gp_Dir2d(aRadius, aPitch));

    Handle(Geom2d_TrimmedCurve) aSegment = GCE2d_MakeSegment(aLine2d, 0.0, M_PI * 2.0).Value();

    Handle(Geom_ConicalSurface) aCylinder = new Geom_ConicalSurface(gp::XOY(), M_PI / 6.0, aRadius);

    TopoDS_Edge aHelixEdge = BRepBuilderAPI_MakeEdge(aSegment, aCylinder, 0.0, 6.0 * M_PI).Edge();

    gp_Trsf aTrsf;
    aTrsf.SetTranslation(gp_Vec(18.0, 120.0, 0.0));
    BRepBuilderAPI_Transform aTransform(aHelixEdge, aTrsf);

    Handle(AIS_Shape) anAisHelixCurve = new AIS_Shape(aTransform.Shape());

    myOccView->getContext()->Display(anAisHelixCurve, Standard_True);

    // sweep a circle profile along the helix curve.
    // there is no curve3d in the pcurve edge, so approx one.
    BRepLib::BuildCurve3d(aHelixEdge);

    gp_Ax2 anAxis;
    anAxis.SetDirection(gp_Dir(0.0, 4.0, 1.0));
    anAxis.SetLocation(gp_Pnt(aRadius, 0.0, 0.0));

    gp_Circ aProfileCircle(anAxis, 0.3);

    TopoDS_Edge aProfileEdge = BRepBuilderAPI_MakeEdge(aProfileCircle).Edge();
    TopoDS_Wire aProfileWire = BRepBuilderAPI_MakeWire(aProfileEdge).Wire();
    TopoDS_Face aProfileFace = BRepBuilderAPI_MakeFace(aProfileWire).Face();

    TopoDS_Wire aHelixWire = BRepBuilderAPI_MakeWire(aHelixEdge).Wire();

    BRepOffsetAPI_MakePipe aPipeMaker(aHelixWire, aProfileFace);

    if (aPipeMaker.IsDone())
    {
        aTrsf.SetTranslation(gp_Vec(28.0, 120.0, 0.0));
        BRepBuilderAPI_Transform aPipeTransform(aPipeMaker.Shape(), aTrsf);

        Handle(AIS_Shape) anAisPipe = new AIS_Shape(aPipeTransform.Shape());
        anAisPipe->SetColor(Quantity_NOC_DARKGOLDENROD);
        myOccView->getContext()->Display(anAisPipe, Standard_True);
    }
}

void occQt::makeToroidalHelix()
{
    Standard_Real aRadius = 1.0;
    Standard_Real aSlope = 0.05;

    // the pcurve is a 2d line in the parametric space.
    gp_Lin2d aLine2d(gp_Pnt2d(0.0, 0.0), gp_Dir2d(aSlope, 1.0));

    Handle(Geom2d_TrimmedCurve) aSegment = GCE2d_MakeSegment(aLine2d, 0.0, M_PI * 2.0).Value();

    Handle(Geom_ToroidalSurface) aCylinder = new Geom_ToroidalSurface(gp::XOY(), aRadius * 5.0, aRadius);

    TopoDS_Edge aHelixEdge = BRepBuilderAPI_MakeEdge(aSegment, aCylinder, 0.0, 2.0 * M_PI / aSlope).Edge();

    gp_Trsf aTrsf;
    aTrsf.SetTranslation(gp_Vec(45.0, 120.0, 0.0));
    BRepBuilderAPI_Transform aTransform(aHelixEdge, aTrsf);

    Handle(AIS_Shape) anAisHelixCurve = new AIS_Shape(aTransform.Shape());

    myOccView->getContext()->Display(anAisHelixCurve, Standard_True);

    // sweep a circle profile along the helix curve.
    // there is no curve3d in the pcurve edge, so approx one.
    BRepLib::BuildCurve3d(aHelixEdge);

    gp_Ax2 anAxis;
    anAxis.SetDirection(gp_Dir(0.0, 0.0, 1.0));
    anAxis.SetLocation(gp_Pnt(aRadius * 6.0, 0.0, 0.0));

    gp_Circ aProfileCircle(anAxis, 0.3);

    TopoDS_Edge aProfileEdge = BRepBuilderAPI_MakeEdge(aProfileCircle).Edge();
    TopoDS_Wire aProfileWire = BRepBuilderAPI_MakeWire(aProfileEdge).Wire();
    TopoDS_Face aProfileFace = BRepBuilderAPI_MakeFace(aProfileWire).Face();

    TopoDS_Wire aHelixWire = BRepBuilderAPI_MakeWire(aHelixEdge).Wire();

    BRepOffsetAPI_MakePipe aPipeMaker(aHelixWire, aProfileFace);

    if (aPipeMaker.IsDone())
    {
        aTrsf.SetTranslation(gp_Vec(60.0, 120.0, 0.0));
        BRepBuilderAPI_Transform aPipeTransform(aPipeMaker.Shape(), aTrsf);

        Handle(AIS_Shape) anAisPipe = new AIS_Shape(aPipeTransform.Shape());
        anAisPipe->SetColor(Quantity_NOC_CORNSILK1);
        myOccView->getContext()->Display(anAisPipe, Standard_True);
    }
}

void occQt::openTeach(void)
{   
    if(!isHaveRobot){
        QMessageBox::warning(this,"注意","请先导入一个机器人");
        return;
    }


    if(teachDockWidget_Angle->isHidden()){
        teachDockWidget_Angle->show();
        teachDockWidget_Pose->show();
    }
    else {
        teachDockWidget_Angle->hide();
        teachDockWidget_Pose->hide();
    }

}

void occQt::openWeldInformation(void)
{
    if(!isHaveRobot){
        QMessageBox::warning(this,"注意","请先导入一个机器人");
        return;
    }
    if(currentRobot->equipment.size()==0)
    {
        QMessageBox::warning(this,"注意","请先导入工件");
        return;
    }
    WeldInformation* myWeldInformation=new WeldInformation(this,currentRobot,myOccView);
    myWeldInformation->show();

}

void occQt::ABBIRB120()
{
//    QElapsedTimer mstimer;
//    mstimer.start();

//    //读取STEP文件
//    STEPControl_Reader reader;
//    reader.ReadFile("D:\\tmp\\occQt-master\\Robot\\ABB\\IRB120\\STEP Files\\IRB120_3-58_IRB5_rev1_STEP_c\\IRB120_3-58_IRC5_rev1.STEP");
//    //检查文件加载状态
//    reader.PrintCheckLoad(Standard_False,IFSelect_ItemsByEntity);
//    //加载STEP文件
//    Standard_Integer NbRoots = reader.NbRootsForTransfer();// 获取可转移根的数量
//    Standard_Integer num = reader.TransferRoots();//翻译所有可转换的根，并返回//成功翻译的次数

//    float time = (double)mstimer.nsecsElapsed()/(double)1000000;
//    qDebug() << time;

//    //读取到TopoDS_Shape结构中
//    TopoDS_Shape aShape = reader.OneShape();
//    Handle(AIS_Shape) myAISSphere = new AIS_Shape(aShape);
//    myOccView->getContext()->Display(myAISSphere, Standard_False);
//    //myAISSphere->SetColor(Quantity_NOC_CYAN);//设置模型颜色

//    //设置边界线条
//    myOccView->getContext()->DefaultDrawer()->SetFaceBoundaryDraw(true);
//    myOccView->getContext()->DefaultDrawer()->SetFaceBoundaryAspect(
//                new Prs3d_LineAspect(Quantity_NOC_CYAN, Aspect_TOL_SOLID, 1.0));
//    myOccView->getContext()->DefaultDrawer()->SetIsoOnTriangulation(true);    //（显示线框）
    QString robotPath=currentPath+"/Robot/ABB/IRB120";
    currentRobot=new robot(robotPath,myOccView);
    QElapsedTimer mstimer;
    mstimer.start();
    currentRobot->dispLinks();
    float time = (double)mstimer.nsecsElapsed()/(double)1000000;
    qDebug() << time;
    isHaveRobot=true;
    initTeach();
    currentRobot->updataCurrentPosDock();
    // 创建树节点
    createTreeNode(currentRobot);
}

void occQt::ROKAEXB7(void)
{
    QString robotPath=currentPath+"/Robot/ROKAE/XB7";
    currentRobot=new robot(robotPath,myOccView);
    QElapsedTimer mstimer;
    mstimer.start();
    currentRobot->dispLinks();
    float time = (double)mstimer.nsecsElapsed()/(double)1000000;
    qDebug() << time;
    isHaveRobot=true;
    initTeach();
    currentRobot->updataCurrentPosDock();
    // 创建树节点
    createTreeNode(currentRobot);
}

void occQt::SpintecTool()
{
    if(!isHaveRobot){
        QMessageBox::warning(this,"注意","请先导入一个机器人");
        return;
    }
    QString toolPath=currentPath+"/Robot/end_tools/SpintecTool";
    currentRobot->tool=new robot(toolPath,myOccView);
    currentRobot->isHaveTool=Standard_True;
    currentRobot->dispTool();
    initTeach();
    currentRobot->updataCurrentPosDock();
    // 创建树节点
    createTreeNode(currentRobot->tool);

}

void occQt::EcustModel(void)
{
    if(!isHaveRobot){
        QMessageBox::warning(this,"注意","请先导入一个机器人");
        return;
    }
    QString toolPath=currentPath+"/Robot/end_tools/华理工具数模";
    currentRobot->tool=new robot(toolPath,myOccView);
    currentRobot->isHaveTool=Standard_True;
    currentRobot->dispTool();
    initTeach();
    currentRobot->updataCurrentPosDock();
    // 创建树节点
    createTreeNode(currentRobot->tool);
}

void occQt::Equipment01()
{
    if(!isHaveRobot){
        QMessageBox::warning(this,"注意","请先导入一个机器人");
        return;
    }
    QString equipmentPath=currentPath+"/Robot/工件&障碍物/01";
    robot* newEquipment=new robot(equipmentPath,myOccView);
//    currentRobot->equipment.append(newEquipment);

    equipmentWidget(currentRobot->equipment,newEquipment);
    if(currentRobot->equipment.size()!=0)
        currentRobot->isHaveEquipment=Standard_True;
    // 创建树节点
    createTreeNode(currentRobot->equipment.last());


//    if(!equipmentWidget(currentRobot->equipment,newEquipment))
//    {
//        newEquipment=nullptr;
//        return;
//    }
//    currentRobot->isHaveEquipment=Standard_True;
//    currentRobot->disEquipment();
}

void occQt::Equipment02()
{
    if(!isHaveRobot){
        QMessageBox::warning(this,"注意","请先导入一个机器人");
        return;
    }
    QString equipmentPath=currentPath+"/Robot/工件&障碍物/02";
    robot* newEquipment=new robot(equipmentPath,myOccView);
    equipmentWidget(currentRobot->equipment,newEquipment);
    if(currentRobot->equipment.size()!=0)
        currentRobot->isHaveEquipment=Standard_True;
    createTreeNode(currentRobot->equipment.last());
}

void occQt::Equipment05()
{
    if(!isHaveRobot){
        QMessageBox::warning(this,"注意","请先导入一个机器人");
        return;
    }
    QString equipmentPath=currentPath+"/Robot/工件&障碍物/05";
    robot* newEquipment=new robot(equipmentPath,myOccView);
    equipmentWidget(currentRobot->equipment,newEquipment);
    if(currentRobot->equipment.size()!=0)
        currentRobot->isHaveEquipment=Standard_True;
    createTreeNode(currentRobot->equipment.last());
}

void occQt::Equipment06()
{
    if(!isHaveRobot){
        QMessageBox::warning(this,"注意","请先导入一个机器人");
        return;
    }
    QString equipmentPath=currentPath+"/Robot/工件&障碍物/06";
    robot* newEquipment=new robot(equipmentPath,myOccView);
    equipmentWidget(currentRobot->equipment,newEquipment);
    if(currentRobot->equipment.size()!=0)
        currentRobot->isHaveEquipment=Standard_True;
    createTreeNode(currentRobot->equipment.last());
}

void occQt::EquipmentBeam1()
{
    if(!isHaveRobot){
        QMessageBox::warning(this,"注意","请先导入一个机器人");
        return;
    }
    QString equipmentPath=currentPath+"/Robot/工件&障碍物/平衡梁1";
    robot* newEquipment=new robot(equipmentPath,myOccView);
    equipmentWidget(currentRobot->equipment,newEquipment);
    if(currentRobot->equipment.size()!=0)
        currentRobot->isHaveEquipment=Standard_True;
    createTreeNode(currentRobot->equipment.last());
}

void occQt::EquipmentBeam2(void)
{
    if(!isHaveRobot){
        QMessageBox::warning(this,"注意","请先导入一个机器人");
        return;
    }
    QString equipmentPath=currentPath+"/Robot/工件&障碍物/平衡梁2";
    robot* newEquipment=new robot(equipmentPath,myOccView);
    equipmentWidget(currentRobot->equipment,newEquipment);
    if(currentRobot->equipment.size()!=0)
        currentRobot->isHaveEquipment=Standard_True;
    createTreeNode(currentRobot->equipment.last());
}

void occQt::equipmentWidget(QVector<robot*>& equipment,robot* tempEquipment)
{
    QDialog *dlg = new QDialog(this); //建立堆区，防止一闪而过
    dlg->setWindowFlags(Qt::Dialog | Qt::CustomizeWindowHint);

    dlg->resize(500, 250);
    dlg->setWindowTitle("位姿调整");
    dlg->setAttribute(Qt::WA_DeleteOnClose); // 55号属性
    dlg->move(200, 200);
    QVBoxLayout *layout = new QVBoxLayout(dlg);
    layout->setSpacing(20); // 设置布局中的空间大小为20像素
    layout->setContentsMargins(5, 5, 5, 5); // 设置布局的边距为5像素

    // 设置工件位置
    QLabel *text1 = new QLabel("设置工件位置:");
    text1->setAlignment(Qt::AlignLeft | Qt::AlignVCenter); // 设置文本左对齐
    layout->addWidget(text1);

    // 位置（立方体构造起点）
    QHBoxLayout *spinBoxLayout1 = new QHBoxLayout();
    QLabel *label1 = new QLabel("X:");
    label1->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox1 = new QDoubleSpinBox();
    QLabel *label2 = new QLabel("Y:");
    label2->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox2 = new QDoubleSpinBox();
    QLabel *label3 = new QLabel("Z:");
    label3->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox3 = new QDoubleSpinBox();
    QSizePolicy spLabel(QSizePolicy::Fixed, QSizePolicy::Preferred); // 设置标签的大小策略
    label1->setSizePolicy(spLabel);
    label2->setSizePolicy(spLabel);
    label3->setSizePolicy(spLabel);
    spinBoxLayout1->addWidget(label1);
    spinBoxLayout1->addWidget(doubleSpinBox1);
    spinBoxLayout1->addWidget(label2);
    spinBoxLayout1->addWidget(doubleSpinBox2);
    spinBoxLayout1->addWidget(label3);
    spinBoxLayout1->addWidget(doubleSpinBox3);
    layout->addLayout(spinBoxLayout1);

    // 设置工件姿态文本
    QLabel *text2 = new QLabel("设置工件姿态:");
    text2->setAlignment(Qt::AlignLeft | Qt::AlignVCenter); // 设置文本左对齐
    layout->addWidget(text2);

    // 大小（立方体长宽高）
    QHBoxLayout *spinBoxLayout2 = new QHBoxLayout();
    QLabel *label4 = new QLabel("RX:");
    label4->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox4 = new QDoubleSpinBox();
    QLabel *label5 = new QLabel("RY:");
    label5->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox5 = new QDoubleSpinBox();
    QLabel *label6 = new QLabel("RZ:");
    label6->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox6 = new QDoubleSpinBox();
    label4->setSizePolicy(spLabel);
    label5->setSizePolicy(spLabel);
    label6->setSizePolicy(spLabel);
    spinBoxLayout2->addWidget(label4);
    spinBoxLayout2->addWidget(doubleSpinBox4);
    spinBoxLayout2->addWidget(label5);
    spinBoxLayout2->addWidget(doubleSpinBox5);
    spinBoxLayout2->addWidget(label6);
    spinBoxLayout2->addWidget(doubleSpinBox6);
    layout->addLayout(spinBoxLayout2);

    layout->addStretch();

    doubleSpinBox1->setRange(-100,100);
    doubleSpinBox2->setRange(-100,100);
    doubleSpinBox3->setRange(-100,100);
    doubleSpinBox4->setRange(-180,180); //建模长方体长宽高最小为1e-4
    doubleSpinBox5->setRange(-180,180);
    doubleSpinBox6->setRange(-180,180);
    doubleSpinBox1->setSingleStep(0.01);
    doubleSpinBox2->setSingleStep(0.01);
    doubleSpinBox3->setSingleStep(0.01);
    Eigen::Matrix4d T0=RelatedMath::occ2eigen(tempEquipment->T0);
    Eigen::Vector3d rXYZ=RelatedMath::tr2rpy(T0);

    doubleSpinBox4->setSingleStep(1);
    doubleSpinBox5->setSingleStep(1);
    doubleSpinBox6->setSingleStep(1);
    doubleSpinBox1->setValue(T0(0,3));
    doubleSpinBox2->setValue(T0(1,3));
    doubleSpinBox3->setValue(T0(2,3));
    doubleSpinBox4->setValue(rXYZ[0]*180/M_PI);
    doubleSpinBox5->setValue(rXYZ[1]*180/M_PI);
    doubleSpinBox6->setValue(rXYZ[2]*180/M_PI);

    // 添加复选框
    QHBoxLayout *checkBoxLayout = new QHBoxLayout();
    QCheckBox *checkBox=new QCheckBox(this);
    checkBox->setText("是否保存位姿参数");
    checkBox->setCheckState(Qt::Checked);
    checkBoxLayout->addWidget(checkBox);
    layout->addLayout(checkBoxLayout);


    // 添加按钮
    QHBoxLayout *buttonLayout = new QHBoxLayout();
    QPushButton *okButton=new QPushButton("确定");
    okButton->setFixedWidth(150); // 设置按钮宽度为100像素
    buttonLayout->addWidget(okButton);
    QPushButton *cancelButton = new QPushButton("取消");
    cancelButton->setFixedWidth(150); // 设置按钮宽度为100像素
    buttonLayout->addWidget(cancelButton);
    layout->addLayout(buttonLayout);

    layout->addStretch();

    dlg->show();

    BRepBuilderAPI_Transform myBRepTransformation(tempEquipment->links[0],tempEquipment->T0);
    tempEquipment->displinks[0]=new AIS_Shape(myBRepTransformation.Shape());

    equipment.append(tempEquipment);
    equipment.last()->displinks[0]->SetTransparency(0.7);
    equipment.last()->displinks[0]->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
    myOccView->getContext()->Display(equipment.last()->displinks[0], Standard_True);
    myOccView->fitAll();

    // 点击确定按钮，完成建模
    connect(okButton,&QPushButton::clicked,[=,&equipment](){
        myOccView->getContext()->Remove(equipment.last()->displinks[0],Standard_False);
        Eigen::Matrix4d T0=Eigen::Matrix4d::Identity();
        T0(0,3)=doubleSpinBox1->value();
        T0(1,3)=doubleSpinBox2->value();
        T0(2,3)=doubleSpinBox3->value();
        Eigen::Vector3d rpy;
        rpy<<doubleSpinBox4->value()*M_PI/180, doubleSpinBox5->value()*M_PI/180, doubleSpinBox6->value()*M_PI/180;
        Eigen::Matrix3d Rotate=RelatedMath::rpy2tr(rpy);
        T0.block<3,3>(0,0)=Rotate;
        BRepBuilderAPI_Transform myBRepTransformation(equipment.last()->links[0],RelatedMath::eigen2occ(T0));
        equipment.last()->displinks[0]=new AIS_Shape(myBRepTransformation.Shape());
        equipment.last()->displinks[0]->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
        myOccView->getContext()->Display(equipment.last()->displinks[0], Standard_True);
        myOccView->Redraw();
        equipment.last()->T0=RelatedMath::eigen2occ(T0);

        if(checkBox->isChecked())
        {
            QFile file(equipment.last()->filePath+"/robot_config.json");
            if(!file.open(QFile::ReadOnly | QFile::Text)){
                qDebug()<<"can't open error";
                return;
            }
            // 读取文件的全部内容
            QByteArray str=file.readAll();
            file.close();
            // QJsonParseError类用于在Json解析期间报告错误
            QJsonParseError jsonError;
            // 将json解析为UTF-8编码的json文档，并从中创建一个QJsonDocument
            // 如果解析成功，返回QJsonDocument,否则返回null
            QJsonDocument doc=QJsonDocument::fromJson(str,&jsonError);
            // 判断是否解析失败
            if(jsonError.error != QJsonParseError::NoError){
                qDebug()<<"Json formatting error!"<<jsonError.error;
                return;
            }
            QJsonObject rootObj=doc.object();
            // 将修改后的矩阵写回JSON
            QJsonArray newT0Array;
            for (int i = 0; i < 4; ++i) {
                QJsonArray rowArray;
                for (int j = 0; j < 4; ++j) {
                    rowArray.append(T0(i, j));
                }
                newT0Array.append(rowArray);
            }

            // 更新JSON对象
            rootObj["T0"] = newT0Array;
            doc.setObject(rootObj);

//            // 将修改后的矩阵写回JSON
//            QJsonValue oldT0Value = rootObj.take("T0"); // 移除并保存原始的T0值
//            rootObj["T0"] = QJsonValue::fromVariant(QVariant(newT0Array)); // 用新的数组更新T0字段
            // 重写打开文件，覆盖原有文件，达到删除文件全部内容的效果
            QFile writeFile(equipment.last()->filePath+"/robot_config.json");
            if (!writeFile.open(QFile::WriteOnly | QFile::Truncate)) {
                qDebug() << "can't open error!";
            }

            // 将修改后的内容写入文件
            QTextStream wirteStream(&writeFile);
            wirteStream.setCodec("UTF-8");        // 设置读取编码是UTF8
            wirteStream << doc.toJson();        // 写入文件
            writeFile.close();                    // 关闭文件
        }


        dlg->close();
    });
    // 点击取消按钮，取消建模(混合使用引用捕获和值捕获方式,dlg采用引用捕获会闪退)
    connect(cancelButton,&QPushButton::clicked,[=,&equipment](){
        myOccView->getContext()->Remove(equipment.last()->displinks[0],Standard_False);
        equipment.removeLast(); // 删除最后一项
        dlg->close();
    });
    // 使用 auto 关键字来声明 lambda 表达式的类型，并将其存储在一个变量中
    auto myLambda=[=,&equipment](){
        myOccView->getContext()->Remove(equipment.last()->displinks[0],Standard_False);
        Eigen::Matrix4d T0=Eigen::Matrix4d::Identity();
        T0(0,3)=doubleSpinBox1->value();
        T0(1,3)=doubleSpinBox2->value();
        T0(2,3)=doubleSpinBox3->value();
        Eigen::Vector3d rpy;
        rpy<<doubleSpinBox4->value()*M_PI/180, doubleSpinBox5->value()*M_PI/180, doubleSpinBox6->value()*M_PI/180;
        Eigen::Matrix3d Rotate=RelatedMath::rpy2tr(rpy);
        T0.block<3,3>(0,0)=Rotate;

        BRepBuilderAPI_Transform myBRepTransformation(equipment.last()->links[0],RelatedMath::eigen2occ(T0));
        equipment.last()->displinks[0]=new AIS_Shape(myBRepTransformation.Shape());
        equipment.last()->displinks[0]->SetTransparency(0.7);
        equipment.last()->displinks[0]->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
        myOccView->getContext()->Display(equipment.last()->displinks[0], Standard_True);
        myOccView->Redraw();

    };
    // 通过微调框控件控制建模的参数，此时模型为透明的，表示未确定完成建模
    void(QDoubleSpinBox:: *dspsingle)(double)=&QDoubleSpinBox::valueChanged;
    connect(doubleSpinBox1,dspsingle,myLambda);
    connect(doubleSpinBox2,dspsingle,myLambda);
    connect(doubleSpinBox3,dspsingle,myLambda);
    connect(doubleSpinBox4,dspsingle,myLambda);
    connect(doubleSpinBox5,dspsingle,myLambda);
    connect(doubleSpinBox6,dspsingle,myLambda);


}

void occQt::initTeach()
{
    teachDockWidget_Angle=new QDockWidget("Joint Angle",this);

    teachWidget* myTeachWidget1=new teachWidget(teachDockWidget_Angle,currentRobot,1);
    teachDockWidget_Angle->setFeatures(QDockWidget::DockWidgetClosable);
    teachDockWidget_Angle->setAllowedAreas(Qt::LeftDockWidgetArea);
    teachDockWidget_Angle->setMinimumWidth(460);
    teachDockWidget_Angle->setMaximumHeight(350);
    teachDockWidget_Angle->setWidget(myTeachWidget1);
    addDockWidget(Qt::LeftDockWidgetArea,teachDockWidget_Angle);
    teachDockWidget_Angle->hide();

    teachDockWidget_Pose=new QDockWidget("Pose",this);
    teachWidget* myTeachWidget2=new teachWidget(teachDockWidget_Pose,currentRobot,2);
    teachDockWidget_Pose->setFeatures(QDockWidget::DockWidgetClosable);
    teachDockWidget_Pose->setAllowedAreas(Qt::LeftDockWidgetArea);
    teachDockWidget_Pose->setMinimumWidth(460);
    teachDockWidget_Pose->setWidget(myTeachWidget2);
    //teachWidget->show();
    //qDebug()<<teachWidget->isHidden();
    addDockWidget(Qt::LeftDockWidgetArea,teachDockWidget_Pose);
    teachDockWidget_Pose->hide();
    currentRobot->getTeach(myTeachWidget1,myTeachWidget2);
    currentRobot->getCurrentPosDock(TableQWidget);
}

void occQt::updateTableMessage(void)
{

}

void occQt::saveRobot_ToolModelFile(void)
{
    // 生成下拉选择框
    QStringList items;
    bool bRet = false;
    if(!isHaveRobot){
        QMessageBox::warning(this,"注意","请先导入一个机器人");
        return;
    }
    else if(currentRobot->isHaveTool){
        items<<currentRobot->robotName<<currentRobot->tool->robotName;
    }
    else{
        items<<currentRobot->robotName;
    }
    QString item = QInputDialog::getItem(this, "选择模型", "选择导出的模型对象:", items, 0, false, &bRet, Qt::WindowFlags(), Qt::ImhHiddenText);
    if (bRet) {
        if (!item.isEmpty()) {
            QString filePath = QFileDialog::getSaveFileName(nullptr, "Save File", currentPath+"/"+item, "STEP Files (*.stp)");
            if (!filePath.isEmpty())
            {
                if (!filePath.endsWith(".stp"))
                {
                    filePath += ".stp";
                }
                QFileInfo fileInfo(filePath);
                if(item==currentRobot->robotName)
                {
                    for(int i=0;i<currentRobot->DOF;i++)
                    {
                        QString linkFilePath=fileInfo.path()+"/"+fileInfo.baseName()+"_link_"+QString::number(i)+".stp";
                        ReadModel::writeStepModel(currentRobot->links[i],linkFilePath.toStdString().c_str());
                        return;
                    }
                }
                else if(item==currentRobot->tool->robotName)
                {
                    ReadModel::writeStepModel(currentRobot->tool->links[0],filePath.toStdString().c_str());
                    return;
                }

            }
        } else {
            return;
        }
    }
    else {
        item.clear(); // Set item to empty string if user cancels
        return;
    }
}

void occQt::saveEquipment_Others(void)
{
    // 生成下拉选择框
    QStringList items;
    bool bRet = false;
    if(currentExistModel.size()==0){
        QMessageBox::warning(this,"注意","没有可导出的模型！");
        return;
    }
    else
    {
        for(int i=0;i<currentExistModel.size();i++)
        {
            items<<currentExistModel[i].Id;
        }
    }
    QString item = QInputDialog::getItem(this, "选择模型", "选择导出的模型对象:", items, 0, false, &bRet, Qt::WindowFlags(), Qt::ImhHiddenText);
    if (bRet) {
        if (!item.isEmpty()) {
            QString filePath = QFileDialog::getSaveFileName(nullptr, "Save File", currentPath+"/"+item, "STEP Files (*.stp)");
            if (!filePath.isEmpty())
            {
                if (!filePath.endsWith(".stp"))
                {
                    filePath += ".stp";
                }

                for(int i=0;i<currentExistModel.size();i++)
                {
                    if(currentExistModel[i].Id==item)
                    {
                        ReadModel::writeStepModel(currentExistModel[i].shape->Shape(),filePath.toStdString().c_str());
                        return;
                    }
                }

            }
        } else {
            return;
        }
    }
    else {
        item.clear(); // Set item to empty string if user cancels
        return;
    }
}

void occQt::exportModel()
{
    QString filePath=QFileDialog::getOpenFileName(this,"打开文件",currentPath,"*.stp *.step *.stl;;*.stp *.step;;*.stl");
    TopoDS_Shape aShape;
    if (!filePath.isEmpty()) {

        qDebug() << "Selected file path: " << filePath;
        if(filePath.endsWith(".stp")||filePath.endsWith(".step")||filePath.endsWith(".STEP"))
        {
            aShape=ReadModel::readStepModel(filePath.toStdString().c_str());
        }
        else if(filePath.endsWith(".stl")||filePath.endsWith(".STL"))
        {
            aShape=ReadModel::readStlModel(filePath.toStdString().c_str());
        }
        else
        {
            return;
        }

    } else {
        qDebug() << "No file selected.";
        return;
    }

//    qDebug()<<QFileInfo(filePath).baseName();
//    Handle(AIS_Shape) aisShape = new AIS_Shape(aShape);
    newModel model;
    model.Id=QFileInfo(filePath).baseName();
    model.shape= new AIS_Shape(aShape);
    model.shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
    if(filePath.endsWith("桌子.stp"))
    {
        model.shape->SetColor(Quantity_Color(0.75,0.53,0.22,Quantity_TOC_RGB));
    }
    currentExistModel.append(model);
    createTreeNode();
    myOccView->getContext()->Display(model.shape, Standard_True);
}

void occQt::initTreeDockWidget()
{
    treeDockWidget=new QDockWidget("结构图",this);
    treeDockWidget->setFeatures(QDockWidget::DockWidgetClosable);
    treeDockWidget->setAllowedAreas(Qt::LeftDockWidgetArea);
    treeDockWidget->setMinimumWidth(350);
    myTreeWidget=new QTreeWidget(treeDockWidget);
    connect(myTreeWidget,&QTreeWidget::itemClicked,this,&occQt::onTreeWidgetItemClicked);
    myTreeWidget->setColumnCount(1); //设置列数
    myTreeWidget->setHeaderHidden(true);

//    QTreeWidgetItem *item1=new QTreeWidgetItem(myTreeWidget,QStringList(QString("机器人")));
//    item1->setIcon(0,QIcon(":/Resources/tree机械臂.png"));
//    QTreeWidgetItem *item1_1 = new QTreeWidgetItem(item1,QStringList(QString("关节"))); //子节点1
//    item1_1->setIcon(0,QIcon(":/Resources/tree关节.png"));
//    item1->addChild(item1_1); //添加子节点
    myTreeWidget->expandAll();  //节点全部展开
    treeDockWidget->setWidget(myTreeWidget);
    addDockWidget(Qt::LeftDockWidgetArea,treeDockWidget);
    treeDockWidget->hide();
}

void occQt::openTreeWidget(void)
{
    if(treeDockWidget->isHidden()){
        treeDockWidget->show();
    }
    else {
        treeDockWidget->hide();
    }
}

void occQt::createTreeNode(robot* tempRobot)
{
    if(tempRobot==nullptr)  //障碍物
    {
        QTreeWidgetItem *temp=new QTreeWidgetItem(myTreeWidget,QStringList(currentExistModel.last().Id));
        temp->setIcon(0,QIcon(":/Resources/box.png"));
        return;
    }

    if(tempRobot->modelKind=="robot")
    {
        tempRobot->treeItem=new QTreeWidgetItem(myTreeWidget,QStringList(tempRobot->robotName));
        tempRobot->treeItem->setIcon(0,QIcon(":/Resources/tree机械臂.png"));
        for(int i=0;i<=tempRobot->DOF;i++)
        {
            QTreeWidgetItem *temp=new QTreeWidgetItem(tempRobot->treeItem,QStringList("link"+QString::number(i)));
            temp->setIcon(0,QIcon(":/Resources/tree关节.png"));
            tempRobot->treeItem->addChild(temp);
        }
        myTreeWidget->expandAll();
    }
    else if(tempRobot->modelKind=="endtool")
    {
        tempRobot->treeItem=new QTreeWidgetItem(currentRobot->treeItem,QStringList(tempRobot->robotName));
        tempRobot->treeItem->setIcon(0,QIcon(":/Resources/tree末端执行器.png"));
        currentRobot->treeItem->addChild(tempRobot->treeItem);
        myTreeWidget->expandAll();
    }
    else if(tempRobot->modelKind=="equipment")
    {
        tempRobot->treeItem=new QTreeWidgetItem(myTreeWidget,QStringList(tempRobot->robotName));
        tempRobot->treeItem->setIcon(0,QIcon(":/Resources/tree工件.png"));
        myTreeWidget->expandAll();
    }
}

void occQt::onTreeWidgetItemClicked(QTreeWidgetItem *clickedItem, int column)
{
    // 获取被点击的项的文本
    QString itemText = clickedItem->text(column);
    if(clickedItem->parent()==NULL)  //robot/equipment/model
    {
//        qDebug()<<"NO" ;
        if(isHaveRobot)
        {
            if(currentRobot->robotName==itemText)
            {
//                myOccView->getContext()->EraseSelected(Standard_False);
                for(int i=0;i<=currentRobot->DOF;i++)
                {
//                    myOccView->getContext()->AddSelect(currentRobot->displinks[i]->GlobalSelOwner());
                    myOccView->getContext()->SetSelected(currentRobot->displinks[i]->GlobalSelOwner(),Standard_True);
                }
                myOccView->getContext()->UpdateCurrentViewer();
                return;
            }

        }
        if(currentRobot->equipment.size())
        {
            for(int i=0;i<currentRobot->equipment.size();i++)
            {
                if(currentRobot->equipment[i]->robotName==itemText)
                {
                    myOccView->getContext()->SetSelected(currentRobot->equipment[i]->displinks[0]->GlobalSelOwner(),Standard_True);
                    return;
                }
            }
        }
        for(int i=0;i<currentExistModel.size();i++)
        {
            if(currentExistModel[i].Id==itemText)
            {
                myOccView->getContext()->SetSelected(currentExistModel[i].shape->GlobalSelOwner(),Standard_True);
                return;
            }
        }

    }
    else                             //links/endtool
    {
        //myOccView->getContext()->EraseSelected();  //清除所有选择
        if(itemText.startsWith("link"))
        {
            myOccView->getContext()->SetSelected(currentRobot->displinks[itemText.right(1).toInt()]->GlobalSelOwner(),Standard_True);
//            myOccView->getContext()->UpdateCurrentViewer();
        }
        else
        {
            myOccView->getContext()->SetSelected(currentRobot->tool->displinks[0]->GlobalSelOwner(),Standard_True);
        }

    }
}

void occQt::setPathPoint()
{
    if(!isHaveRobot){
        QMessageBox::warning(this,"注意","请先导入一个机器人");
        return;
    }
    pathPoint newPathPoint;
    Eigen::Matrix4d TCP=RelatedMath::occ2eigen(currentRobot->TCP);
    newPathPoint.position.setX(TCP(0,3));
    newPathPoint.position.setY(TCP(1,3));
    newPathPoint.position.setZ(TCP(2,3));
    gp_Pnt thePnt(TCP(0,3),TCP(1,3),TCP(2,3));
    Handle(Geom_CartesianPoint) myGeomPoint=new Geom_CartesianPoint(thePnt);
    Handle(AIS_Point) myAISPoint=new AIS_Point(myGeomPoint);
    // 设置点的颜色为红色Aspect_TOM_BALL
    // 创建一个红色的颜色对象
    Quantity_Color blueColor(1.0,1.0,0.0,Quantity_TOC_RGB); // RGB值和透明度
    // 创建一个Graphic3d_AspectMarker3d对象，表示红色的小球标记
    Handle(Prs3d_PointAspect) myMarker = new Prs3d_PointAspect(Aspect_TypeOfMarker::Aspect_TOM_BALL,blueColor,3);
    // 设置点的标记样式
    myAISPoint->Attributes()->SetPointAspect(myMarker);
    myOccView->getContext()->Display(myAISPoint,Standard_True);
    newPathPoint.aisPoint=myAISPoint;
    newPathPoint.Q=currentRobot->currentQ;
    pathPoints.append(newPathPoint);
    currentRobot->setPathPoints(pathPoints);
}

void occQt::openPathPlanning()
{
    if(pathPoints.size()==0&&currentRobot->myweldSeam.size()!=0) // 没有设置安全点
    {
        QMessageBox::warning(this,"注意","需要设置一个安全点（起始点）");
        return;
    }
    else if(pathPoints.size()==1&&currentRobot->myweldSeam.size()!=0)// 设置了安全点和存在焊缝信息，利用焊缝信息进行规划
    {
        for(int i=0;i<currentRobot->myweldSeam.size();i++)  //将焊缝点加入pathPoints中
        {
            pathPoint newPathPoint1,newPathPoint2;
            newPathPoint1.position=currentRobot->myweldSeam[i].globalStartPointPos;
            newPathPoint2.position=currentRobot->myweldSeam[i].globalEndPointPos;
            pathPoints.append(newPathPoint1);
            pathPoints.append(newPathPoint2);
        }
        pathPoints.append(pathPoints[0]); //添加安全点
        currentRobot->setPathPoints(pathPoints);
    }
    else if(pathPoints.size()<2&&currentRobot->myweldSeam.size()==0) // 路径规划点少于两个点
    {
        QMessageBox::warning(this,"注意","至少选择两个路径点进行路径规划或者设置焊缝信息");
        return;
    }
    PathPlanning *myPathPlanning=new PathPlanning(this,currentRobot,this);
//    myPathPlanning->show();

//    myPathPlanning.RRT();
}

void occQt::openTransmitPoint()
{
    TCPServer* myTCPServer=new TCPServer(this,currentRobot);
    myTCPServer->show();
}

void occQt::test()
{

    for(int i=0;i<currentRobot->myweldSeam.size();i++)
    {
        qDebug()<<"startpoint"<<currentRobot->myweldSeam[i].startPointStepIndex;
        qDebug()<<"endpoint"<<currentRobot->myweldSeam[i].endPointStepIndex;
    }


//    myOccView->getContext()->RemoveAll(Standard_True);
//    int num=6;
//    QVector<Standard_Real> theta={0,-M_PI/2,0,0,0,0};
//    QVector<Standard_Real> d={0.380,0,0,0.345,0,0.087};
//    QVector<Standard_Real> a={0.030,0.340,0.035,0,0,0};
//    QVector<Standard_Real> alpha={-M_PI/2,0,-M_PI/2,M_PI/2,-M_PI/2,0};
//    gp_Trsf T;
//    T.SetValues(1,0,0,0,
//                 0,1,0,0,
//                 0,0,1,0);
//    QVector<TopoDS_Shape> links;                //关节模型向量
//    QVector<AIS_Shape*> displinks;              //显示的关节交互对象
//    QString filepath="C:/Users/29741/Desktop/XB7(XBC3)_Models/珞石XB7/stl/";
//    for(int i=0;i<=num;i++){
//        QString linkPath=filepath+"link0"+QString::number(i)+".STL";
//        qDebug()<<linkPath;
//        links.append(ReadModel::readStlModel(linkPath.toStdString().c_str()));
//        AIS_Shape* myais_shape=new AIS_Shape(ReadModel::readStlModel(linkPath.toStdString().c_str()));
//        displinks.append(myais_shape);
//    }
//    myOccView->getContext()->Display(displinks[0],Standard_False);
//    for(int i=0;i<num;i++)
//    {
//        T=T*rotz(theta[i])*transl(gp_Vec(0,0,d[i]))*transl(gp_Vec(a[i],0,0))*rotx(alpha[i]);
// //        T=T*rotx(alpha[i])*transl(gp_Vec(a[i],0,0))*rotz(theta[i])*transl(gp_Vec(0,0,d[i]));
//        BRepBuilderAPI_Transform myBRepTransformation(links[i+1],T);
//        //links[i+1]=myBRepTransformation.Shape();
// //         Handle(AIS_Shape) myStl=new AIS_Shape(myBRepTransformation.Shape());
//        displinks[i+1]=new AIS_Shape(myBRepTransformation.Shape());
//        myOccView->getContext()->Display(displinks[i+1],Standard_False);
//    }




//    TopoDS_Shape aShape = ReadModel::readStepModel("D:\\tmp\\occQt-master\\Robot\\工件&障碍物\\occ2step\\001.stp");
//    Handle(AIS_Shape) myAISSphere = new AIS_Shape(aShape);
//    myOccView->getContext()->Display(myAISSphere, Standard_False);
//    //myAISSphere->SetColor(Quantity_NOC_CYAN);//设置模型颜色


//    //设置边界线条
//    myOccView->getContext()->DefaultDrawer()->SetFaceBoundaryDraw(true);
//    myOccView->getContext()->DefaultDrawer()->SetFaceBoundaryAspect(
//                new Prs3d_LineAspect(Quantity_NOC_CYAN, Aspect_TOL_SOLID, 1.0));
//    myOccView->getContext()->DefaultDrawer()->SetIsoOnTriangulation(true);    //（显示线框）

//    TopoDS_Shape aShape=ReadModel::readStlModel("D:\\tmp\\occQt-master\\Robot\\工件&障碍物\\源文件\\01.stl");
//    Handle(AIS_Shape) myAISSphere = new AIS_Shape(aShape);
//    myOccView->getContext()->Display(myAISSphere, Standard_False);
//    ReadModel::writeStepModel(aShape,"D:\\tmp\\occQt-master\\Robot\\工件&障碍物\\occ2step\\001.stp");

//    // 遍历当前对象列表并打印每个对象
//    std::cout << "Current objects: " << std::endl;
//    myOccView->getContext()->InitCurrent();
//    while (myOccView->getContext()->MoreCurrent()) {
//        Handle(AIS_InteractiveObject) currentObj = myOccView->getContext()->Current();
//        // 在这里执行适当的操作，比如打印对象的标识符
//        std::cout<<"1";
//        //std::cout << "- Object ID: " << myOccView->getContext()->get<< std::endl;
//        myOccView->getContext()->NextCurrent();
//    }

//    // 清除当前对象列表，并更新视图
//    myOccView->getContext()->ClearCurrents(true);



//    gp_Pnt P(1,1,1);
//    TCollection_ExtendedString tostr;
//    Standard_CString str= "OpenCasCade 你好啊";
//    Resource_Unicode::ConvertGBToUnicode(str,tostr);
//    Handle(AIS_TextLabel) aLabel = new AIS_TextLabel();
//    aLabel -> SetText(tostr);
//    aLabel -> SetColor(Quantity_NOC_RED);
//    aLabel -> SetFont("SimHei");//一定要设置合适的字体，不然不能实现功能
//    aLabel ->SetPosition(P);
//    myOccView->getContext()->Display(aLabel,Standard_False);

    //myOccView->addPosText(gp_Pnt(0,0,0));
    //qDebug()<<currentRobot->currentQ[0];


    // 创建OpenCASCADE线段
//    gce_MakeLin line(gp_Pnt(0,0,0),gp_Pnt(1,1,1));
//    Handle(Geom_TrimmedCurve) segmentCurve = GC_MakeSegment(gp_Pnt(0,0,0),gp_Pnt(0,0,0));
//    BRepBuilderAPI_MakeEdge edge(segmentCurve);
//    Handle(AIS_Shape) aisshape=new AIS_Shape(edge);
//    myOccView->getContext()->Display(aisshape,Standard_False);




//    QVector<Standard_Real> q;
//    if(flag)
//    {
//        q={10,20,30,10,20,30};
//        flag=false;
//    }
//    else
//    {
//        q={0,0,0,0,0,0};
//        flag=true;
//    }

//    for(int i=0;i<6;i++)
//    {
//        q[i]=q[i]/180*M_PI;
//    }
//    currentRobot->MoveJ(q);



//  Eigen::Matrix<double,8,6> q_arr = currentRobot->inverkinematic();
//    std::cout<<q_arr;
//    std::cout<<RelatedMath::rad2deg(q_arr);

//    Eigen::Matrix4d a,b;
//    a<< -0.8627, 0.4368,-0.2547 , 0.4080,
//        0.3178 , 0.8602, 0.3988 , 0.1106,
//        0.3933 , 0.2631,-0.8810 , 0.0674,
//                   0   ,         0   ,         0      ,      1;
//    currentRobot->MoveL(a);

//    b<<-0.640384, -7.59851e-17  ,   0.768068 ,     0.60376,
//       3.76185e-17 ,     1.00001 , 1.30296e-16  ,2.63772e-17,
//         -0.768068 , 1.12332e-16  ,  -0.640384  ,     0.5982,
//                 0    ,        0    ,        0     ,       1;
//    if(flag)
//    {
//        currentRobot->MoveL(a);
//        flag=false;
//    }
//    else
//    {
//        currentRobot->MoveL(b);
//        flag=true;
//    }
//    for(int i=0;i<=currentRobot->DOF;i++)
//    {
//        myOccView->getContext()->Remove(currentRobot->displinks[i],Standard_True);
//    }



//    std::cout<<RelatedMath::tr2rpy(a);
//    std::cout<<RelatedMath::tr2rpy(b);
//    Eigen::Vector3d angle1=RelatedMath::tr2rpy(a,"xyz");
//    Eigen::Vector3d angle2=RelatedMath::tr2rpy(a,"zyx");
//    Eigen::Vector3d angle3=RelatedMath::tr2rpy(a,"yxz");
//    std::cout<<a;
//    std::cout<<RelatedMath::rad2deg(angle1);
//    std::cout<<RelatedMath::rad2deg(angle2);
//    std::cout<<RelatedMath::rad2deg(angle3);
//    std::cout<<RelatedMath::rpy2tr(angle1,"xyz");


//    Eigen::MatrixXd b(2,2);
//        b << 2, 3,
//        1, 4;
//    std::cout<<a+b;
    //在 teachWidget 窗口中添加一个 4 行 3 列的表格

    //rl::mdl::Kinematic* a=

}

void occQt::collisionDetectionTest()
{
    //  准备形状：确保你的两个TopoDS_Shape对象是有效的，并且它们代表了你想要进行碰撞检测的几何体。
    //  选择布尔运算：OCCT提供了布尔运算类，如BRepAlgoAPI_Cut、BRepAlgoAPI_Intersection、BRepAlgoAPI_Union等，来进行形状之间的操作。对于碰撞检测，通常使用Intersection来查找两个形状之间的共同部分。
    //  执行布尔运算：使用适当的布尔运算类，创建一个算法对象，并设置输入形状。然后执行运算，并检查结果。
    //  检查结果：布尔运算的结果将是一个或多个TopoDS_Shape对象，它们表示运算结果。如果没有共同部分，结果可能是空的或与输入形状相同，这取决于布尔运算的类型。对于碰撞检测，如果结果不为空，则表示发生了碰撞。

    //    myOccView->getContext()->SetSelected(currentExistModel.last().shape->GlobalSelOwner(),Standard_True);
    //    // 更新视图以显示更改
    //    myOccView->getContext()->UpdateCurrentViewer();


        TopoDS_Shape shape1=ReadModel::readStepModel("D:/tmp/occQt-master/Robot/工件&障碍物/01/step/link0.STEP");
        TopoDS_Shape shape2=ReadModel::readStepModel("D:/tmp/occQt-master/Robot/工件&障碍物/05/step/link0.STEP");
        AIS_Shape *aisShap1=new AIS_Shape(shape1);
        AIS_Shape *aisShap2=new AIS_Shape(shape2);
        BRepBuilderAPI_Transform myBRepTransformation1(aisShap1->Shape(),transl(gp_Vec(0,-0.5,0)));
        BRepBuilderAPI_Transform myBRepTransformation2(aisShap2->Shape(),transl(gp_Vec(0,0,0)));
        aisShap1=new AIS_Shape(myBRepTransformation1.Shape());
        aisShap2=new AIS_Shape(myBRepTransformation2.Shape());
        myOccView->getContext()->Display(aisShap1,Standard_False);
        myOccView->getContext()->Display(aisShap2,Standard_False);
        myOccView->getContext()->SetColor(aisShap1,Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB),Standard_True);
        myOccView->getContext()->SetColor(aisShap2,Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB),Standard_True);
        myOccView->fitAll();
     //    TopoDS_Shape shape1=currentRobot->equipment[0]->displinks[0]->Shape();
     //    TopoDS_Shape shape2=currentRobot->equipment[1]->displinks[0]->Shape();
        // 初始化碰撞检测器
        TopOpeBRep_ShapeIntersector intersector;
        for(int i=0;i<200;i++)
        {
     //        myOccView->getContext()->Display(aisShap2,Standard_True);
            BRepBuilderAPI_Transform myBRepTransformation(aisShap1->Shape(),transl(gp_Vec(0,0.005,0)));
            myOccView->getContext()->Remove(aisShap1,Standard_False);
            aisShap1=new AIS_Shape(myBRepTransformation.Shape());
            myOccView->getContext()->Display(aisShap1,Standard_False);
            myOccView->getContext()->Display(aisShap2,Standard_False);
            intersector.InitIntersection(aisShap1->Shape(), aisShap2->Shape());
            if (intersector.MoreIntersection()) {
                myOccView->getContext()->SetColor(aisShap1,Quantity_NOC_RED,Standard_False);
                myOccView->getContext()->SetColor(aisShap2,Quantity_NOC_RED,Standard_False);
                std::cout << "Collision detected between shape1 and shape2" << std::endl;
            } else {
                myOccView->getContext()->SetColor(aisShap1,Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB),Standard_False);
                myOccView->getContext()->SetColor(aisShap2,Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB),Standard_False);
                std::cout << "No collision detected between shape1 and shape2" << std::endl;
            }
            myOccView->Redraw();
        }

        //    intersector.InitIntersection(shape1, shape2);
            // 判断是否存在碰撞
        //    // 遍历碰撞检测结果
        //    while (intersector.MoreIntersection()) {
        //        // 获取当前相交的两个几何形状
        //        const TopoDS_Shape& geomShape1 = intersector.CurrentGeomShape(1);
        //        const TopoDS_Shape& geomShape2 = intersector.CurrentGeomShape(2);

        //        // 打印当前相交的几何形状信息
        //        std::cout << "Intersection found between geomShape1 and geomShape2" << std::endl;

        //        // 继续查找下一个相交
        //        intersector.NextIntersection();
        //    }
}

gp_Trsf occQt::rotx(Standard_Real theta)
{
    gp_Trsf theTransFormation;
    gp_Ax1 axes(gp_Pnt(0,0,0),gp_Dir(1,0,0)); //以x为旋转轴
    theTransFormation.SetRotation(axes,theta);
    return theTransFormation;
}

gp_Trsf occQt::rotz(Standard_Real theta)
{
    gp_Trsf theTransFormation;
    gp_Ax1 axes(gp_Pnt(0,0,0),gp_Dir(0,0,1)); //以z为旋转轴
    theTransFormation.SetRotation(axes,theta);
    return theTransFormation;
}

gp_Trsf occQt::transl(gp_Vec vec)
{
    gp_Trsf theTransFormation;
    theTransFormation.SetTranslation(vec);
    return theTransFormation;
}

void occQt::on_actioninit_triggered()
{
    QVector<Standard_Real> q;
    q.append(-0.57/180*M_PI);
    q.append(-8.41/180*M_PI);
    q.append(-19.38/180*M_PI);
    q.append(-0.92/180*M_PI);
    q.append(79.40/180*M_PI);
    q.append(2.60/180*M_PI);
    currentRobot->currentQ=q;
    currentRobot->dispLinks();
}

void occQt::on_actionsimulate_triggered()
{
    Eigen::Matrix<double,4,4> tcp=currentRobot->forwardkinematic(pathPoints[0].Q);
    for(int i=0;i<currentRobot->myGOPath.size();i++)
    {
        Eigen::Matrix<double,4,4> changedTcp=tcp;
        changedTcp(0,3)=currentRobot->myGOPath[i].x();
        changedTcp(1,3)=currentRobot->myGOPath[i].y();
        changedTcp(2,3)=currentRobot->myGOPath[i].z();
        currentRobot->MoveL(changedTcp);
    }
}
