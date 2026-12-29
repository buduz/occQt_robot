#ifndef ROBOT_H
#define ROBOT_H

#include <QString>
#include <QVector>
#include <iostream>
#include <AIS_InteractiveContext.hxx>
#include <QMatrix4x4>
#include <QJsonObject>
#include <configurationreader.h>
#include <Eigen>
#include <TopoDS.hxx>
#include <StlAPI_Reader.hxx>
#include <AIS_Shape.hxx>
#include <occView.h>
#include <BRepBuilderAPI_Transform.hxx>
#include <relatedmath.h>
#include <QTableWidget>
#include <QTreeWidgetItem>
#include <QCoreApplication>
#include <AIS_Point.hxx>
#include <AIS_Line.hxx>

// 声明结构体和类
struct weldTaskInfo;
struct weldSeam;
struct pathPoint;
class teachWidget;
class robot
{

public:
    robot(const QString& filePath,OccView* occView);
    TopoDS_Shape readSingleLink(Standard_CString filePath);
    void readAllLinks(Standard_CString filePath);
    void readStep();
    void dispLinks();
    void dispTool();
    void disEquipment();
    Eigen::Matrix<double,4,4> forwardkinematic(QVector<Standard_Real> Q ,bool isTCP=true);
    Eigen::Matrix<double,8,6> inverkinematic(Eigen::Matrix4d T06temp=Eigen::Matrix<double, 4, 4>::Identity());
    void getTeach(teachWidget* teachwidget1,teachWidget* teachwidget2);
    void getCurrentPosDock(QTableWidget* TableQWidget);
    void updataTeachWidget1();
    void updataTeachWidget2();
    void updataCurrentPosDock();
    void MoveJ(QVector<Standard_Real> targetQ);
    void MoveJ(Eigen::Matrix<double,4,4> TCP_eigen);
    void MoveL(Eigen::Matrix<double,4,4> targetTCP,Standard_Boolean isPriorityComputationSequence=false);
    void setWeldSeam(weldSeam weldseam);
    void setWeldTaskInfo(weldTaskInfo weldtaskinfo);
    void setPathPoints(QVector<pathPoint> pathPoints);
    void setGOPath(QVector<QVector3D> myGOPath);


    QString filePath;
    QString robotName;
    QString modelKind;
    QString modelFileType;
    QVector<Standard_Real> theta;
    QVector<Standard_Real> d;
    QVector<Standard_Real> a;
    QVector<Standard_Real> alpha;
    QVector<Standard_Real> currentQ;            //当前关节角(弧度制)
    Standard_Real DOF;                          //机器人自由度
    QString kind;                               //机器人类型
    QVector<QVector<Standard_Real>> maxangle;   //关节运动范围
    QVector<Standard_Real> velmax;              //关节运动速度
    QVector<Standard_Real> accelmax;
    Standard_Real linear_velmax;
    gp_Trsf T0;                                 //大地坐标系
    gp_Trsf T06;                                //法兰盘中心坐标系
    QVector<TopoDS_Shape> links;                //关节模型向量
    QVector<AIS_Shape*> displinks;              //显示的关节交互对象
    robot* tool;                                //末端执行器
    Standard_Boolean isHaveTool=Standard_False; //是否有末端执行器
    gp_Trsf TCP;                                //末端执行器坐标
    Eigen::Vector3d rpy;                        //rpy角
    QVector<robot*> equipment;                  //工件
    Standard_Boolean isHaveEquipment;           //是否有工件
    QVector<weldSeam> myweldSeam;               //所有的焊缝信息
    QVector<weldTaskInfo> myweldTaskInfo;       //焊接任务信息
    QVector<pathPoint> myPathPoints;            //所有的路径信息
    QVector<QVector3D> myGOPath;                //优化后的路径信息
    Standard_Boolean isTheFirstDraw=Standard_True;      //是否是第一次绘制
    Standard_Boolean isHaveDrawBase=Standard_False;     //是否已经绘制过link0
    QTreeWidgetItem *treeItem;
    OccView* myoccView;                         //绘图窗口
    teachWidget* teachwidget1,*teachwidget2;    //示教窗口（两部分组成：正运动学+逆运动学）
    QTableWidget* TableQWidget;



private:
    //仿射变换的函数
    gp_Trsf rotx(Standard_Real theta);
    gp_Trsf rotz(Standard_Real theta);
    gp_Trsf transl(gp_Vec vec);
    Eigen::Matrix3d calT36(Eigen::Matrix<double,1,3> q1_3);
    Eigen::Vector4d slerp(const Eigen::Vector4d& qi, const Eigen::Vector4d& qn, double t, double eps);




};

#endif // ROBOT_H
