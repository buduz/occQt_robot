#ifndef PATHPLANNING_H
#define PATHPLANNING_H

#include <QObject>
#include <QWidget>

#include "robot.h"
#include "occView.h"
#include "occQt.h"

struct T                // 构建树
{
    QVector<double> x;
    QVector<double> y;
    QVector<double> z;
    QVector<int> pre;
    QVector<QVector<Standard_Real>> Q;
};

struct AisLines
{
    Quantity_Color color;
    Handle(AIS_Line) aisLines;
};

struct AisPoints
{
    Quantity_Color color;
    Handle(AIS_Point) aisPoints;
};

class PathPlanning : public QWidget
{
    Q_OBJECT
public:
    explicit PathPlanning(QWidget *parent = nullptr,robot* currentRobot=nullptr,occQt* myOccQt=nullptr);

    bool isSingleModelCollision(AIS_Shape *aisShap1,AIS_Shape *aisShap2);

    QVector<AisLines> myAisLines;
    QVector<AisPoints> myAisPoints;

    //! 返回交互线
    QVector<AisLines> returnAisLine();
    //! 返回交互点
    QVector<AisPoints> returnAisPoint();

private:
    //! 仿射变换的函数
    gp_Trsf rotx(Standard_Real theta);
    gp_Trsf rotz(Standard_Real theta);
    gp_Trsf transl(gp_Vec vec);
    QVector<QVector3D> reverseVector(QVector<QVector3D> vector);

    //! RRT算法接口
    void RRT(int iterMax,double step,double Thr,double Probability);
    void RRT_test(int iterMax,double step,double Thr,double Probability);
    void RRTWidget();
    void removePointsAndLines();
    //! RRT算法点位采样
    QVector3D samplePoint(QVector3D goalPoint,QVector3D axisStart,QVector3D axisLWH);
    //! 寻找树中距离采样点最近的点
    std::pair<QVector3D,int> findNearPoint(QVector3D randCoor,T myT);
    //! 依照步长扩展随机点
    QVector3D expandPoint(QVector3D nearCoor,QVector3D randCoor,double step);
    //! 判断扩展点是否发生碰撞（结合机器人本体进行碰撞检测）
    bool isCollision(QVector3D newCoor,Eigen::Matrix<double,4,4> TCP,int preIndex,T& myT);
    //! 根据QVector3D绘制一个点
    Handle(AIS_Point) drawAPoint(QVector3D point,Quantity_Color color);
    //! 根据两个QVector3D绘制一条线
    void drawALine(QVector3D startPoint,QVector3D endPoint,Quantity_Color color);
    //! 计算路径长度
    double calWholeLength(QVector<QVector3D> path);
    //! 根据贪心思想优化路径
    QVector<QVector3D> GreedyOptimize(QVector<QVector3D> path,QVector<QVector<Standard_Real>> tempPathQ);
    //! 路径优化中的碰撞检测
    bool isCollision(QVector3D newCoor,Eigen::Matrix<double,4,4> TCP,QVector<Standard_Real> newQ);
    //! 路径优化中的扩展点集
    QVector<QVector3D> expandPoints(QVector3D startCoor,QVector3D goalCoor);

    void setParameters();
    robot* currentRobot;
    OccView* myOccView;
    occQt* myOccQt;
    QVector<AIS_Shape*> displinks;
    AIS_Shape* tooldisplink;
//    QVector<Handle(AIS_Line)> myAisLines;
//    QVector<Handle(AIS_Point)> myAisPoints;


    //! widget元素

    int iterMax;
    double step;
    double Thr;
    double Probability;
    QLineEdit *iterLine;
    QLineEdit *timeLine;
    QLineEdit *lengthLine;
    QLineEdit *lengthLine2;
    QLineEdit *lengthPN;
    QLineEdit *lengthPN2;

    QVector<QVector3D> myPath;     //返回的路径
    QVector<QVector3D> myGOPath;   //返回优化后的路径
    QVector<QVector3D> tempPath;   //每一段路径（相邻两点间规划的路径）
    QVector<QVector3D> tempGOPath; //每一段优化的路径
    QVector<QVector<Standard_Real>> tempPathQReverse;
    QVector<QVector<Standard_Real>> tempPathQ; //每一段路径（相邻两点间规划的路径）对应的正解

signals:

};

#endif // PATHPLANNING_H
