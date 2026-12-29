#pragma once

#include <AIS_Line.hxx>
#include <AIS_Point.hxx>
#include <QString>
#include <QVector3D>
#include <QVector>

struct WeldSeam
{
    QString fromWhichEquipment;    // 焊缝是哪个工件上的
    int weldSeamIndex = 0;         // 焊缝是该工件的第几条焊缝
    QVector3D startPointPos;       // 起点坐标(相对于工件的位置)
    QVector3D endPointPos;         // 终点坐标
    QVector3D globalStartPointPos; // 起点坐标(相对于基坐标系)
    QVector3D globalEndPointPos;   // 起点坐标(相对于基坐标系)
    int startPointIndex = 0;       // 起点在工件上的序号
    int endPointIndex = 0;         // 终点在工件上的序号
    int startPointStepIndex = 0;   // 起点在工件STEP中性文件数据段中的实体标识符
    int endPointStepIndex = 0;     // 终点在工件STEP中性文件数据段中的实体标识符
    QString jointType;             // 接头类型
    Handle(AIS_Point) aisStartPoint; // 起点交互式对象(均为绝对位置)
    Handle(AIS_Point) aisEndPoint;   // 终点交互式对象
    Handle(AIS_Line) aisLine;        // 线段交互式对象
};
struct WeldTaskInfo
{
    QString author;              // 创建者
    QString time;                // 创建时间
    QString id;                  // 标识符
    QString current;             // 焊接电流
    QString voltage;             // 电弧电压
    QString weldSpeed;           // 焊接速度
    QString workpieceM;          // 工件材料
    QString electrodeM;          // 焊条材料
    QVector<WeldSeam> weldSeams; // 焊缝信息
};
struct PathPoint
{
    Handle(AIS_Point) aisPoint;
    QVector3D position;
    QVector<Standard_Real> joints;
};
