#ifndef WELDINFORMATION_H
#define WELDINFORMATION_H
#include <QWidget>
#include <QMainWindow>
#include "robot.h"
#include "occView.h"
#include <AIS_Point.hxx>
#include "ptextract.h"
#include <AIS_Line.hxx>
#include <QCloseEvent>
struct weldSeam{
    QString fromWhichEquipment;          // 焊缝是哪个工件上的
    int weldSeamIndex;                   // 焊缝是该工件的第几条焊缝
    QVector3D startPointPos;             // 起点坐标(相对于工件的位置)
    QVector3D endPointPos;               // 终点坐标
    QVector3D globalStartPointPos;       // 起点坐标(相对于基坐标系)
    QVector3D globalEndPointPos;         // 起点坐标(相对于基坐标系)
    int startPointIndex;                 // 起点在工件上的序号
    int endPointIndex;                   // 终点在工件上的序号
    int startPointStepIndex;             // 起点在工件STEP中性文件数据段中的实体标识符
    int endPointStepIndex;               // 终点在工件STEP中性文件数据段中的实体标识符
    QString jointType;                       // 接头类型
    Handle(AIS_Point) aisStartPoint;     // 起点交互式对象(均为绝对位置)
    Handle(AIS_Point) aisEndPoint;       // 终点交互式对象
    Handle(AIS_Line) aisLine;            // 线段交互式对象
};
struct weldTaskInfo{
    QString author;                     // 创建者
    QString time;                       // 创建时间
    QString id;                         // 标识符
    QString current;                    // 焊接电流
    QString voltage;                    // 电弧电压
    QString weldSpeed;                  // 焊接速度
    QString workpieceM;                 // 工件材料
    QString electrodeM;                 // 焊条材料
    QVector<weldSeam> myWeldSeam;       // 焊缝信息
};
namespace Ui {
class WeldInformation;
}
class WeldInformation : public QMainWindow
{
    Q_OBJECT
public:
    explicit WeldInformation(QWidget *parent = nullptr,robot* currentRobot = nullptr,OccView* occView=nullptr);
    ~WeldInformation();
protected:
    void closeEvent(QCloseEvent *event);
private:
    void init();
    void createAndDisplayPoint(const gp_Pnt& thePnt,const int equipmentIndex);
    void hiddenPoint();
    void creatWeldSeam();
    void comboxTextChanged(const QString& text);
    void onUpdateTime();
    void writeWeldInfo();
    void readWeldInfo();
    void deleteWeldInfo();
    void test(); //测试函数
    Ui::WeldInformation *ui;
    robot* currentRobot;
    OccView* myOccView;
    QMap<int,Handle(AIS_Point)> pointIdMap;
    QMap<QString,PTExtract*> ptextractMap;
    QMap<QString,QMap<int,Handle(AIS_Point)>> allPointMap;
    QVector<weldSeam> allWeldSeam;  //所有的焊缝信息
    Handle(AIS_Line) tempLine;
    QMetaObject::Connection connection;
    int currentPointId = 0;         //用于分配新的点ID
    int currentSelectPoint=0;       //用于与ui界面点信息交互
    int startPointIndex;            //选点的起点序号
    int endPointIndex;              //选点的终点序号
    int selectObjNum;               //框选的对象个数
    QTimer *mytimer;
};
#endif // WELDINFORMATION_H
