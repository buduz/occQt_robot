#ifndef CHANGENUM_H
#define CHANGENUM_H
#pragma execution_character_set("utf-8")
#include <QWidget>
#include <QDoubleSpinBox>
#include <QSlider>

#include <robot.h>

namespace Ui {
class ChangeNum;
}

class ChangeNum : public QWidget
{
    Q_OBJECT

public:
    explicit ChangeNum(QWidget *parent = nullptr,robot *currentRobot = nullptr,QString suffix="°",int jointIndex=1,int translFlag=1);
    ~ChangeNum();


    void setNum(Standard_Real num);
    double getNum();
    double getRad();
    void con();
    void discon();

    QMetaObject::Connection connection1,connection2;
    robot *currentRobot;
    int jointIndex;
    int translFlag;


private:
    Ui::ChangeNum *ui;
};

#endif // CHANGENUM_H
