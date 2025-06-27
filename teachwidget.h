#ifndef TEACHWIDGET_H
#define TEACHWIDGET_H

#include <QWidget>
#include <robot.h>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <changenum.h>
#include <changet0.h>
class teachWidget : public QWidget
{
    Q_OBJECT
public:
    explicit teachWidget(QWidget *parent = nullptr,robot* currentRobot = nullptr,int flag = 1);

    ChangeNum *q1,*q2,*q3,*q4,*q5,*q6;
signals:

};

#endif // TEACHWIDGET_H
