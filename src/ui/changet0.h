#ifndef CHANGET0_H
#define CHANGET0_H

#include <QWidget>
#include <robot.h>

namespace Ui {
class changeT0;
}

class changeT0 : public QWidget
{
    Q_OBJECT

public:
    explicit changeT0(QWidget *parent = nullptr,robot *currentRobot=nullptr);
    ~changeT0();
    double getX();
    double getY();
    double getZ();

private:
    Ui::changeT0 *ui;
};

#endif // CHANGET0_H
