#pragma once

#include <QWidget>
#include <array>

class ChangeNum;
class robot;

class teachWidget : public QWidget
{
    Q_OBJECT
public:
    enum class Panel { Joints, Pose };
    teachWidget(QWidget *parent, robot &arm, Panel panel);
    void setValue(int index, double value);

signals:
    void baseMoved();

private:
    std::array<ChangeNum*,6> editors;
};
