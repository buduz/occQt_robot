#pragma once

#include <QWidget>

class robot;
namespace Ui { class ChangeNum; }

class ChangeNum : public QWidget
{
public:
    enum class Mode { Joint, Translation, Rotation };
    ChangeNum(QWidget *parent, robot &arm, Mode mode, int axis);
    ~ChangeNum() override;
    void setNum(double value);

private:
    void applyValue(double value);

    Ui::ChangeNum *ui;
    robot &arm;
    Mode mode;
    int axis;
};
