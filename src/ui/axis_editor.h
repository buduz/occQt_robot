#pragma once

#include <QWidget>

class RobotModel;
namespace Ui
{
class AxisEditor;
}

class AxisEditor : public QWidget
{
public:
    enum class Mode
    {
        Joint,
        Translation,
        Rotation
    };
    AxisEditor(QWidget *parent, RobotModel &arm, Mode mode, int axis);
    ~AxisEditor() override;
    void setValue(double value);

private:
    void applyValue(double value);

    Ui::AxisEditor *ui;
    RobotModel &arm;
    Mode mode;
    int axis;
};
