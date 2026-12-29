#pragma once

#include <QWidget>
#include <array>

class AxisEditor;
class RobotModel;

class TeachPanel : public QWidget
{
    Q_OBJECT
public:
    enum class Panel
    {
        Joints,
        Pose
    };
    TeachPanel(QWidget *parent, RobotModel &arm, Panel panel);
    void setValue(int index, double value);

signals:
    void baseMoved();

private:
    std::array<AxisEditor *, 6> editors;
};
