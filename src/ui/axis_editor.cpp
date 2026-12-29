#include "axis_editor.h"
#include "robot_model.h"
#include "ui_axis_editor.h"

#include <QSignalBlocker>
#include <QtMath>

AxisEditor::AxisEditor(QWidget *parent, RobotModel &arm, Mode mode, int axis)
    : QWidget(parent), ui(new Ui::AxisEditor), arm(arm), mode(mode), axis(axis)
{
    ui->setupUi(this);
    const bool translation = mode == Mode::Translation;
    const double limit = translation ? 1000 : 180;
    const bool joint = mode == Mode::Joint;
    auto *box = ui->doubleSpinBox;
    box->setSuffix(translation ? "mm" : "°");
    box->setRange(joint ? arm.jointLimits[axis][0] : -limit,
                  joint ? arm.jointLimits[axis][1] : limit);
    ui->horizontalSlider->setRange(qRound(box->minimum()), qRound(box->maximum()));
    connect(ui->horizontalSlider, &QSlider::valueChanged, box, &QDoubleSpinBox::setValue);
    connect(box, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            &AxisEditor::applyValue);
}

AxisEditor::~AxisEditor()
{
    delete ui;
}

// A redraw must not trigger another inverse solve or round a fractional spin-box edit.
void AxisEditor::setValue(double value)
{
    const QSignalBlocker spinBlock(ui->doubleSpinBox);
    const QSignalBlocker sliderBlock(ui->horizontalSlider);
    ui->doubleSpinBox->setValue(value);
    ui->horizontalSlider->setValue(qRound(value));
}

void AxisEditor::applyValue(double value)
{
    setValue(value);
    if (mode == Mode::Joint)
    {
        arm.currentQ[axis] = qDegreesToRadians(value);
    }
    else
    {
        Eigen::Matrix4d tcp = Transforms::toMatrix(arm.tcpPose);
        if (mode == Mode::Translation)
        {
            tcp(axis, 3) = value / 1000;
        }
        else
        {
            auto angles = arm.rpy;
            angles[axis] = qDegreesToRadians(value);
            tcp.topLeftCorner<3, 3>() = Transforms::fromRpy(angles);
        }
        QVector<double> joints;
        if (!arm.solveTarget(tcp, joints))
        {
            setValue(mode == Mode::Translation ? arm.tcpPose.Value(axis + 1, 4) * 1000
                                               : qRadiansToDegrees(arm.rpy[axis]));
            return;
        }
        arm.currentQ = joints;
    }
    arm.displayLinks();
}
