#include "changenum.h"
#include "robot.h"
#include "ui_changenum.h"

#include <QSignalBlocker>
#include <QtMath>

ChangeNum::ChangeNum(QWidget *parent, robot &arm, Mode mode, int axis)
    : QWidget(parent), ui(new Ui::ChangeNum), arm(arm), mode(mode), axis(axis)
{
    ui->setupUi(this);
    const bool translation = mode == Mode::Translation;
    const double limit = translation ? 1000 : 180;
    const bool joint = mode == Mode::Joint;
    auto *box = ui->doubleSpinBox;
    box->setSuffix(translation ? "mm" : "°");
    box->setRange(joint ? arm.maxangle[axis][0] : -limit, joint ? arm.maxangle[axis][1] : limit);
    ui->horizontalSlider->setRange(qRound(box->minimum()), qRound(box->maximum()));
    connect(ui->horizontalSlider, &QSlider::valueChanged, box, &QDoubleSpinBox::setValue);
    connect(box, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &ChangeNum::applyValue);
}

ChangeNum::~ChangeNum()
{
    delete ui;
}

// A redraw must not trigger another inverse solve or round a fractional spin-box edit.
void ChangeNum::setNum(double value)
{
    const QSignalBlocker spinBlock(ui->doubleSpinBox);
    const QSignalBlocker sliderBlock(ui->horizontalSlider);
    ui->doubleSpinBox->setValue(value);
    ui->horizontalSlider->setValue(qRound(value));
}

void ChangeNum::applyValue(double value)
{
    setNum(value);
    if (mode == Mode::Joint) {
        arm.currentQ[axis] = qDegreesToRadians(value);
    } else {
        Eigen::Matrix4d tcp = RelatedMath::occ2eigen(arm.TCP);
        if (mode == Mode::Translation) {
            tcp(axis,3) = value/1000;
        } else {
            auto angles = arm.rpy;
            angles[axis] = qDegreesToRadians(value);
            tcp.topLeftCorner<3,3>() = RelatedMath::rpy2tr(angles);
        }
        QVector<double> joints;
        if (!arm.solveTarget(tcp, joints)) {
            arm.updataTeachWidget2();
            return;
        }
        arm.currentQ = joints;
    }
    arm.dispLinks();
    if (mode != Mode::Joint)
        arm.updataTeachWidget1();
    arm.updataTeachWidget2();
    arm.updataCurrentPosDock();
}
