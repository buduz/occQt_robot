#include "changet0.h"
#include "robot.h"
#include "ui_changet0.h"

changeT0::changeT0(QWidget *parent, robot &arm) : QWidget(parent), ui(new Ui::changeT0)
{
    ui->setupUi(this);
    const auto update = [this, &arm]() {
        arm.T0.SetTranslationPart(gp_Vec(ui->doubleSpinBoxX->value()/1000,
                                         ui->doubleSpinBoxY->value()/1000,
                                         ui->doubleSpinBoxZ->value()/1000));
        arm.isHaveDrawBase = false;
        arm.dispLinks();
        arm.updataTeachWidget2();
        arm.updataCurrentPosDock();
        emit baseMoved();
    };
    int axis = 1;
    for (auto *box : {ui->doubleSpinBoxX,ui->doubleSpinBoxY,ui->doubleSpinBoxZ}) {
        box->setValue(arm.T0.Value(axis++,4)*1000);
        connect(box, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, update);
    }
}

changeT0::~changeT0()
{
    delete ui;
}
