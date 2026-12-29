#include "base_editor.h"
#include "robot_model.h"
#include "ui_base_editor.h"

BaseEditor::BaseEditor(QWidget *parent, RobotModel &arm) : QWidget(parent), ui(new Ui::BaseEditor)
{
    ui->setupUi(this);
    const auto update = [this, &arm]()
    {
        arm.basePose.SetTranslationPart(gp_Vec(ui->doubleSpinBoxX->value() / 1000,
                                               ui->doubleSpinBoxY->value() / 1000,
                                               ui->doubleSpinBoxZ->value() / 1000));
        arm.baseDisplayed = false;
        arm.displayLinks();
        emit baseMoved();
    };
    int axis = 1;
    for (auto *box : {ui->doubleSpinBoxX, ui->doubleSpinBoxY, ui->doubleSpinBoxZ})
    {
        box->setValue(arm.basePose.Value(axis++, 4) * 1000);
        connect(box, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, update);
    }
}

BaseEditor::~BaseEditor()
{
    delete ui;
}
