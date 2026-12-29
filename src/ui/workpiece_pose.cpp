#include "workpiece_pose.h"
#include "model_config.h"
#include "robot_model.h"

#include <BRepBuilderAPI_Transform.hxx>
#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QLabel>
#include <QMessageBox>
#include <QtMath>
#include <array>

bool editWorkpiecePose(QWidget *parent, RobotModel &model)
{
    QDialog dialog(parent);
    dialog.setWindowTitle(QObject::tr("位姿调整"));
    auto *layout = new QGridLayout(&dialog);
    const auto initial = Transforms::toMatrix(model.basePose);
    const auto angles = Transforms::toRpy(initial, "xyz", true);
    const QStringList labels = {"X", "Y", "Z", "RX", "RY", "RZ"};
    std::array<QDoubleSpinBox *, 6> fields;
    for (int i = 0; i < 6; ++i)
    {
        const bool rotation = i >= 3;
        auto *field = new QDoubleSpinBox;
        field->setDecimals(5);
        field->setRange(rotation ? -180 : -100, rotation ? 180 : 100);
        field->setSingleStep(rotation ? 1 : 0.01);
        field->setSuffix(rotation ? "°" : " m");
        field->setValue(rotation ? angles[i - 3] : initial(i, 3));
        layout->addWidget(new QLabel(labels[i]), i / 3, (i % 3) * 2);
        layout->addWidget(field, i / 3, (i % 3) * 2 + 1);
        fields[i] = field;
    }
    auto *save = new QCheckBox(QObject::tr("保存位姿到工件配置文件"));
    save->setChecked(true);
    layout->addWidget(save, 2, 0, 1, 6);
    auto *buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    layout->addWidget(buttons, 3, 0, 1, 6);
    const auto &context = model.view->getContext();
    const auto shape = model.linkShapes.first();
    shape->SetColor(Quantity_Color(0.5, 0.5, 0.5, Quantity_TOC_RGB));
    shape->SetTransparency(0.7);
    const auto preview = [&]()
    {
        shape->SetShape(BRepBuilderAPI_Transform(model.links.first(), model.basePose).Shape());
        if (context->IsDisplayed(shape))
            context->Redisplay(shape, true);
        else
            context->Display(shape, true);
    };
    preview();
    model.view->fitAll();
    for (auto *field : fields)
    {
        QObject::connect(field, QOverload<double>::of(&QDoubleSpinBox::valueChanged), &dialog,
                         [&]
                         {
                             Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
                             Eigen::Vector3d rpy;
                             for (int i = 0; i < 3; ++i)
                             {
                                 pose(i, 3) = fields[i]->value();
                                 rpy[i] = qDegreesToRadians(fields[i + 3]->value());
                             }
                             pose.topLeftCorner<3, 3>() = Transforms::fromRpy(rpy);
                             model.basePose = Transforms::toTransform(pose);
                             preview();
                         });
    }
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog,
                     [&]()
                     {
                         try
                         {
                             if (save->isChecked())
                                 ModelConfig::savePose(model.filePath + "/robot_config.json",
                                                       model.basePose);
                             dialog.accept();
                         }
                         catch (const std::exception &error)
                         {
                             QMessageBox::warning(&dialog, QObject::tr("无法保存位姿"),
                                                  QString::fromUtf8(error.what()));
                         }
                     });
    if (dialog.exec() != QDialog::Accepted)
    {
        context->Remove(shape, true);
        return false;
    }
    context->UnsetTransparency(shape, true);
    return true;
}
