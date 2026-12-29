#include "modeling.h"

#include "occQt.h"
#include "occView.h"

#include <AIS_InteractiveContext.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <Standard_Failure.hxx>
#include <gp_Ax2.hxx>

#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>
#include <QtMath>

#include <functional>

namespace
{
// 坐标和尺寸使用米。保留四位小数，避免微调框把 0.0001 舍入为零。
constexpr double minLength = 0.0001;

class PrimitiveDialog final : public QDialog
{
public:
    using ShapeBuilder = std::function<TopoDS_Shape(const gp_Ax2 &)>;

    PrimitiveDialog(occQt *window, QVector<newModel> &models, const QString &name,
                    const QString &positionLabel)
        : QDialog(window->myOccView), window_(window), models_(models), name_(name),
          context_(window->myOccView->getContext())
    {
        setAttribute(Qt::WA_DeleteOnClose);
        setWindowTitle(tr("构造%1").arg(name));
        resize(500, 250);

        auto *layout = new QVBoxLayout(this);
        layout->addWidget(new QLabel(positionLabel));
        auto *position = new QHBoxLayout;
        layout->addLayout(position);
        x_ = addField(position, "X", 0, -100);
        y_ = addField(position, "Y", 0, -100);
        z_ = addField(position, "Z", 0, -100);

        layout->addWidget(new QLabel(tr("尺寸参数")));
        dimensions_ = new QHBoxLayout;
        layout->addLayout(dimensions_);
        error_ = new QLabel;
        layout->addWidget(error_);

        auto *buttons = new QDialogButtonBox;
        confirm_ = buttons->addButton(tr("确定"), QDialogButtonBox::AcceptRole);
        buttons->addButton(tr("取消"), QDialogButtonBox::RejectRole);
        layout->addWidget(buttons);
        connect(buttons, &QDialogButtonBox::accepted, this, &PrimitiveDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
        connect(this, &QDialog::rejected, this, &PrimitiveDialog::clearPreview);
    }

    QDoubleSpinBox *length(const QString &label, double value = 0.1, double minimum = minLength)
    {
        return addField(dimensions_, label, value, minimum);
    }

    QDoubleSpinBox *sweepAngle()
    {
        auto *angle = addField(dimensions_, tr("截取角度"), 360, 0.01, 360, 1);
        angle->setSuffix("°");
        return angle;
    }

    void showPreview(const ShapeBuilder &build, const QString &constraint = QString())
    {
        build_ = build;
        constraint_ = constraint;
        updatePreview();
        window_->myOccView->fitAll();
        show();
    }

private:
    QDoubleSpinBox *addField(QHBoxLayout *row, const QString &label, double value, double minimum,
                             double maximum = 100, double step = 0.01)
    {
        auto *field = new QDoubleSpinBox;
        field->setDecimals(4);
        field->setRange(minimum, maximum);
        field->setSingleStep(step);
        field->setValue(value);
        row->addWidget(new QLabel(label));
        row->addWidget(field, 1);
        connect(field, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
                &PrimitiveDialog::updatePreview);
        return field;
    }

    void clearPreview()
    {
        if (!preview_.IsNull())
        {
            context_->Remove(preview_, Standard_True);
            preview_.Nullify();
        }
    }

    void updatePreview()
    {
        gp_Ax2 axis;
        axis.SetLocation(gp_Pnt(x_->value(), y_->value(), z_->value()));
        try
        {
            const TopoDS_Shape shape = build_(axis);
            if (shape.IsNull())
            {
                invalidate(constraint_);
                return;
            }

            if (preview_.IsNull())
            {
                preview_ = new AIS_Shape(shape);
                preview_->SetTransparency(0.7);
                preview_->SetColor(Quantity_Color(0.5, 0.5, 0.5, Quantity_TOC_RGB));
                context_->Display(preview_, Standard_True);
            }
            else
            {
                preview_->SetShape(shape);
                context_->Redisplay(preview_, Standard_True);
            }
            error_->clear();
            confirm_->setEnabled(true);
        }
        catch (const Standard_Failure &)
        {
            invalidate(tr("无法构造图元，请调整尺寸参数。"));
        }
    }

    void invalidate(const QString &message)
    {
        clearPreview();
        error_->setText(message);
        confirm_->setEnabled(false);
    }

    void accept() override
    {
        // 每个非模态窗口独立持有预览。确认后才加入场景，避免误改其他窗口的图元。
        if (preview_.IsNull())
            return;

        context_->UnsetTransparency(preview_, Standard_True);
        models_.append(newModel{preview_, name_ + QString::number(models_.size() + 1)});
        preview_.Nullify();
        window_->createTreeNode();
        QDialog::accept();
    }

    occQt *window_;
    QVector<newModel> &models_;
    QString name_;
    Handle(AIS_InteractiveContext) context_;
    Handle(AIS_Shape) preview_;
    QDoubleSpinBox *x_;
    QDoubleSpinBox *y_;
    QDoubleSpinBox *z_;
    QHBoxLayout *dimensions_;
    QLabel *error_;
    QPushButton *confirm_;
    ShapeBuilder build_;
    QString constraint_;
};
} // namespace

void Modeling::makeBox(occQt *window, QVector<newModel> &models)
{
    auto *dialog = new PrimitiveDialog(window, models, "立方体", "起点位置");
    auto *length = dialog->length("长");
    auto *width = dialog->length("宽");
    auto *height = dialog->length("高");
    dialog->showPreview(
        [=](const gp_Ax2 &axis)
        {
            return BRepPrimAPI_MakeBox(axis.Location(), length->value(), width->value(),
                                       height->value())
                .Shape();
        });
}

void Modeling::makeCone(occQt *window, QVector<newModel> &models)
{
    auto *dialog = new PrimitiveDialog(window, models, "圆锥或圆台", "底面中心位置");
    auto *base = dialog->length("底面半径", 0.1, 0);
    auto *top = dialog->length("顶面半径", 0, 0);
    auto *height = dialog->length("高");
    dialog->showPreview(
        [=](const gp_Ax2 &axis) -> TopoDS_Shape
        {
            if (base->value() == top->value())
                return TopoDS_Shape();
            return BRepPrimAPI_MakeCone(axis, base->value(), top->value(), height->value()).Shape();
        },
        "底面半径和顶面半径不能相同。");
}

void Modeling::makeSphere(occQt *window, QVector<newModel> &models)
{
    auto *dialog = new PrimitiveDialog(window, models, "球体", "球心位置");
    auto *radius = dialog->length("半径");
    dialog->showPreview([=](const gp_Ax2 &axis)
                        { return BRepPrimAPI_MakeSphere(axis, radius->value()).Shape(); });
}

void Modeling::makeCylinder(occQt *window, QVector<newModel> &models)
{
    auto *dialog = new PrimitiveDialog(window, models, "圆柱或圆盘", "底面中心位置");
    auto *radius = dialog->length("底面半径");
    auto *height = dialog->length("高");
    auto *angle = dialog->sweepAngle();
    dialog->showPreview(
        [=](const gp_Ax2 &axis)
        {
            return BRepPrimAPI_MakeCylinder(axis, radius->value(), height->value(),
                                            qDegreesToRadians(angle->value()))
                .Shape();
        });
}

void Modeling::makeTorus(occQt *window, QVector<newModel> &models)
{
    auto *dialog = new PrimitiveDialog(window, models, "圆环", "圆环中心位置");
    auto *major = dialog->length("主半径", 0.3);
    auto *minor = dialog->length("管半径");
    auto *angle = dialog->sweepAngle();
    dialog->showPreview(
        [=](const gp_Ax2 &axis) -> TopoDS_Shape
        {
            if (major->value() <= minor->value())
                return TopoDS_Shape();
            return BRepPrimAPI_MakeTorus(axis, major->value(), minor->value(),
                                         qDegreesToRadians(angle->value()))
                .Shape();
        },
        "主半径必须大于管半径。");
}
