#pragma once
#include <QWidget>

class RobotModel;
namespace Ui
{
class BaseEditor;
}

class BaseEditor : public QWidget
{
    Q_OBJECT
public:
    BaseEditor(QWidget *parent, RobotModel &arm);
    ~BaseEditor() override;

signals:
    void baseMoved();

private:
    Ui::BaseEditor *ui;
};
