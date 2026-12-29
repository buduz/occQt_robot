#pragma once
#include <QWidget>

class robot;
namespace Ui { class changeT0; }

class changeT0 : public QWidget
{
    Q_OBJECT
public:
    changeT0(QWidget *parent, robot &arm);
    ~changeT0() override;

signals:
    void baseMoved();

private:
    Ui::changeT0 *ui;
};
