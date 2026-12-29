#include "changet0.h"
#include "ui_changet0.h"

changeT0::changeT0(QWidget *parent,robot *currentRobot) :
    QWidget(parent),
    ui(new Ui::changeT0)
{
    ui->setupUi(this);
    ui->doubleSpinBoxX->setPrefix("X:");
    ui->doubleSpinBoxX->setSuffix("mm");
    ui->doubleSpinBoxY->setPrefix("Y:");
    ui->doubleSpinBoxY->setSuffix("mm");
    ui->doubleSpinBoxZ->setPrefix("Z:");
    ui->doubleSpinBoxZ->setSuffix("mm");
    void(QDoubleSpinBox:: *dspsingle)(double)=&QDoubleSpinBox::valueChanged;
    connect(ui->doubleSpinBoxX,dspsingle,[=](){
       currentRobot->T0.SetTranslation(gp_XYZ(getX(),getY(),getZ()));
       //currentRobot->T0.SetValues()
       currentRobot->isHaveDrawBase=Standard_False;
       currentRobot->dispLinks();
    });
    connect(ui->doubleSpinBoxY,dspsingle,[=](){
       currentRobot->T0.SetTranslation(gp_XYZ(getX(),getY(),getZ()));
       currentRobot->isHaveDrawBase=Standard_False;
       currentRobot->dispLinks();
    });
    connect(ui->doubleSpinBoxZ,dspsingle,[=](){
       currentRobot->T0.SetTranslation(gp_XYZ(getX(),getY(),getZ()));
       currentRobot->isHaveDrawBase=Standard_False;
       currentRobot->dispLinks();
    });

}

changeT0::~changeT0()
{
    delete ui;
}

double changeT0::getX()
{
    return ui->doubleSpinBoxX->value()/1000;  //绘图单位为毫米
}

double changeT0::getY()
{
    return ui->doubleSpinBoxY->value()/1000;
}

double changeT0::getZ()
{
    return ui->doubleSpinBoxZ->value()/1000;
}
