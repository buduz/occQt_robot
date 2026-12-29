#include "changenum.h"
#include "ui_changenum.h"
#include <QElapsedTimer>
#pragma execution_character_set("utf-8")

ChangeNum::ChangeNum(QWidget *parent,robot *currentRobot,QString suffix,int jointIndex,int translFlag) :
    QWidget(parent),
    ui(new Ui::ChangeNum)
{
    ui->setupUi(this);
    this->currentRobot=currentRobot;
    this->jointIndex=jointIndex;
    this->translFlag=translFlag;
    ui->doubleSpinBox->setSuffix(suffix);
    if(jointIndex>=0)
    {
        ui->doubleSpinBox->setRange(currentRobot->maxangle[jointIndex-1][0],currentRobot->maxangle[jointIndex-1][1]);
        ui->doubleSpinBox->setRange(currentRobot->maxangle[jointIndex-1][0],currentRobot->maxangle[jointIndex-1][1]);
        ui->horizontalSlider->setRange(currentRobot->maxangle[jointIndex-1][0],currentRobot->maxangle[jointIndex-1][1]);

        void(QDoubleSpinBox:: *dspsingle)(double)=&QDoubleSpinBox::valueChanged;
        connect(ui->doubleSpinBox,dspsingle,ui->horizontalSlider,&QSlider::setValue);
        connect(ui->horizontalSlider,&QSlider::valueChanged,ui->doubleSpinBox,&QDoubleSpinBox::setValue);

        connection1=connect(ui->doubleSpinBox,dspsingle,[=](){
//            qDebug()<<getNum();
            currentRobot->currentQ[jointIndex-1]=getRad();
            currentRobot->dispLinks();
            currentRobot->updataTeachWidget2();
            currentRobot->updataCurrentPosDock();
        });
//        connection2=connect(ui->doubleSpinBox,dspsingle,[=](){
//            currentRobot->currentQ[jointIndex-1]=getRad();
//            //currentRobot->dispLinks();
//        });
//        disconnect(connection2);
        //disconnect(ui->doubleSpinBox,dspsingle)
    }
    else if(jointIndex==-1)
    {
        void(QDoubleSpinBox:: *dspsingle)(double)=&QDoubleSpinBox::valueChanged;
        Eigen::Matrix4d T=RelatedMath::occ2eigen(currentRobot->TCP);
        ui->doubleSpinBox->setRange(-1000,1000);
        ui->horizontalSlider->setRange(-1000,1000);
        ui->doubleSpinBox->setValue(T(translFlag,3)*1000);
        ui->horizontalSlider->setValue(T(translFlag,3)*1000);
        connect(ui->doubleSpinBox,dspsingle,ui->horizontalSlider,&QSlider::setValue);
        connect(ui->horizontalSlider,&QSlider::valueChanged,ui->doubleSpinBox,&QDoubleSpinBox::setValue);

        connection1=connect(ui->doubleSpinBox,dspsingle,[=](){
            Eigen::Matrix4d T=RelatedMath::occ2eigen(currentRobot->TCP);
            Eigen::Matrix4d Tool;
            if(currentRobot->isHaveTool)
                Tool=RelatedMath::occ2eigen(currentRobot->tool->T0);
            else
            {
                gp_Trsf trsf;
                trsf.SetValues(1,0,0,0,0,1,0,0,0,0,1,0);
                Tool=RelatedMath::occ2eigen(trsf);
            }
            T(translFlag,3)=getNum()/1000;  //绘图单位为毫米
            currentRobot->T06=RelatedMath::eigen2occ(T*Tool.inverse());
            Eigen::Matrix<double,8,6> q_arr = currentRobot->inverkinematic();
            if(q_arr.isZero())
            {
                currentRobot->updataTeachWidget1();
                currentRobot->updataCurrentPosDock();
                return;
            }

            int index = RelatedMath::Find_the_nearest_inverse_solution(q_arr,currentRobot->currentQ);
            currentRobot->currentQ.clear();
            for(int i=0;i<currentRobot->DOF;i++)
            {
                currentRobot->currentQ.append(q_arr(index,i));
            }
            currentRobot->dispLinks();
            currentRobot->updataTeachWidget1();
            currentRobot->updataCurrentPosDock();
        });
//        connection2=connect(ui->doubleSpinBox,dspsingle,[=](){

//        });

    }
    else
    {
        void(QDoubleSpinBox:: *dspsingle)(double)=&QDoubleSpinBox::valueChanged;
        ui->doubleSpinBox->setRange(-180,180);
        ui->horizontalSlider->setRange(-180,180);

        ui->doubleSpinBox->setValue(currentRobot->rpy(translFlag)*180/M_PI);
        ui->horizontalSlider->setValue(currentRobot->rpy(translFlag)*180/M_PI);

        connect(ui->doubleSpinBox,dspsingle,ui->horizontalSlider,&QSlider::setValue);
        connect(ui->horizontalSlider,&QSlider::valueChanged,ui->doubleSpinBox,&QDoubleSpinBox::setValue);
        connection1=connect(ui->doubleSpinBox,dspsingle,[=](){
            Eigen::Matrix4d T=RelatedMath::occ2eigen(currentRobot->TCP); //对TCP求解rpy角
            Eigen::Matrix4d Tool;
            currentRobot->rpy(translFlag)=getRad();
            Eigen::Matrix3d Rotate=RelatedMath::rpy2tr(currentRobot->rpy);
            if(currentRobot->isHaveTool)
                Tool=RelatedMath::occ2eigen(currentRobot->tool->T0);
            else
            {
                gp_Trsf trsf;
                trsf.SetValues(1,0,0,0,0,1,0,0,0,0,1,0);
                Tool=RelatedMath::occ2eigen(trsf);
            }
            T.block<3,3>(0,0)=Rotate;
//            std::cout<<currentRobot->rpy;
//            std::cout<<T;
//            std::cout<<RelatedMath::tr2rpy(T);
//            T(translFlag,3)=getNum()/1000;  //绘图单位为毫米

            currentRobot->T06=RelatedMath::eigen2occ(T*Tool.inverse());
            Eigen::Matrix<double,8,6> q_arr = currentRobot->inverkinematic();
            if(q_arr.isZero())
            {
                currentRobot->updataTeachWidget1();
                currentRobot->updataCurrentPosDock();
                return;
            }
            int index = RelatedMath::Find_the_nearest_inverse_solution(q_arr,currentRobot->currentQ);
            currentRobot->currentQ.clear();
            for(int i=0;i<currentRobot->DOF;i++)
            {
                currentRobot->currentQ.append(q_arr(index,i));
            }
            currentRobot->dispLinks();
            currentRobot->updataTeachWidget1();
            currentRobot->updataCurrentPosDock();
        });
    }

}

ChangeNum::~ChangeNum()
{
    delete ui;
}

void ChangeNum::setNum(Standard_Real num)
{
    ui->doubleSpinBox->setValue(num);
}

double ChangeNum::getNum()
{
    return ui->doubleSpinBox->value();
}

double ChangeNum::getRad()
{
    return ui->doubleSpinBox->value()/180*M_PI;
}

void ChangeNum::con()
{

    void(QDoubleSpinBox:: *dspsingle)(double)=&QDoubleSpinBox::valueChanged;
    if(jointIndex>=0)
    {
        connection1=connect(ui->doubleSpinBox,dspsingle,[=](){
//            static int count = 0; qDebug() << "count" << count++;
            currentRobot->currentQ[jointIndex-1]=getRad();
            currentRobot->dispLinks();
            currentRobot->updataTeachWidget2();
            currentRobot->updataCurrentPosDock();
        });
    }
    else if(jointIndex==-1)
    {
//            QElapsedTimer mstimer;
//            mstimer.start();

        connection1=connect(ui->doubleSpinBox,dspsingle,[=](){
            Eigen::Matrix4d T=RelatedMath::occ2eigen(currentRobot->TCP);
            Eigen::Matrix4d Tool;
            if(currentRobot->isHaveTool)
                Tool=RelatedMath::occ2eigen(currentRobot->tool->T0);
            else
            {
                gp_Trsf trsf;
                trsf.SetValues(1,0,0,0,0,1,0,0,0,0,1,0);
                Tool=RelatedMath::occ2eigen(trsf);
            }
            T(translFlag,3)=getNum()/1000;  //绘图单位为毫米
            currentRobot->T06=RelatedMath::eigen2occ(T*Tool.inverse());
            Eigen::Matrix<double,8,6> q_arr = currentRobot->inverkinematic();
            if(q_arr.isZero())
            {
                currentRobot->updataTeachWidget1();
                currentRobot->updataCurrentPosDock();
                return;
            }

            int index = RelatedMath::Find_the_nearest_inverse_solution(q_arr,currentRobot->currentQ);
            currentRobot->currentQ.clear();
            for(int i=0;i<currentRobot->DOF;i++)
            {
                currentRobot->currentQ.append(q_arr(index,i));
            }
            currentRobot->dispLinks();
            currentRobot->updataTeachWidget1();
            currentRobot->updataCurrentPosDock();
        });

//            float time = (double)mstimer.nsecsElapsed()/(double)1000000;
//            qDebug() << time;
    }
    else
    {
        connection1=connect(ui->doubleSpinBox,dspsingle,[=](){
            Eigen::Matrix4d T=RelatedMath::occ2eigen(currentRobot->TCP); //对TCP求解rpy角
            Eigen::Matrix4d Tool;
            currentRobot->rpy(translFlag)=getRad();
            Eigen::Matrix3d Rotate=RelatedMath::rpy2tr(currentRobot->rpy);
            if(currentRobot->isHaveTool)
                Tool=RelatedMath::occ2eigen(currentRobot->tool->T0);
            else
            {
                gp_Trsf trsf;
                trsf.SetValues(1,0,0,0,0,1,0,0,0,0,1,0);
                Tool=RelatedMath::occ2eigen(trsf);
            }
            T.block<3,3>(0,0)=Rotate;
//            T(translFlag,3)=getNum()/1000;  //绘图单位为毫米

            currentRobot->T06=RelatedMath::eigen2occ(T*Tool.inverse());
            Eigen::Matrix<double,8,6> q_arr = currentRobot->inverkinematic();
            if(q_arr.isZero())
            {
                currentRobot->updataTeachWidget1();
                currentRobot->updataCurrentPosDock();
                return;
            }
            int index = RelatedMath::Find_the_nearest_inverse_solution(q_arr,currentRobot->currentQ);
            currentRobot->currentQ.clear();
            for(int i=0;i<currentRobot->DOF;i++)
            {
                currentRobot->currentQ.append(q_arr(index,i));
            }
            currentRobot->dispLinks();
            currentRobot->updataTeachWidget1();
            currentRobot->updataCurrentPosDock();
        });
    }



}

void ChangeNum::discon()
{

     disconnect(connection1);

}
