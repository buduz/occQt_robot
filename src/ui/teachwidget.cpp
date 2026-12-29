#include "teachwidget.h"
#include "QHeaderView"
#pragma execution_character_set("utf-8")
teachWidget::teachWidget(QWidget *parent, robot* currentRobot, int flag) : QWidget(parent)
{
    if(flag==1)
    {
        QTableWidget *TableQWidget=new QTableWidget(currentRobot->DOF+1,2,this);
        TableQWidget->verticalHeader()->hide();      //隐藏行表头
        TableQWidget->horizontalHeader()->hide();    //隐藏列表头
        for(int i=0;i<=currentRobot->DOF;i++){
            QTableWidgetItem *headerItem = new QTableWidgetItem("关节" + QString::number(i));
            headerItem->setTextAlignment(Qt::AlignCenter);
            TableQWidget->setItem(i, 0, headerItem);
        }
        TableQWidget->resize(460,800);
        TableQWidget->horizontalHeader()->resizeSection(0,70);
        TableQWidget->horizontalHeader()->resizeSection(1,390);

        changeT0 *t0=new changeT0(this,currentRobot);
        TableQWidget->setCellWidget(0,1,t0);
        q1 = new ChangeNum(this,currentRobot,"°",1);
        q2 = new ChangeNum(this,currentRobot,"°",2);
        q3 = new ChangeNum(this,currentRobot,"°",3);
        q4 = new ChangeNum(this,currentRobot,"°",4);
        q5 = new ChangeNum(this,currentRobot,"°",5);
        q6 = new ChangeNum(this,currentRobot,"°",6);
        TableQWidget->setCellWidget(1,1,q1);
        TableQWidget->setCellWidget(2,1,q2);
        TableQWidget->setCellWidget(3,1,q3);
        TableQWidget->setCellWidget(4,1,q4);
        TableQWidget->setCellWidget(5,1,q5);
        TableQWidget->setCellWidget(6,1,q6);
//        for(int i=1;i<=currentRobot->DOF;i++)
//        {
//            ChangeNum *q0=new ChangeNum(this,currentRobot,"°",i);

//            TableQWidget->setCellWidget(i,1,q0);
//        }
//        q=new ChangeNum(this,currentRobot,"°",1);
    }
    else
    {
        QTableWidget *TableQWidget=new QTableWidget(6,2,this);
        TableQWidget->verticalHeader()->hide();      //隐藏行表头
        TableQWidget->horizontalHeader()->hide();    //隐藏列表头
        QTableWidgetItem *item1 = new QTableWidgetItem("X");
        QTableWidgetItem *item2 = new QTableWidgetItem("Y");
        QTableWidgetItem *item3 = new QTableWidgetItem("Z");
        QTableWidgetItem *item4 = new QTableWidgetItem("EX");
        QTableWidgetItem *item5 = new QTableWidgetItem("EY");
        QTableWidgetItem *item6 = new QTableWidgetItem("EZ");
        item1->setTextAlignment(Qt::AlignCenter);
        item2->setTextAlignment(Qt::AlignCenter);
        item3->setTextAlignment(Qt::AlignCenter);
        item4->setTextAlignment(Qt::AlignCenter);
        item5->setTextAlignment(Qt::AlignCenter);
        item6->setTextAlignment(Qt::AlignCenter);
        TableQWidget->setItem(0,0,item1);
        TableQWidget->setItem(1,0,item2);
        TableQWidget->setItem(2,0,item3);
        TableQWidget->setItem(3,0,item4);
        TableQWidget->setItem(4,0,item5);
        TableQWidget->setItem(5,0,item6);
        TableQWidget->resize(460,800);
        TableQWidget->horizontalHeader()->resizeSection(0,70);
        TableQWidget->horizontalHeader()->resizeSection(1,390);
        q1=new ChangeNum(this,currentRobot,"mm",-1,0);
        q2=new ChangeNum(this,currentRobot,"mm",-1,1);
        q3=new ChangeNum(this,currentRobot,"mm",-1,2);
        q4=new ChangeNum(this,currentRobot,"°",-2,0);
        q5=new ChangeNum(this,currentRobot,"°",-2,1);
        q6=new ChangeNum(this,currentRobot,"°",-2,2);
        TableQWidget->setCellWidget(0,1,q1);
        TableQWidget->setCellWidget(1,1,q2);
        TableQWidget->setCellWidget(2,1,q3);
        TableQWidget->setCellWidget(3,1,q4);
        TableQWidget->setCellWidget(4,1,q5);
        TableQWidget->setCellWidget(5,1,q6);
//        for(int i=0;i<3;i++)
//        {
//            ChangeNum *q0=new ChangeNum(this,currentRobot,"mm",-1,i);
//            TableQWidget->setCellWidget(i,1,q0);
//        }
//        for(int i=3;i<6;i++)
//        {
//            ChangeNum *q0=new ChangeNum(this,currentRobot,"°",-2,i);
//            TableQWidget->setCellWidget(i,1,q0);
//        }
    }
}
