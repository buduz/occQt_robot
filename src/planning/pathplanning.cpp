#pragma execution_character_set("utf-8")
#include "pathplanning.h"
#include <QTime>
#include <TopOpeBRep_ShapeIntersector.hxx>
#include <Geom_CartesianPoint.hxx>
#include <Prs3d_PointAspect.hxx>
#include <Prs3d_LineAspect.hxx>
#include <AIS_Line.hxx>

#include <QGroupBox>
#include <QRadioButton>
#include <QCheckBox>
#include <QDialog>
#include <QComboBox>
#include <QLabel>
#include <QLineEdit>
#include <QElapsedTimer>

PathPlanning::PathPlanning(QWidget *parent ,robot* currentRobot,occQt* myOccQt) : QWidget(parent)
{
    this->currentRobot=currentRobot;
    this->myOccView=myOccQt->myOccView;
    this->myOccQt=myOccQt;
    for(int i=0;i<=6;i++)
    {
        displinks.append(nullptr);
    }

    tooldisplink=nullptr;
//    setWindowTitle("my");
    RRTWidget();
}

void PathPlanning::RRTWidget()
{
    QDialog *dlg = new QDialog(myOccQt); //建立堆区，防止一闪而过
    dlg->resize(550, 500);
    dlg->setWindowTitle("路径规划");
    dlg->setAttribute(Qt::WA_DeleteOnClose); // 55号属性

    QVBoxLayout *layout1=new QVBoxLayout();
    // 当前操纵的机器人，路径规划算法
    QHBoxLayout *spinBoxLayout1 = new QHBoxLayout();
    QLabel *text1 = new QLabel("当前操纵的机器人:");
    text1->setAlignment(Qt::AlignLeft | Qt::AlignVCenter); // 设置文本左对齐
    QComboBox *robotname=new QComboBox();
    robotname->addItem(currentRobot->robotName);
    spinBoxLayout1->addWidget(text1);
    spinBoxLayout1->addWidget(robotname);
    layout1->addLayout(spinBoxLayout1);

    QHBoxLayout *spinBoxLayout2 = new QHBoxLayout();
    QLabel *text2 = new QLabel("当前路径规划算法:");
    QComboBox *algoComboBox=new QComboBox();
    algoComboBox->addItem("RRT");
    algoComboBox->addItem("RRT_test");
    spinBoxLayout2->addWidget(text2);
    spinBoxLayout2->addWidget(algoComboBox);
    layout1->addLayout(spinBoxLayout2);

    QGroupBox *groupBox_0 = new QGroupBox("算法参数");
    QVBoxLayout *layout2=new QVBoxLayout();
    QHBoxLayout *spinBoxLayout3 = new QHBoxLayout();
    QLabel *text3 = new QLabel("阈值:");
    QDoubleSpinBox *thrNum=new QDoubleSpinBox();
    thrNum->setRange(0,100);
    thrNum->setSuffix("mm");
    thrNum->setValue(18);
    QLabel *text4 = new QLabel("步长:");
    QDoubleSpinBox *stepNum=new QDoubleSpinBox();
    stepNum->setRange(0,100);
    stepNum->setSuffix("mm");
    stepNum->setValue(20);
    spinBoxLayout3->addWidget(text3);
    spinBoxLayout3->addWidget(thrNum);
    spinBoxLayout3->addWidget(text4);
    spinBoxLayout3->addWidget(stepNum);
    QHBoxLayout *spinBoxLayout4 = new QHBoxLayout();
    QLabel *text5 = new QLabel("最大迭代次数:");
    QSpinBox *iterNum=new QSpinBox();
    iterNum->setRange(0,100000);
    iterNum->setValue(1000);
    QLabel *text6 = new QLabel("目标偏置概率:");
    QSpinBox *goalp=new QSpinBox();
    goalp->setRange(0,100);
    goalp->setSuffix("%");
    goalp->setValue(80);
    spinBoxLayout4->addWidget(text5);
    spinBoxLayout4->addWidget(iterNum);
    spinBoxLayout4->addWidget(text6);
    spinBoxLayout4->addWidget(goalp);
    QHBoxLayout *spinBoxLayout5 = new QHBoxLayout();
    QPushButton *myBtn=new QPushButton("开始路径规划");
    myBtn->setSizePolicy(QSizePolicy::Preferred,QSizePolicy::Preferred);
    myBtn->updateGeometry();
    spinBoxLayout5->addWidget(myBtn);
    spinBoxLayout3->setContentsMargins(0,5,0,5);
    spinBoxLayout4->setContentsMargins(0,5,0,5);
    spinBoxLayout5->setContentsMargins(0,5,0,5);
    layout2->addLayout(spinBoxLayout3);
    layout2->addLayout(spinBoxLayout4);
    layout2->addLayout(spinBoxLayout5);

    groupBox_0->setLayout(layout2);

    QGroupBox *groupBox_1 = new QGroupBox("路径规划结果");
    QVBoxLayout *layout3=new QVBoxLayout();
    QHBoxLayout *spinBoxLayout6 = new QHBoxLayout();
    QLabel *text7 = new QLabel("实际迭代次数:");
    iterLine=new QLineEdit();
    iterLine->setReadOnly(true);
    spinBoxLayout6->addWidget(text7);
    spinBoxLayout6->addWidget(iterLine);

    QHBoxLayout *spinBoxLayout7 = new QHBoxLayout();
    QLabel *text8 = new QLabel("路径规划时间:");
    timeLine=new QLineEdit();
    timeLine->setReadOnly(true);
    spinBoxLayout7->addWidget(text8);
    spinBoxLayout7->addWidget(timeLine);

    QHBoxLayout *spinBoxLayout8 = new QHBoxLayout();
    QLabel *text13 = new QLabel("优化前:");
    QLabel *text9 = new QLabel("路径长度:");
    lengthLine=new QLineEdit();
    lengthLine->setReadOnly(true);
    spinBoxLayout8->addWidget(text13);
    spinBoxLayout8->addWidget(text9);
    spinBoxLayout8->addWidget(lengthLine);
    QLabel *text11 = new QLabel("关键点数量:");
    lengthPN=new QLineEdit();
    lengthPN->setReadOnly(true);
    spinBoxLayout8->addWidget(text11);
    spinBoxLayout8->addWidget(lengthPN);

    QHBoxLayout *spinBoxLayout9 = new QHBoxLayout();
    QLabel *text10 = new QLabel("路径长度:");
    QLabel *text14 = new QLabel("优化后:");
    lengthLine2=new QLineEdit();
    lengthLine2->setReadOnly(true);
    spinBoxLayout9->addWidget(text14);
    spinBoxLayout9->addWidget(text10);
    spinBoxLayout9->addWidget(lengthLine2);
    QLabel *text12 = new QLabel("关键点数量:");
    lengthPN2=new QLineEdit();
    lengthPN2->setReadOnly(true);
    spinBoxLayout9->addWidget(text12);
    spinBoxLayout9->addWidget(lengthPN2);

    spinBoxLayout6->setContentsMargins(0,5,0,5);
    spinBoxLayout7->setContentsMargins(0,5,0,5);
    spinBoxLayout8->setContentsMargins(0,5,0,5);
    spinBoxLayout9->setContentsMargins(0,5,0,5);
    layout3->addLayout(spinBoxLayout6);
    layout3->addLayout(spinBoxLayout7);
    layout3->addLayout(spinBoxLayout8);
    layout3->addLayout(spinBoxLayout9);

    groupBox_1->setLayout(layout3);
    layout1->addWidget(groupBox_0);
    layout1->addWidget(groupBox_1);
    dlg->setLayout(layout1);
//    qDebug()<<this->myAisLines.size();
//    qDebug()<<this->myAisPoints.size();
//    connect(myBtn,&QPushButton::clicked,this,&PathPlanning::setParameters);
    connect(myBtn,&QPushButton::clicked,[=](){
        qDebug()<<algoComboBox->currentText();
        if(algoComboBox->currentText()=="RRT")
        {
            RRT(iterNum->value(),stepNum->value()/1000,thrNum->value()/1000,goalp->value()/100.0);
        }
        else if(algoComboBox->currentText()=="RRT_test")
        {
            RRT_test(iterNum->value(),stepNum->value()/1000,thrNum->value()/1000,goalp->value()/100.0);
        }
    });
    connect(dlg,&QDialog::rejected,this,&PathPlanning::removePointsAndLines);
    dlg->show();

}


void PathPlanning::RRT(int iterMax,double step,double Thr,double Probability)
{
    // 先重置绘图内容
    if(this->myAisLines.size()!=0)
    {
        for(int i=0;i<this->myAisLines.size();i++)
        {
            this->myOccView->getContext()->Remove(this->myAisLines[i].aisLines,Standard_False);
        }
    }
    if(this->myAisPoints.size()!=0)
    {
        for(int i=0;i<this->myAisPoints.size();i++)
        {
            this->myOccView->getContext()->Remove(this->myAisPoints[i].aisPoints,Standard_False);
        }
    }
    this->myAisLines.clear();
    this->myAisPoints.clear();
    this->myOccView->Redraw();

    /*变量定义*/
    this->iterMax=iterMax;
    this->step=step;
    this->Thr=Thr;
    this->Probability=Probability;
//    int iterMax = 1000;     // 最大迭代次数
    int iter = 0;           // 当前迭代次数
//    double step = 0.02;     // 步长
    int count = 1;          // 计数器
//    double Thr=0.018;       // 阈值
    QVector3D axisStart(-0.3,-0.7,0.0);      //设定工作空间
    QVector3D axisLWH(1.3,1.4,1.0);


    Eigen::Matrix<double,4,4> TCP;
    QVector<Standard_Real> q;
    // 求解机器人正解
    if(currentRobot->myPathPoints.size())
    {
        q=currentRobot->myPathPoints[0].Q;
        TCP=currentRobot->forwardkinematic(q);
    }

    int cycleIndex,mul;
    if(currentRobot->myweldSeam.size()==0)
    {
        cycleIndex=currentRobot->myPathPoints.size()-1;
        mul=1;
    }
    else
    {
        cycleIndex=currentRobot->myPathPoints.size()/2;
        mul=2;
    }

    myPath.clear();
    myGOPath.clear();
    QElapsedTimer mstimer;
    mstimer.start();
    for(int i=0;i<cycleIndex;i++)  //相邻点做路径规划
    {
        iter=0;
        tempPath.clear();   // 清除路径信息
        tempGOPath.clear(); // 清除优化后的路径信息
        tempPathQ.clear();  // 清除路径点位正解信息
        tempPathQReverse.clear();

        QVector3D startPoint=currentRobot->myPathPoints[i*mul].position;
        QVector3D goalPoint=currentRobot->myPathPoints[i*mul+1].position;


        T myT;              // 构建树
        myT.x.append(startPoint.x());
        myT.y.append(startPoint.y());
        myT.z.append(startPoint.z());
        myT.pre.append(-1);
        myT.Q.append(q);
        while(iter<iterMax)
        {
            iter++;
            qDebug()<<"current iter="<<iter;
            /*在空间中随机采样*/
            QVector3D randCoor=samplePoint(goalPoint,axisStart,axisLWH);
//            drawAPoint(randCoor,Quantity_Color(0.0,1.0,1.0,Quantity_TOC_RGB));
            /*寻找树上最近点*/
            std::pair<QVector3D,int> result=findNearPoint(randCoor,myT);
            QVector3D nearCoor=result.first;
            int preIndex=result.second;
            /*按照指定步长生成新的扩展点*/
            QVector3D newCoor=expandPoint(nearCoor,randCoor,step);
//            qDebug()<<newCoor;
            /*碰撞检测*/
            bool robotFlag=isCollision(newCoor,TCP,preIndex,myT);
            if(robotFlag)
            {
//                qDebug()<<"isCollision:"<<"yes";
                drawAPoint(newCoor,Quantity_Color(0.0,1.0,0.0,Quantity_TOC_RGB));
                continue;
            }
//            qDebug()<<"isCollision:"<<"no";
            Handle(AIS_Point) tempAisPoint=drawAPoint(newCoor,Quantity_Color(0.0,0.0,1.0,Quantity_TOC_RGB));
            /*将新点插入树中*/
            count++;
            myT.x.append(newCoor.x());
            myT.y.append(newCoor.y());
            myT.z.append(newCoor.z());
            myT.pre.append(preIndex);
            drawALine(newCoor,QVector3D(myT.x[preIndex],myT.y[preIndex],myT.z[preIndex]),Quantity_Color(0.0,0.0,1.0,Quantity_TOC_RGB));
            if(newCoor.distanceToPoint(goalPoint)<Thr)
            {
                break;  //新点与目标点的距离小于设定的阈值，迭代结束
            }
        }
        if(iter==iterMax)
        {
//            qDebug()<<"defeat";
            iterLine->setText("路径规划失败");
            return;
        }
        iterLine->setText(QString::number(iter));
        /*寻找路径（路径回溯）*/
        int index=myT.pre.last();
        count=1;
        while(myT.pre[index]!=-1)
        {
            QVector3D newPoint(myT.x[index],myT.y[index],myT.z[index]);
            tempPath.append(newPoint); //将该点加入规划的路径中
            tempPathQReverse.append(myT.Q[index]);
            index=myT.pre[index];
            count++;
        }
        // 将初始点添加到myPath中
        QVector3D newPoint1(startPoint.x(),startPoint.y(),startPoint.z());
        tempPath.append(newPoint1);
        tempPathQReverse.append(myT.Q[0]);
        // 将目标点添加到myPath中
        QVector3D newPoint2(goalPoint.x(),goalPoint.y(),goalPoint.z());
        tempPath.insert(0,newPoint2);
        tempPathQReverse.insert(0,tempPathQReverse[0]);
        // 翻转tempPath
        tempPath=reverseVector(tempPath);

        // 翻转Q
        for(int n=tempPathQReverse.size()-1;n>=0;n--)
        {
            tempPathQ.append(tempPathQReverse[n]);
        }
        q=tempPathQ.last(); //下一段路径规划的起始关节角度

        tempGOPath=GreedyOptimize(tempPath,tempPathQ);

//        for(int k=0;k<tempGOPath.size();k++)
//        {
//            drawAPoint(tempGOPath[k],Quantity_Color(0.0,1.0,1.0,Quantity_TOC_RGB));
//        }

        if((i+1==currentRobot->myPathPoints.size()-1)||mul==2)
        {
            // 翻转tempPath（路径回溯为倒叙）同时将tempPath添加至myPath中
            for(int k=0;k<tempPath.size();k++)
            {
                myPath.append(tempPath[k]);
            }
            // 将tempGOPath添加至myPath中
            for(int k=0;k<tempGOPath.size();k++)
            {
                myGOPath.append(tempGOPath[k]);
            }
        }
        else
        {
            // 翻转tempPath（路径回溯为倒叙）同时将tempPath添加至myPath中
            for(int k=0;k<tempPath.size()-1;k++)
            {
                myPath.append(tempPath[k]);
            }
            // 将tempGOPath添加至myPath中
            for(int k=0;k<tempGOPath.size()-1;k++)
            {
                myGOPath.append(tempGOPath[k]);
            }
        }

    }
    timeLine->setText(QString::number((double)mstimer.nsecsElapsed()* 1e-9).append("s"));
    lengthLine->setText(QString::number(calWholeLength(myPath)).append("mm"));
    lengthPN->setText(QString::number(myPath.size()));
    lengthLine2->setText(QString::number(calWholeLength(myGOPath)).append("mm"));
    lengthPN2->setText(QString::number(myGOPath.size()));

    for(int i=0;i<myPath.size()-1;i++)
    {
        QVector3D sp(myPath[i].x(),myPath[i].y(),myPath[i].z());
        QVector3D ep(myPath[i+1].x(),myPath[i+1].y(),myPath[i+1].z());
        drawALine(sp,ep,Quantity_Color(1.0,0.0,0.0,Quantity_TOC_RGB));
    }
    for(int i=0;i<myGOPath.size()-1;i++)
    {
        QVector3D sp(myGOPath[i].x(),myGOPath[i].y(),myGOPath[i].z());
        QVector3D ep(myGOPath[i+1].x(),myGOPath[i+1].y(),myGOPath[i+1].z());
        drawALine(sp,ep,Quantity_Color(1.0,1.0,0.0,Quantity_TOC_RGB));
    }
    currentRobot->setGOPath(myGOPath); //返回路径

}

void PathPlanning::removePointsAndLines()
{
    for(int i=0;i<myAisPoints.size();i++)
    {
        myOccView->getContext()->Remove(myAisPoints[i].aisPoints,Standard_False);
    }
    for(int i=0;i<myAisLines.size();i++)
    {
        if(myAisLines[i].color!=Quantity_Color(1.0,1.0,0.0,Quantity_TOC_RGB))
            myOccView->getContext()->Remove(myAisLines[i].aisLines,Standard_False);
    }
    myOccView->Redraw();
    currentRobot->setGOPath(myGOPath); //返回路径

}

QVector3D PathPlanning::samplePoint(QVector3D goalPoint,QVector3D axisStart,QVector3D axisLWH)
{
    // 生成四个0到1之间的随机浮点数
    double rand1 = (double)qrand() / (RAND_MAX + 1.0);
    double rand2 = (double)qrand() / (RAND_MAX + 1.0);
    double rand3 = (double)qrand() / (RAND_MAX + 1.0);
    double rand4 = (double)qrand() / (RAND_MAX + 1.0);
    QVector3D randCoor;
    if(rand1<Probability)  //目标偏置概率
    {
        randCoor.setX(rand2*axisLWH.x()+axisStart.x());
        randCoor.setY(rand3*axisLWH.y()+axisStart.y());
        randCoor.setZ(rand4*axisLWH.z()+axisStart.z());
    }
    else
    {
        randCoor=goalPoint;
    }
    return randCoor;
}

std::pair<QVector3D,int> PathPlanning::findNearPoint(QVector3D randCoor,T myT)
{
    double tempDis=10000; //理论不可能超过的最大值
    QVector3D nearCoor;
    int index;
    for(int i=0;i<myT.x.size();i++)
    {
        nearCoor.setX(myT.x[i]);
        nearCoor.setY(myT.y[i]);
        nearCoor.setZ(myT.z[i]);
        double dis=nearCoor.distanceToPoint(randCoor);
        if(dis<tempDis)
        {
            tempDis=dis;
            index=i;
        }
    }
    nearCoor.setX(myT.x[index]);
    nearCoor.setY(myT.y[index]);
    nearCoor.setZ(myT.z[index]);
    int preIndex=index;
    return std::make_pair(nearCoor,preIndex);
}

QVector3D PathPlanning::expandPoint(QVector3D nearCoor,QVector3D randCoor,double step)
{
    QVector3D newCoor;
    double deltaX=randCoor.x()-nearCoor.x();
    double deltaY=randCoor.y()-nearCoor.y();
    double deltaZ=randCoor.z()-nearCoor.z();
    double r=sqrt(deltaX*deltaX+deltaY*deltaY+deltaZ*deltaZ);
    double fai=atan2(deltaY,deltaX);
    double theta=acos(deltaZ/r);
    double x=step*sin(theta)*cos(fai);
    double y=step*sin(theta)*sin(fai);
    double z=step*cos(theta);
    newCoor.setX(x+nearCoor.x());
    newCoor.setY(y+nearCoor.y());
    newCoor.setZ(z+nearCoor.z());
    return newCoor;
}

bool PathPlanning::isCollision(QVector3D newCoor,Eigen::Matrix<double,4,4> TCP,int preIndex,T& myT)
{
    // 根据newCoor更改TCP的位置，计算相应的逆解
    TCP(0,3)=newCoor.x();
    TCP(1,3)=newCoor.y();
    TCP(2,3)=newCoor.z();
    if(currentRobot->isHaveTool){
        Eigen::Matrix<double,4,4> toolT0=RelatedMath::occ2eigen(currentRobot->tool->T0);
        TCP=TCP*toolT0.inverse();
    }
    Eigen::Matrix<double,8,6> In=currentRobot->inverkinematic(TCP);
//    std::cout<<In;
    if(In.isZero()) //逆解不存在 直接返回true
    {
//        qDebug()<<"The robot is at a singularity";
        return true;
    }
    int index=RelatedMath::Find_the_nearest_inverse_solution(In,myT.Q[preIndex]); //与距离其最近的点计算逆解
//    qDebug()<<myT.Q[preIndex];
    QVector<Standard_Real> Q;
    for(int i=0;i<currentRobot->DOF;i++)
    {
        Q.append(In(index,i));
    }
//    qDebug()<<Q;
//    currentRobot->currentQ=Q;
//    currentRobot->dispLinks();


    gp_Trsf T=currentRobot->T0;
    BRepBuilderAPI_Transform myBRepTransformation(currentRobot->links[0],T);
    for(int i=0;i<currentRobot->DOF;i++)
    {
        T=T*rotz(Q[i]+currentRobot->theta[i])*transl(gp_Vec(0,0,currentRobot->d[i]))*transl(gp_Vec(currentRobot->a[i],0,0))*rotx(currentRobot->alpha[i]);
        BRepBuilderAPI_Transform myBRepTransformation(currentRobot->links[i+1],T);
       displinks[i+1]=new AIS_Shape(myBRepTransformation.Shape());
    }
    if(currentRobot->isHaveTool)
    {
        BRepBuilderAPI_Transform myBRepTransformation(currentRobot->tool->links[0],T);
        T=T*currentRobot->tool->T0;
        tooldisplink=new AIS_Shape(myBRepTransformation.Shape());
    }
    // 对末端执行器和工件/障碍物做碰撞检测
    if(currentRobot->equipment.size()!=0||myOccQt->currentExistModel.size()!=0)  //存在障碍物/工件
    {
        // 首先对末端执行器和工件/障碍物做碰撞检测
        if(currentRobot->isHaveTool)
        {
            // 对末端执行器和工件做碰撞检测
            for(int i=0;i<currentRobot->equipment.size();i++)
            {
                if(isSingleModelCollision(tooldisplink,currentRobot->equipment[i]->displinks[0]))
                {
//                    qDebug()<<"tool+equipment:"<<i;
                    return true;
                }
            }
            // 对末端执行器和障碍物做碰撞检测
            for(int i=0;i<myOccQt->currentExistModel.size();i++)
            {
                if(isSingleModelCollision(tooldisplink,myOccQt->currentExistModel[i].shape))
                {
//                    qDebug()<<"tool+model:"<<i;
                    return true;
                }
            }
        }
    }
    // 对机器人和工件/障碍物做碰撞检测
    // 对机器人和工件做碰撞检测
    for(int i=0;i<currentRobot->equipment.size();i++)
    {
        // 对每一个关节与工件做碰撞检测
        for(int j=2;j<=currentRobot->DOF;j++)
        {
            if(isSingleModelCollision(displinks[j],currentRobot->equipment[i]->displinks[0]))
            {
//                qDebug()<<"robot:"<<j<<"+equipment:"<<i;
                return true;
            }
        }
    }
    // 对末端执行器和障碍物做碰撞检测
    for(int i=0;i<myOccQt->currentExistModel.size();i++)
    {
        // 对每一个关节与工件做碰撞检测
        for(int j=2;j<=currentRobot->DOF;j++)
        {
            if(isSingleModelCollision(displinks[j],myOccQt->currentExistModel[i].shape))
            {
//                qDebug()<<"robot:"<<j<<"+model:"<<i;
                return true;
            }
        }

    }
    myT.Q.append(Q);
    return false;
}

bool PathPlanning::isSingleModelCollision(AIS_Shape *aisShap1,AIS_Shape *aisShap2)
{
    // 初始化碰撞检测器
    TopOpeBRep_ShapeIntersector intersector;
    intersector.InitIntersection(aisShap1->Shape(), aisShap2->Shape());
    if (intersector.MoreIntersection()) {
        return true;
//        std::cout << "Collision detected between shape1 and shape2" << std::endl;
    } else {
        return false;
//        std::cout << "No collision detected between shape1 and shape2" << std::endl;
    }
}

gp_Trsf PathPlanning::rotx(Standard_Real theta)
{
    gp_Trsf theTransFormation;
    gp_Ax1 axes(gp_Pnt(0,0,0),gp_Dir(1,0,0)); //以x为旋转轴
    theTransFormation.SetRotation(axes,theta);
    return theTransFormation;
}

gp_Trsf PathPlanning::rotz(Standard_Real theta)
{
    gp_Trsf theTransFormation;
    gp_Ax1 axes(gp_Pnt(0,0,0),gp_Dir(0,0,1)); //以z为旋转轴
    theTransFormation.SetRotation(axes,theta);
    return theTransFormation;
}

QVector<QVector3D> PathPlanning::reverseVector(QVector<QVector3D> vector)
{
    QVector<QVector3D> newVector;
    for(int i=vector.size()-1;i>=0;i--)
    {
        newVector.append(vector[i]);
    }
    return newVector;
}

gp_Trsf PathPlanning::transl(gp_Vec vec)
{
    gp_Trsf theTransFormation;
    theTransFormation.SetTranslation(vec);
    return theTransFormation;
}

Handle(AIS_Point) PathPlanning::drawAPoint(QVector3D point,Quantity_Color color)
{
    gp_Pnt thePnt(point.x(),point.y(),point.z());
    Handle(Geom_CartesianPoint) myGeomPoint=new Geom_CartesianPoint(thePnt);
    Handle(AIS_Point) myAISPoint=new AIS_Point(myGeomPoint);
    // 设置点的颜色为红色Aspect_TOM_BALL
//     //创建一个红色的颜色对象
//    Quantity_Color blueColor(1.0,0.0,0.0,Quantity_TOC_RGB); // RGB值和透明度
    // 创建一个Graphic3d_AspectMarker3d对象，表示红色的小球标记
    Handle(Prs3d_PointAspect) myMarker = new Prs3d_PointAspect(Aspect_TypeOfMarker::Aspect_TOM_BALL,color,1);
    // 设置点的标记样式
    myAISPoint->Attributes()->SetPointAspect(myMarker);
    myOccView->getContext()->Display(myAISPoint,Standard_True);
    AisPoints myPoint;
    myPoint.aisPoints=myAISPoint;
    myPoint.color=color;
    myAisPoints.append(myPoint);
    return myAISPoint;
}

void PathPlanning::drawALine(QVector3D startPoint,QVector3D endPoint,Quantity_Color color)
{
    gp_Pnt startP(startPoint.x(),startPoint.y(),startPoint.z());
    gp_Pnt endP(endPoint.x(),endPoint.y(),endPoint.z());
    // 通过gp_Pnt对象创建一个Geom_Point对象
    Handle(Geom_CartesianPoint) geomStartP = new Geom_CartesianPoint(startP);
    Handle(Geom_CartesianPoint) geomEndP = new Geom_CartesianPoint(endP);
    Handle(AIS_Line) tempLine=new AIS_Line(geomStartP,geomEndP);
    // 设置线段的颜色和线的粗细
    tempLine->SetColor(color);
    tempLine->SetWidth(3.0);
    AisLines myLine;
    myOccView->getContext()->Display(tempLine,Standard_True);
    myLine.aisLines=tempLine;
    myLine.color=color;
    myAisLines.append(myLine);
}

QVector<AisLines> PathPlanning::returnAisLine()
{
    return myAisLines;
}

QVector<AisPoints> PathPlanning::returnAisPoint()
{
    return myAisPoints;
}

void PathPlanning::setParameters()
{

//    if(this->myAisLines.size()!=0)
//    {
//        for(int i=0;i<this->myAisLines.size();i++)
//        {
//            this->myOccView->getContext()->Remove(this->myAisLines[i],Standard_False);
//        }
//    }
//    if(this->myAisPoints.size()!=0)
//    {
//        for(int i=0;i<this->myAisPoints.size();i++)
//        {
//            this->myOccView->getContext()->Remove(this->myAisPoints[i],Standard_False);
//        }
//    }
//    this->myAisLines.clear();
//    this->myAisPoints.clear();
//    this->myOccView->Redraw();
//    RRT(iterNum->value(),stepNum->value()/1000,thrNum->value()/1000,goalp->value()/100);
}

double PathPlanning::calWholeLength(QVector<QVector3D> path)
{
    double sum=0;
    for(int i=0;i<path.size()-1;i++)
    {
        sum=sum+path[i].distanceToPoint(path[i+1]);
    }
    return sum*1000; //返回路径单位为毫米
}

QVector<QVector3D> PathPlanning::GreedyOptimize(QVector<QVector3D> path,QVector<QVector<Standard_Real>> tempPathQ)
{
//  利用贪心思想对系列点位进行优化
//  1）连接目标点和初始点。
//  2）检测是否发生碰撞。
//  3）若是，表明从初始点到该点中间不能被省略，沿目标点往上回溯到上一级父节点（上一级父节点更新为新的目标点），
//     回到步骤1；若否，表明从初始点到该点中间的所有节点均可被省略，将该点添加到新的随机树中，并将该点更新为
//     新的初始点，目标点复位到最后一个节点，回到步骤1.
//  4）检测直到start更新至goal结束。

    QVector<QVector3D> GOPath; //优化后的路径
//    qDebug()<<path.size();
//    qDebug()<<tempPathQ.size();
    int startIndex=0;
    int goalIndex=path.size()-1;
    int detectTimes=goalIndex-startIndex; //检测次数
    GOPath.append(path[0]);               //添加初始位置
    // 求解机器人正解
    Eigen::Matrix<double,4,4> TCP;
    QVector<Standard_Real> q=tempPathQ[0];  //路径初始点的关节角度作为初始角度（主要使用的是姿态矩阵）
    TCP=currentRobot->forwardkinematic(q);
    while(detectTimes>0)
    {
        detectTimes--;
        QVector3D start=path[startIndex];
        QVector3D goal=path[goalIndex];

        QVector<QVector3D> testPoint=expandPoints(start,goal);
        // 碰撞检测
        bool feasible=false;
        for(int i=0;i<testPoint.size();i++)
        {
            if(isCollision(testPoint[i],TCP,tempPathQ[startIndex]))
            {
                feasible=true; //有碰撞的点
                break;
            }
        }

        if(feasible)
        {
            goalIndex--;    //若碰撞，index减1，继续向上探索父节点
            continue;
        }
        else
        {
            // 若未发生碰撞，表示找到一个最优节点，则从该节点往上的所有父节点均可省略，将该节点添加至路径中
            GOPath.append(goal);
            // 检测次数更位
            detectTimes=path.size()-1-goalIndex;
            // 将当前节点索引更新为新的树的起点
            startIndex=goalIndex;
            // 将终点索引复位
            goalIndex=path.size()-1;

        }
    }
    if(GOPath.last().distanceToPoint(path.last()))
    {
        GOPath.append(path.last());
    }
//    qDebug()<<GOPath.last();
//    qDebug()<<path.last();

    return GOPath;
}


bool PathPlanning::isCollision(QVector3D newCoor,Eigen::Matrix<double,4,4> TCP,QVector<Standard_Real> newQ)
{
    // 根据newCoor更改TCP的位置，计算相应的逆解
    TCP(0,3)=newCoor.x();
    TCP(1,3)=newCoor.y();
    TCP(2,3)=newCoor.z();

    if(currentRobot->isHaveTool){
        Eigen::Matrix<double,4,4> toolT0=RelatedMath::occ2eigen(currentRobot->tool->T0);
        TCP=TCP*toolT0.inverse();
    }
    Eigen::Matrix<double,8,6> In=currentRobot->inverkinematic(TCP);
//    std::cout<<In;
    if(In.isZero()) //逆解不存在 直接返回true
    {
//        qDebug()<<"The robot is at a singularity";
        return true;
    }
    int index=RelatedMath::Find_the_nearest_inverse_solution(In,newQ); //与距离其最近的点计算逆解

    QVector<Standard_Real> Q;
    for(int i=0;i<currentRobot->DOF;i++)
    {
        Q.append(In(index,i));
    }
    gp_Trsf T=currentRobot->T0;
    BRepBuilderAPI_Transform myBRepTransformation(currentRobot->links[0],T);
    for(int i=0;i<currentRobot->DOF;i++)
    {
        T=T*rotz(Q[i]+currentRobot->theta[i])*transl(gp_Vec(0,0,currentRobot->d[i]))*transl(gp_Vec(currentRobot->a[i],0,0))*rotx(currentRobot->alpha[i]);
        BRepBuilderAPI_Transform myBRepTransformation(currentRobot->links[i+1],T);
        displinks[i+1]=new AIS_Shape(myBRepTransformation.Shape());
    }
    if(currentRobot->isHaveTool)
    {
        BRepBuilderAPI_Transform myBRepTransformation(currentRobot->tool->links[0],T);
        T=T*currentRobot->tool->T0;
        tooldisplink=new AIS_Shape(myBRepTransformation.Shape());
    }
    // 对末端执行器和工件/障碍物做碰撞检测
    if(currentRobot->equipment.size()!=0||myOccQt->currentExistModel.size()!=0)  //存在障碍物/工件
    {
        // 首先对末端执行器和工件/障碍物做碰撞检测
        if(currentRobot->isHaveTool)
        {
            // 对末端执行器和工件做碰撞检测
            for(int i=0;i<currentRobot->equipment.size();i++)
            {
                if(isSingleModelCollision(tooldisplink,currentRobot->equipment[i]->displinks[0]))
                {
//                    qDebug()<<"tool+equipment:"<<i;
                    return true;
                }
            }
            // 对末端执行器和障碍物做碰撞检测
            for(int i=0;i<myOccQt->currentExistModel.size();i++)
            {
                if(isSingleModelCollision(tooldisplink,myOccQt->currentExistModel[i].shape))
                {
//                    qDebug()<<"tool+model:"<<i;
                    return true;
                }
            }
        }
    }
    // 对机器人和工件/障碍物做碰撞检测
    // 对机器人和工件做碰撞检测
    for(int i=0;i<currentRobot->equipment.size();i++)
    {
        // 对每一个关节与工件做碰撞检测
        for(int j=2;j<=currentRobot->DOF;j++)
        {
            if(isSingleModelCollision(displinks[j],currentRobot->equipment[i]->displinks[0]))
            {
//                qDebug()<<"robot:"<<j<<"+equipment:"<<i;
                return true;
            }
        }
    }
    // 对末端执行器和障碍物做碰撞检测
    for(int i=0;i<myOccQt->currentExistModel.size();i++)
    {
        // 对每一个关节与工件做碰撞检测
        for(int j=2;j<=currentRobot->DOF;j++)
        {
            if(isSingleModelCollision(displinks[j],myOccQt->currentExistModel[i].shape))
            {
//                qDebug()<<"robot:"<<j<<"+model:"<<i;
                return true;
            }
        }

    }
    return false;
}
//! 路径优化中的扩展点集
QVector<QVector3D> PathPlanning::expandPoints(QVector3D startCoor,QVector3D goalCoor)
{
    QVector<QVector3D> points;
    QVector3D newCoor;
    double deltaX=goalCoor.x()-startCoor.x();
    double deltaY=goalCoor.y()-startCoor.y();
    double deltaZ=goalCoor.z()-startCoor.z();
    double r=sqrt(deltaX*deltaX+deltaY*deltaY+deltaZ*deltaZ);
    double fai=atan2(deltaY,deltaX);
    double theta=acos(deltaZ/r);
    double x,y,z;
    int n=1;
    x=n*step*0.8*sin(theta)*cos(fai);
    y=n*step*sin(theta)*sin(fai);
    z=n*step*cos(theta);
    newCoor.setX(x+startCoor.x());
    newCoor.setY(y+startCoor.y());
    newCoor.setZ(z+startCoor.z());

    while(startCoor.distanceToPoint(goalCoor)>newCoor.distanceToPoint(goalCoor))
    {
        points.append(newCoor);
//        drawAPoint(newCoor,Quantity_Color(1.0,1.0,1.0,Quantity_TOC_RGB));
        n++;
        x=n*step*sin(theta)*cos(fai);
        y=n*step*sin(theta)*sin(fai);
        z=n*step*cos(theta);
        newCoor.setX(x+startCoor.x());
        newCoor.setY(y+startCoor.y());
        newCoor.setZ(z+startCoor.z());
    }


    return points;
}

void PathPlanning::RRT_test(int iterMax,double step,double Thr,double Probability)
{
    int maxNum=200;   //总实验次数
    int sumIter=0;
    double sumTime=0;
    double sumBeforeLength=0;
    double sumafterLength=0;
    double sumBeforePathNum=0;
    double sumafterPathNum=0;
    int defeatTime=0;

    for(int num=0;num<maxNum;num++)
    {
        qDebug()<<"current num="<<num;
        /*变量定义*/
        this->iterMax=iterMax;
        this->step=step;
        this->Thr=Thr;
        this->Probability=Probability;
    //    int iterMax = 1000;     // 最大迭代次数
        int iter = 0;           // 当前迭代次数
    //    double step = 0.02;     // 步长
        int count = 1;          // 计数器
    //    double Thr=0.018;       // 阈值
        QVector3D axisStart(-0.3,-0.7,0.0);      //设定工作空间
        QVector3D axisLWH(1.3,1.4,1.0);
        Eigen::Matrix<double,4,4> TCP;
        QVector<Standard_Real> q;
        // 求解机器人正解
        if(currentRobot->myPathPoints.size())
        {
            q=currentRobot->myPathPoints[0].Q;
            TCP=currentRobot->forwardkinematic(q);
        }

        int cycleIndex,mul;
        if(currentRobot->myweldSeam.size()==0)
        {
            cycleIndex=currentRobot->myPathPoints.size()-1;
            mul=1;
        }
        else
        {
            cycleIndex=currentRobot->myPathPoints.size()/2;
            mul=2;
        }

        myPath.clear();
        myGOPath.clear();
        QElapsedTimer mstimer;
        mstimer.start();
        int tempdefeat=defeatTime;
        for(int i=0;i<cycleIndex;i++)  //相邻点做路径规划
        {
            iter=0;
            tempPath.clear();   // 清除路径信息
            tempGOPath.clear(); // 清除优化后的路径信息
            tempPathQ.clear();  // 清除路径点位正解信息
            tempPathQReverse.clear();

            QVector3D startPoint=currentRobot->myPathPoints[i*mul].position;
            QVector3D goalPoint=currentRobot->myPathPoints[i*mul+1].position;


            T myT;              // 构建树
            myT.x.append(startPoint.x());
            myT.y.append(startPoint.y());
            myT.z.append(startPoint.z());
            myT.pre.append(-1);
            myT.Q.append(q);
            while(iter<iterMax)
            {
                iter++;
//                qDebug()<<"current iter="<<iter;
                /*在空间中随机采样*/
                QVector3D randCoor=samplePoint(goalPoint,axisStart,axisLWH);
    //            drawAPoint(randCoor,Quantity_Color(0.0,1.0,1.0,Quantity_TOC_RGB));
                /*寻找树上最近点*/
                std::pair<QVector3D,int> result=findNearPoint(randCoor,myT);
                QVector3D nearCoor=result.first;
                int preIndex=result.second;
                /*按照指定步长生成新的扩展点*/
                QVector3D newCoor=expandPoint(nearCoor,randCoor,step);
    //            qDebug()<<newCoor;
                /*碰撞检测*/
                bool robotFlag=isCollision(newCoor,TCP,preIndex,myT);
                if(robotFlag)
                {
    //                qDebug()<<"isCollision:"<<"yes";
    //                drawAPoint(newCoor,Quantity_Color(0.0,1.0,0.0,Quantity_TOC_RGB));
                    continue;
                }
    //            qDebug()<<"isCollision:"<<"no";
    //            Handle(AIS_Point) tempAisPoint=drawAPoint(newCoor,Quantity_Color(0.0,0.0,1.0,Quantity_TOC_RGB));
                /*将新点插入树中*/
                count++;
                myT.x.append(newCoor.x());
                myT.y.append(newCoor.y());
                myT.z.append(newCoor.z());
                myT.pre.append(preIndex);
    //            drawALine(newCoor,QVector3D(myT.x[preIndex],myT.y[preIndex],myT.z[preIndex]),Quantity_Color(0.0,0.0,1.0,Quantity_TOC_RGB));
                if(newCoor.distanceToPoint(goalPoint)<Thr)
                {
                    break;  //新点与目标点的距离小于设定的阈值，迭代结束
                }
            }
            if(iter==iterMax)
            {
    //            qDebug()<<"defeat";
                iterLine->setText("路径规划失败");
                defeatTime++;
                break;
            }
            iterLine->setText(QString::number(iter));
            /*寻找路径（路径回溯）*/
            int index=myT.pre.last();
            count=1;
            while(myT.pre[index]!=-1)
            {
                QVector3D newPoint(myT.x[index],myT.y[index],myT.z[index]);
                tempPath.append(newPoint); //将该点加入规划的路径中
                tempPathQReverse.append(myT.Q[index]);
                index=myT.pre[index];
                count++;
            }
            // 将初始点添加到myPath中
            QVector3D newPoint1(startPoint.x(),startPoint.y(),startPoint.z());
            tempPath.append(newPoint1);
            tempPathQReverse.append(myT.Q[0]);
            // 将目标点添加到myPath中
            QVector3D newPoint2(goalPoint.x(),goalPoint.y(),goalPoint.z());
            tempPath.insert(0,newPoint2);
            tempPathQReverse.insert(0,tempPathQReverse[0]);
            // 翻转tempPath
            tempPath=reverseVector(tempPath);

            // 翻转Q
            for(int n=tempPathQReverse.size()-1;n>=0;n--)
            {
                tempPathQ.append(tempPathQReverse[n]);
            }
            q=tempPathQ.last(); //下一段路径规划的起始关节角度

            tempGOPath=GreedyOptimize(tempPath,tempPathQ);

    //        for(int k=0;k<tempGOPath.size();k++)
    //        {
    //            drawAPoint(tempGOPath[k],Quantity_Color(0.0,1.0,1.0,Quantity_TOC_RGB));
    //        }

            if((i+1==currentRobot->myPathPoints.size()-1)||mul==2)
            {
                // 翻转tempPath（路径回溯为倒叙）同时将tempPath添加至myPath中
                for(int k=0;k<tempPath.size();k++)
                {
                    myPath.append(tempPath[k]);
                }
                // 将tempGOPath添加至myPath中
                for(int k=0;k<tempGOPath.size();k++)
                {
                    myGOPath.append(tempGOPath[k]);
                }
            }
            else
            {
                // 翻转tempPath（路径回溯为倒叙）同时将tempPath添加至myPath中
                for(int k=0;k<tempPath.size()-1;k++)
                {
                    myPath.append(tempPath[k]);
                }
                // 将tempGOPath添加至myPath中
                for(int k=0;k<tempGOPath.size()-1;k++)
                {
                    myGOPath.append(tempGOPath[k]);
                }
            }
        sumIter=sumIter+iter;
        }

//        qDebug()<<"time:"<<QString::number((double)mstimer.nsecsElapsed()* 1e-9).append("s");
//        qDebug()<<"beforeLength:"<<QString::number(calWholeLength(myPath)).append("mm");
//        qDebug()<<"beforeNumber:"<<QString::number(myPath.size());
//        qDebug()<<"afterLength:"<<QString::number(calWholeLength(myGOPath)).append("mm");
//        qDebug()<<"afterNumber:"<<QString::number(myGOPath.size());
        if(defeatTime==tempdefeat+1) continue;
        sumTime=sumTime+(double)mstimer.nsecsElapsed()* 1e-9;
        sumBeforeLength=sumBeforeLength+calWholeLength(myPath);
        sumafterLength=sumafterLength+calWholeLength(myGOPath);
        sumBeforePathNum=sumBeforePathNum+myPath.size();
        sumafterPathNum=sumafterPathNum+myGOPath.size();

    }

    qDebug()<<"maxNum"<<maxNum;
    qDebug()<<"defeatTime"<<defeatTime;
    qDebug()<<"EIter"<<QString::number(sumIter/(maxNum-defeatTime));
    qDebug()<<"Etime:"<<QString::number(sumTime/(maxNum-defeatTime)).append("s");
    qDebug()<<"EbeforeLength:"<<QString::number(sumBeforeLength/(maxNum-defeatTime)).append("mm");
    qDebug()<<"EbeforeNumber:"<<QString::number(sumBeforePathNum/(maxNum-defeatTime));
    qDebug()<<"EafterLength:"<<QString::number(sumafterLength/(maxNum-defeatTime)).append("mm");
    qDebug()<<"EafterNumber:"<<QString::number(sumafterPathNum/(maxNum-defeatTime));


//    timeLine->setText(QString::number((double)mstimer.nsecsElapsed()* 1e-9).append("s"));
//    lengthLine->setText(QString::number(calWholeLength(myPath)).append("mm"));
//    lengthPN->setText(QString::number(myPath.size()));
//    lengthLine2->setText(QString::number(calWholeLength(myGOPath)).append("mm"));
//    lengthPN2->setText(QString::number(myGOPath.size()));

//    for(int i=0;i<myPath.size()-1;i++)
//    {
//        QVector3D sp(myPath[i].x(),myPath[i].y(),myPath[i].z());
//        QVector3D ep(myPath[i+1].x(),myPath[i+1].y(),myPath[i+1].z());
//        drawALine(sp,ep,Quantity_Color(1.0,0.0,0.0,Quantity_TOC_RGB));
//    }
//    for(int i=0;i<myGOPath.size()-1;i++)
//    {
//        QVector3D sp(myGOPath[i].x(),myGOPath[i].y(),myGOPath[i].z());
//        QVector3D ep(myGOPath[i+1].x(),myGOPath[i+1].y(),myGOPath[i+1].z());
//        drawALine(sp,ep,Quantity_Color(1.0,1.0,0.0,Quantity_TOC_RGB));
//    }
//    currentRobot->setGOPath(myGOPath); //返回路径
}
