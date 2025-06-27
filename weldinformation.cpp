#pragma execution_character_set("utf-8")
#include "weldinformation.h"
#include "ui_weldinformation.h"
#include <QMenu>
#include <QMenuBar>
#include <QDateTime>
#include <QTimer>
#include <QMessageBox>
#include <Geom_CartesianPoint.hxx>
#include <Prs3d_PointAspect.hxx>
#include <Prs3d_LineAspect.hxx>
WeldInformation::WeldInformation(QWidget *parent,robot* currentRobot,OccView* occView) :
    QMainWindow(parent),
    ui(new Ui::WeldInformation)
{
    ui->setupUi(this);
    setWindowTitle("焊接信息设计");
    QMenuBar *bar= menuBar();
    setMenuBar(bar);
    QMenu *readMenu=bar->addMenu("Read");
    QMenu *writeMenu=bar->addMenu("Write");
    QMenu *deleteMenu=bar->addMenu("delete");
    QAction *readAction1 = readMenu->addAction("读取焊接信息");
    QAction *writeAction1 = writeMenu->addAction("写入焊接信息");
    QAction *deleteAction1 = deleteMenu->addAction("删除焊接信息");
    this->currentRobot=currentRobot;
    this->myOccView=occView;
    if(currentRobot==nullptr) return;
    init();
    void(QComboBox:: *cbsingle)(const QString &)=&QComboBox::currentIndexChanged;
    connect(ui->comboBox,cbsingle,this,&WeldInformation::comboxTextChanged);
    connect(writeAction1,&QAction::triggered,this,&WeldInformation::writeWeldInfo);
    connect(readAction1,&QAction::triggered,this,&WeldInformation::readWeldInfo);
    connect(deleteAction1,&QAction::triggered,this,&WeldInformation::deleteWeldInfo);
    connect(ui->pushButton,&QPushButton::clicked,this,[=](){
        creatWeldSeam();
        ui->tableWidget->insertRow(ui->tableWidget->rowCount()); // 插入新行
        QTableWidgetItem *item1 = new QTableWidgetItem(QString::number(ui->tableWidget->rowCount()));
        QTableWidgetItem *item2 = new QTableWidgetItem(ui->startPoint->currentText());
        QTableWidgetItem *item3 = new QTableWidgetItem(ui->endPoint->currentText());
        item1->setTextAlignment(Qt::AlignCenter);
        item2->setTextAlignment(Qt::AlignCenter);
        item3->setTextAlignment(Qt::AlignCenter);
        ui->tableWidget->setItem(ui->tableWidget->rowCount()-1, 0, item1);
        ui->tableWidget->setItem(ui->tableWidget->rowCount()-1, 1, item2);
        ui->tableWidget->setItem(ui->tableWidget->rowCount()-1, 2, item3);
    });
    connection=connect(myOccView,&OccView::selectionChanged,[=](){
        std::cout << "Current objects: " << std::endl;
        selectObjNum=0;
        for(myOccView->getContext()->InitSelected();myOccView->getContext()->MoreSelected();myOccView->getContext()->NextSelected())
        {
            selectObjNum++;
        }
        if(selectObjNum>1) return;
        for(myOccView->getContext()->InitSelected();myOccView->getContext()->MoreSelected();myOccView->getContext()->NextSelected())
        {
            Handle(AIS_InteractiveObject) currentObj = myOccView->getContext()->SelectedInteractive();
            qDebug()<<currentObj->Type();
            if(!currentObj.IsNull())
            {
                if(currentObj->IsKind(STANDARD_TYPE(AIS_Point)))
                {
                    Handle(AIS_Point) selectedPoint = Handle(AIS_Point)::DownCast(currentObj);
                    int pointId = allPointMap.value(ui->comboBox->currentText()).key(selectedPoint);
                    if(currentSelectPoint==0) //选择起点
                    {
                        QMap<QString,QMap<int,Handle(AIS_Point)>>::const_iterator it;
                        for(it=allPointMap.constBegin();it!=allPointMap.constEnd();++it)
                        {
                            if(it.key()==ui->comboBox->currentText())
                            {
                                QMap<int,Handle(AIS_Point)>::const_iterator itt;
                                for(itt=it.value().constBegin();itt!=it.value().constEnd();++itt)
                                {
                                    myOccView->getContext()->Remove(itt.value(),Standard_False);
                                    Quantity_Color blueColor(0.0,0.0,1.0,Quantity_TOC_RGB);
                                    Handle(Prs3d_PointAspect) myMaker=new Prs3d_PointAspect(Aspect_TypeOfMarker::Aspect_TOM_BALL,blueColor,2);
                                    itt.value()->Attributes()->SetPointAspect(myMaker);
                                    myOccView->getContext()->Display(itt.value(),Standard_False);
                                }
                            }
                        }
                        if(!tempLine.IsNull()) myOccView->getContext()->Remove(tempLine,Standard_False);
                        myOccView->Redraw();
                        startPointIndex=pointId;
                        qDebug()<<"startPoint:"<<startPointIndex;
                        ui->startPoint->setCurrentIndex(pointId-1);
                        myOccView->getContext()->Remove(selectedPoint,Standard_True);
                        Quantity_Color redColor(1.0,0.0,0.0,Quantity_TOC_RGB);
                        Handle(Prs3d_PointAspect) myMaker=new Prs3d_PointAspect(Aspect_TypeOfMarker::Aspect_TOM_BALL,redColor,2);
                        selectedPoint->Attributes()->SetPointAspect(myMaker);
                        myOccView->getContext()->Display(selectedPoint,Standard_True);
                        currentSelectPoint++;
                    }
                    else if(currentSelectPoint==1) //选择终点
                    {
                        endPointIndex=pointId;
                        qDebug()<<"endPoint:"<<endPointIndex;
                        ui->endPoint->setCurrentIndex(pointId-1);
                        myOccView->getContext()->Remove(selectedPoint,Standard_True);
                        Quantity_Color redColor(1.0,0.0,0.0,Quantity_TOC_RGB);
                        Handle(Prs3d_PointAspect) myMaker=new Prs3d_PointAspect(Aspect_TypeOfMarker::Aspect_TOM_BALL,redColor,2);
                        selectedPoint->Attributes()->SetPointAspect(myMaker);
                        myOccView->getContext()->Display(selectedPoint,Standard_True);
                        currentSelectPoint=0;
                        int equipmentIndex=0;
                        for(int i=0;i<currentRobot->equipment.size();i++)
                        {
                            if(ui->comboBox->currentText()==currentRobot->equipment[i]->robotName)
                                equipmentIndex=i;
                        }
                        QVector<cartesianPoint> allPoint=ptextractMap.value(ui->comboBox->currentText())->getPoint();
                        gp_Pnt startP(allPoint[startPointIndex-1].x/1000,allPoint[startPointIndex-1].y/1000,allPoint[startPointIndex-1].z/1000);
                        gp_Pnt endP(allPoint[endPointIndex-1].x/1000,allPoint[endPointIndex-1].y/1000,allPoint[endPointIndex-1].z/1000);
                        startP.Transform(currentRobot->equipment[equipmentIndex]->T0);
                        endP.Transform(currentRobot->equipment[equipmentIndex]->T0);
                        Handle(Geom_CartesianPoint) geomStartP = new Geom_CartesianPoint(startP);
                        Handle(Geom_CartesianPoint) geomEndP = new Geom_CartesianPoint(endP);
                        tempLine=new AIS_Line(geomStartP,geomEndP);
                        tempLine->SetColor(Quantity_NOC_RED);
                        tempLine->SetWidth(3.0);
                        myOccView->getContext()->Display(tempLine,Standard_True);
                    }
                    break;
                }
            }
        }
    });
    mytimer=new QTimer();
    mytimer->start(1000);
}
WeldInformation::~WeldInformation()
{
    delete ui;
}
void WeldInformation::init()
{
    for(int i=0;i<currentRobot->equipment.size();i++)
    {
        if(currentRobot->equipment[i]->modelFileType=="stl") continue;
        ui->comboBox->addItem(currentRobot->equipment[i]->robotName);
        PTExtract* myPTExtract=new PTExtract(currentRobot->equipment[i]->filePath+"/step/link0.STEP");
        ptextractMap.insert(currentRobot->equipment[i]->robotName,myPTExtract);
    }
    QVector<cartesianPoint> point=ptextractMap.value(currentRobot->equipment[0]->robotName)->getPoint();
    for(int i=0;i<point.size();i++)
    {
        gp_Pnt myPoint(point[i].x/1000,point[i].y/1000,point[i].z/1000);
        createAndDisplayPoint(myPoint,0);
        ui->startPoint->addItem(QString("点").append(QString::number(currentPointId)));
        ui->endPoint->addItem(QString("点").append(QString::number(currentPointId)));
    }
    myOccView->Redraw();
    allPointMap.insert(currentRobot->equipment[0]->robotName,pointIdMap);
    pointIdMap.clear();
    currentPointId=0;
    int equipmentIndex=0;
    for(int i=0;i<currentRobot->equipment.size();i++)
    {
        if(ui->comboBox->currentText()==currentRobot->equipment[i]->robotName)
            equipmentIndex=i;
    }
    for(int i=0;i<currentRobot->equipment[equipmentIndex]->myweldSeam.size();i++)
    {
        ui->tableWidget->insertRow(ui->tableWidget->rowCount()); // 插入新行
        QTableWidgetItem *item1 = new QTableWidgetItem(QString::number(ui->tableWidget->rowCount()));
        QTableWidgetItem *item2 = new QTableWidgetItem("点"+QString::number(currentRobot->equipment[equipmentIndex]->myweldSeam[i].startPointIndex));
        QTableWidgetItem *item3 = new QTableWidgetItem("点"+QString::number(currentRobot->equipment[equipmentIndex]->myweldSeam[i].endPointIndex));
        item1->setTextAlignment(Qt::AlignCenter);
        item2->setTextAlignment(Qt::AlignCenter);
        item3->setTextAlignment(Qt::AlignCenter);
        ui->tableWidget->setItem(ui->tableWidget->rowCount()-1, 0, item1);
        ui->tableWidget->setItem(ui->tableWidget->rowCount()-1, 1, item2);
        ui->tableWidget->setItem(ui->tableWidget->rowCount()-1, 2, item3);
    }
}
void WeldInformation::createAndDisplayPoint(const gp_Pnt &thePnt,const int equipmentIndex)
{
    Handle(Geom_CartesianPoint) myGeomPoint=new Geom_CartesianPoint(thePnt);
    Handle(AIS_Point) myAISPoint=new AIS_Point(myGeomPoint);
    myAISPoint->setLocalTransformation(new TopLoc_Datum3D(currentRobot->equipment[equipmentIndex]->T0));
    Quantity_Color blueColor(0.0,0.0,1.0,Quantity_TOC_RGB); // RGB值和透明度
    Handle(Prs3d_PointAspect) myMarker = new Prs3d_PointAspect(Aspect_TypeOfMarker::Aspect_TOM_BALL,blueColor,2);
    myAISPoint->Attributes()->SetPointAspect(myMarker);
    myOccView->getContext()->Display(myAISPoint,Standard_False);
    currentPointId++; //增加ID
    pointIdMap.insert(currentPointId,myAISPoint);
}
void WeldInformation::comboxTextChanged(const QString& text)
{
    currentSelectPoint=0;    // 重置选点
    myOccView->getContext()->Remove(tempLine,Standard_True);// 清除暂时的焊缝线
    ui->tableWidget->setRowCount(0); // 清除表格终点内容
    ui->startPoint->clear(); // 清空焊缝起点、终点的conboBox内容
    ui->endPoint->clear();
    int equipmentIndex=0;
    for(int i=0;i<currentRobot->equipment.size();i++)
    {
        if(ui->comboBox->currentText()==currentRobot->equipment[i]->robotName)
            equipmentIndex=i;
    }
    for(int i=0;i<currentRobot->equipment[equipmentIndex]->myweldSeam.size();i++)
    {
        ui->tableWidget->insertRow(ui->tableWidget->rowCount()); // 插入新行
        QTableWidgetItem *item1 = new QTableWidgetItem(QString::number(ui->tableWidget->rowCount()));
        QTableWidgetItem *item2 = new QTableWidgetItem("点"+QString::number(currentRobot->equipment[equipmentIndex]->myweldSeam[i].startPointIndex));
        QTableWidgetItem *item3 = new QTableWidgetItem("点"+QString::number(currentRobot->equipment[equipmentIndex]->myweldSeam[i].endPointIndex));
        item1->setTextAlignment(Qt::AlignCenter);
        item2->setTextAlignment(Qt::AlignCenter);
        item3->setTextAlignment(Qt::AlignCenter);
        ui->tableWidget->setItem(ui->tableWidget->rowCount()-1, 0, item1);
        ui->tableWidget->setItem(ui->tableWidget->rowCount()-1, 1, item2);
        ui->tableWidget->setItem(ui->tableWidget->rowCount()-1, 2, item3);
    }
    if(currentRobot->equipment[equipmentIndex]->myweldTaskInfo.size())
    {
        weldTaskInfo myWeldTaskInfo=currentRobot->equipment[equipmentIndex]->myweldTaskInfo[0];
        ui->lineEdit_name->setText(myWeldTaskInfo.id);
        ui->lineEdit_author->setText(myWeldTaskInfo.author);
        ui->lineEdit_time->setText(myWeldTaskInfo.time);
        ui->lineEdit_current->setText(myWeldTaskInfo.current);
        ui->lineEdit_voltage->setText(myWeldTaskInfo.voltage);
        ui->lineEdit_V->setText(myWeldTaskInfo.weldSpeed);
        ui->lineEdit_equipmentM->setText(myWeldTaskInfo.workpieceM);
        ui->lineEdit_electrodeM->setText(myWeldTaskInfo.electrodeM);
    }
    if(allPointMap.contains(text))  //点位已经生成过，但是被隐藏了
    {
        QMap<QString,QMap<int,Handle(AIS_Point)>>::const_iterator it;
        for(it=allPointMap.constBegin();it!=allPointMap.constEnd();++it)
        {
            if(it.key()==text)
            {
                QMap<int,Handle(AIS_Point)>::const_iterator itt;
                for(itt=it.value().constBegin();itt!=it.value().constEnd();++itt)
                {
                    myOccView->getContext()->Display(itt.value(),Standard_False);
                    ui->startPoint->addItem(QString("点").append(QString::number(itt.key())));
                    ui->endPoint->addItem(QString("点").append(QString::number(itt.key())));
                }
            }
        }
        hiddenPoint();
        myOccView->Redraw(); //重新绘制
        return;
    }
    QVector<cartesianPoint> point=ptextractMap.value(text)->getPoint();
    for(int i=0;i<point.size();i++)
    {
        gp_Pnt myPoint(point[i].x/1000,point[i].y/1000,point[i].z/1000);
        createAndDisplayPoint(myPoint,equipmentIndex);
        ui->startPoint->addItem(QString("点").append(QString::number(currentPointId)));
        ui->endPoint->addItem(QString("点").append(QString::number(currentPointId)));
    }
    allPointMap.insert(currentRobot->equipment[equipmentIndex]->robotName,pointIdMap);
    pointIdMap.clear();
    currentPointId=0;
    hiddenPoint();
    myOccView->Redraw();
}
void WeldInformation::hiddenPoint()
{
    QMap<QString,QMap<int,Handle(AIS_Point)>>::const_iterator it;
    for(it=allPointMap.constBegin();it!=allPointMap.constEnd();++it)
    {
        if(it.key()!=ui->comboBox->currentText())
        {
            QMap<int,Handle(AIS_Point)>::const_iterator itt;
            for(itt=it.value().constBegin();itt!=it.value().constEnd();++itt)
            {
                myOccView->getContext()->Remove(itt.value(),Standard_False);
            }
        }
    }
}
void WeldInformation::creatWeldSeam()
{
    myOccView->getContext()->Remove(tempLine,Standard_True);
    weldSeam myWeldSeam;
    myWeldSeam.fromWhichEquipment = ui->comboBox->currentText();
    myWeldSeam.startPointIndex=startPointIndex;
    myWeldSeam.endPointIndex=endPointIndex;
    QVector<cartesianPoint> allPoint=ptextractMap.value(myWeldSeam.fromWhichEquipment)->getPoint();
    myWeldSeam.startPointStepIndex=allPoint[startPointIndex-1].point_Id+1;
    myWeldSeam.endPointStepIndex=allPoint[endPointIndex-1].point_Id+1;
    myWeldSeam.startPointPos=QVector3D(allPoint[startPointIndex-1].x,allPoint[startPointIndex-1].y,allPoint[startPointIndex-1].z);
    myWeldSeam.endPointPos=QVector3D(allPoint[endPointIndex-1].x,allPoint[endPointIndex-1].y,allPoint[endPointIndex-1].z);
    myWeldSeam.aisStartPoint=allPointMap.value(myWeldSeam.fromWhichEquipment).value(startPointIndex); //绝对位置
    myWeldSeam.aisEndPoint=allPointMap.value(myWeldSeam.fromWhichEquipment).value(endPointIndex);
    int equipmentIndex=0;
    for(int i=0;i<currentRobot->equipment.size();i++)
    {
        if(ui->comboBox->currentText()==currentRobot->equipment[i]->robotName)
            equipmentIndex=i;
    }
    gp_Pnt startP(myWeldSeam.startPointPos.x()/1000,myWeldSeam.startPointPos.y()/1000,myWeldSeam.startPointPos.z()/1000);
    gp_Pnt endP(myWeldSeam.endPointPos.x()/1000,myWeldSeam.endPointPos.y()/1000,myWeldSeam.endPointPos.z()/1000);
    startP.Transform(currentRobot->equipment[equipmentIndex]->T0);
    endP.Transform(currentRobot->equipment[equipmentIndex]->T0);
    Handle(Geom_CartesianPoint) geomStartP = new Geom_CartesianPoint(startP);
    Handle(Geom_CartesianPoint) geomEndP = new Geom_CartesianPoint(endP);
    Handle(AIS_Line) myLine=new AIS_Line(geomStartP,geomEndP);
    myWeldSeam.globalStartPointPos=QVector3D(geomStartP->X(),geomStartP->Y(),geomStartP->Z());
    myWeldSeam.globalEndPointPos=QVector3D(geomEndP->X(),geomEndP->Y(),geomEndP->Z());
    myWeldSeam.jointType=ui->joint->currentText();
    myLine->SetColor(Quantity_NOC_RED);
    myLine->SetWidth(3.0);
    myOccView->getContext()->Display(myLine,Standard_True);
    myWeldSeam.aisLine=myLine;
    allWeldSeam.append(myWeldSeam);
    currentRobot->setWeldSeam(myWeldSeam);
    currentRobot->equipment[equipmentIndex]->setWeldSeam(myWeldSeam); //向工件/主界面添加焊缝信息
}
void WeldInformation::onUpdateTime()
{
    QString str = QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss");
    ui->lineEdit_time->setText(str);
}
void WeldInformation::writeWeldInfo()
{
    PTExtract* temp=ptextractMap.value(ui->comboBox->currentText());
    int entityNum=temp->entityNum;
    int entityNum1=temp->entityNum;
    QVector<QString> myWeldEntity;
    QString weldTask=QString("#")\
            .append(QString::number(++entityNum1))\
            .append(" = WELDTASK")\
            .append("(")\
            .append("#");
    weldTask.append(QString::number(++entityNum1))\
            .append(", #");
    weldTask.append(QString::number(++entityNum1))\
            .append(", #");
    weldTask.append(QString::number(++entityNum1));
    if(currentRobot->equipment[ui->comboBox->currentIndex()]->myweldSeam.size())
    {
        weldTask.append(",");
        weldTask.append("(");
        for(int i=0;i<currentRobot->equipment[ui->comboBox->currentIndex()]->myweldSeam.size();i++)
        {
            weldTask.append("#").append(QString::number(++entityNum1)).append(",");
        }
        weldTask.chop(1);
    }
    weldTask.append("));");
    qDebug()<<weldTask;
    entityNum1=entityNum+1;
    QString managementInfo=QString("#")\
            .append(QString::number(++entityNum1))\
            .append(" = MANAGEMENT_INFO")\
            .append("(");
    managementInfo.append("\'").append(ui->lineEdit_name->text()).append("\'").append(",");
    managementInfo.append("\'").append(ui->lineEdit_author->text()).append("\'").append(",");
    managementInfo.append("\'").append(QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss")).append("\'").append(");");
    qDebug()<<managementInfo;
    entityNum1=entityNum+2;
    QString weldParameter=QString("#")\
            .append(QString::number(++entityNum1))\
            .append(" = WELD_PARAMETER")\
            .append("(");
    weldParameter.append("\'").append(ui->lineEdit_current->text()).append("\'").append(",");
    weldParameter.append("\'").append(ui->lineEdit_voltage->text()).append("\'").append(",");
    weldParameter.append("\'").append(ui->lineEdit_V->text()).append("\'").append(");");
    entityNum1=entityNum+3;
    QString materials=QString("#")\
            .append(QString::number(++entityNum1))\
            .append(" = MATERIALS")\
            .append("(");
    materials.append("\'").append(ui->lineEdit_equipmentM->text()).append("\'").append(",");
    materials.append("\'").append(ui->lineEdit_electrodeM->text()).append("\'").append(");");
    entityNum1=entityNum+4;
    QVector<QString> weldSeam;
    for(int i=0;i<currentRobot->equipment[ui->comboBox->currentIndex()]->myweldSeam.size();i++)
    {
        QString joint=ui->joint->currentText();
        QStringList parts1 = joint.split("(");
        QString after=parts1.at(1);
        after.chop(1);
        QString singleWeldSeam=QString("#")\
                .append(QString::number(++entityNum1))\
                .append(" = WELD_SEAM")\
                .append("(");
        singleWeldSeam.append("#").append(QString::number(currentRobot->equipment[ui->comboBox->currentIndex()]->myweldSeam[i].startPointStepIndex)).append(",");
        singleWeldSeam.append("#").append(QString::number(currentRobot->equipment[ui->comboBox->currentIndex()]->myweldSeam[i].endPointStepIndex)).append(",");
        singleWeldSeam.append("\'").append(after).append("\'").append(");");
        weldSeam.append(singleWeldSeam);
        qDebug()<<singleWeldSeam;
    }
    QFile file(currentRobot->equipment[ui->comboBox->currentIndex()]->filePath+"/step/link0.STEP");
    if (!file.open(QIODevice::ReadWrite | QIODevice::Text)) {
        QMessageBox::warning(nullptr,"注意","文件无法进行阅读！");
        return;
    }
    file.resize(0); // 清空文件内容
    QTextStream out(&file);
    for(int i=0;i<temp->startWeld;i++)
    {
        out << temp->allTextLine[i] << "\n";
    }
    out << weldTask << "\n";
    out << managementInfo << "\n";
    out << weldParameter << "\n";
    out << materials << "\n";
    for(int i=0;i<weldSeam.size();i++)
    {
        out << weldSeam[i] << "\n";
    }
    for(int i=temp->endWeld-1;i<temp->allTextLine.size();i++)
    {
        out << temp->allTextLine[i] << "\n";
    }
    file.close();
    QString message=QString("焊接任务");
    message.append(ui->lineEdit_name->text())\
            .append("已经写入")\
            .append(currentRobot->equipment[ui->comboBox->currentIndex()]->filePath)\
            .append("/step/link0.STEP")\
            .append("文件中");
    QMessageBox::information(this,tr("消息"),message);
}
void WeldInformation::readWeldInfo()
{
    deleteWeldInfo();  //先清除所有的焊接信息
    for(int k=0;k<currentRobot->equipment.size();k++)
    {
        PTExtract* myptextract=ptextractMap.value(currentRobot->equipment[k]->robotName);
        int i=myptextract->startWeld;
        if(i==myptextract->endWeld-1)
        {
            QMessageBox::warning(this,"注意",QString("工件").append(currentRobot->equipment[k]->robotName).append("不包含焊接信息"));
            continue;
        }
        weldTaskInfo myWeldTaskInfo;
        i++;    // 跳过焊接任务，直接从管理信息开始读
        QString entity=myptextract->allTextLine[i];
        while(entity.startsWith("#"))
        {
            QString entityName=myptextract->getEntityKeyword(entity);
            QVector<QString> a=myptextract->getEntityAttr(entity);
            if(entityName=="MANAGEMENT_INFO")
            {
                myWeldTaskInfo.id=a[0];
                myWeldTaskInfo.author=a[1];
                myWeldTaskInfo.time=a[2];
            }
            else if(entityName=="WELD_PARAMETER")
            {
                myWeldTaskInfo.current=a[0];
                myWeldTaskInfo.voltage=a[1];
                myWeldTaskInfo.weldSpeed=a[2];
            }
            else if(entityName=="MATERIALS")
            {
                myWeldTaskInfo.workpieceM=a[0];
                myWeldTaskInfo.electrodeM=a[1];
            }
            else if(entityName=="WELD_SEAM")
            {
                weldSeam myWeldSeam;
                myWeldSeam.startPointStepIndex=a[0].remove(0,1).toInt();
                myWeldSeam.endPointStepIndex=a[1].remove(0,1).toInt();
                double x1=myptextract->entityInformation[myWeldSeam.startPointStepIndex-1].entity_Attr[1].toDouble();
                double y1=myptextract->entityInformation[myWeldSeam.startPointStepIndex-1].entity_Attr[2].toDouble();
                double z1=myptextract->entityInformation[myWeldSeam.startPointStepIndex-1].entity_Attr[3].toDouble();
                double x2=myptextract->entityInformation[myWeldSeam.endPointStepIndex-1].entity_Attr[1].toDouble();
                double y2=myptextract->entityInformation[myWeldSeam.endPointStepIndex-1].entity_Attr[2].toDouble();
                double z2=myptextract->entityInformation[myWeldSeam.endPointStepIndex-1].entity_Attr[3].toDouble();
                QVector<cartesianPoint> point=ptextractMap.value(currentRobot->equipment[k]->robotName)->getPoint();
                for(int pi=0;pi<point.size();pi++)
                {
                    if(point[pi].x==x1&&point[pi].y==y1&&point[pi].z==z1) myWeldSeam.startPointIndex=pi+1;
                    else if(point[pi].x==x2&&point[pi].y==y2&&point[pi].z==z2) myWeldSeam.endPointIndex=pi+1;
                }
                myWeldSeam.fromWhichEquipment = currentRobot->equipment[k]->robotName;
                QVector<cartesianPoint> allPoint=ptextractMap.value(myWeldSeam.fromWhichEquipment)->getPoint();
                myWeldSeam.startPointPos=QVector3D(x1,y1,z1);
                myWeldSeam.endPointPos=QVector3D(x2,y2,z2);
                myWeldSeam.aisStartPoint=allPointMap.value(myWeldSeam.fromWhichEquipment).value(myWeldSeam.startPointIndex); //绝对位置
                myWeldSeam.aisEndPoint=allPointMap.value(myWeldSeam.fromWhichEquipment).value(myWeldSeam.endPointIndex);
                int equipmentIndex=k;
                gp_Pnt startP(myWeldSeam.startPointPos.x()/1000,myWeldSeam.startPointPos.y()/1000,myWeldSeam.startPointPos.z()/1000);
                gp_Pnt endP(myWeldSeam.endPointPos.x()/1000,myWeldSeam.endPointPos.y()/1000,myWeldSeam.endPointPos.z()/1000);
                startP.Transform(currentRobot->equipment[equipmentIndex]->T0);
                endP.Transform(currentRobot->equipment[equipmentIndex]->T0);
                // 通过gp_Pnt对象创建一个Geom_Point对象
                Handle(Geom_CartesianPoint) geomStartP = new Geom_CartesianPoint(startP);
                Handle(Geom_CartesianPoint) geomEndP = new Geom_CartesianPoint(endP);
                Handle(AIS_Line) myLine=new AIS_Line(geomStartP,geomEndP);
                myWeldSeam.globalStartPointPos=QVector3D(geomStartP->X(),geomStartP->Y(),geomStartP->Z());
                myWeldSeam.globalEndPointPos=QVector3D(geomEndP->X(),geomEndP->Y(),geomEndP->Z());
                myWeldSeam.jointType=a[2];
                myLine->SetColor(Quantity_NOC_RED);
                myLine->SetWidth(3.0);
                myWeldSeam.aisLine=myLine;
                allWeldSeam.append(myWeldSeam); //我也不知道这一行什么意思
                myOccView->getContext()->Display(myLine,Standard_True);
                myWeldTaskInfo.myWeldSeam.append(myWeldSeam);
                currentRobot->setWeldSeam(myWeldSeam);
                currentRobot->equipment[k]->setWeldSeam(myWeldSeam); //向工件/主界面添加焊缝信息
            }
            i++;
            entity=myptextract->allTextLine[i];
        }
        currentRobot->equipment[k]->setWeldTaskInfo(myWeldTaskInfo);
    }
    comboxTextChanged(ui->comboBox->currentText());
}
void WeldInformation::deleteWeldInfo()
{
    currentSelectPoint=0;    // 重置选点
    myOccView->getContext()->Remove(tempLine,Standard_False);// 清除暂时的焊缝线
    ui->tableWidget->setRowCount(0); // 清除表格终点内容
    for(int i=0;i<currentRobot->myweldSeam.size();i++)
    {
        myOccView->getContext()->Remove(currentRobot->myweldSeam[i].aisLine,Standard_False);// 清除焊缝线
        myOccView->getContext()->Remove(currentRobot->myweldSeam[i].aisStartPoint,Standard_False);
        myOccView->getContext()->Remove(currentRobot->myweldSeam[i].aisEndPoint,Standard_False);
        Quantity_Color redColor(0.0,0.0,1.0,Quantity_TOC_RGB);
        Handle(Prs3d_PointAspect) myMaker=new Prs3d_PointAspect(Aspect_TypeOfMarker::Aspect_TOM_BALL,redColor,2);
        currentRobot->myweldSeam[i].aisStartPoint->Attributes()->SetPointAspect(myMaker);
        currentRobot->myweldSeam[i].aisEndPoint->Attributes()->SetPointAspect(myMaker);
    }
    comboxTextChanged(ui->comboBox->currentText());
    currentRobot->myweldSeam.clear();
    for(int i=0;i<currentRobot->equipment.size();i++)
    {
        currentRobot->equipment[i]->myweldSeam.clear();
    }
    myOccView->Redraw();
}
void WeldInformation::closeEvent(QCloseEvent *event)
{
    disconnect(connection);
    QMap<QString,QMap<int,Handle(AIS_Point)>>::const_iterator it;
    for(it=allPointMap.constBegin();it!=allPointMap.constEnd();++it)
    {
        if(it.key()==ui->comboBox->currentText())
        {
            QMap<int,Handle(AIS_Point)>::const_iterator itt;
            for(itt=it.value().constBegin();itt!=it.value().constEnd();++itt)
            {
                myOccView->getContext()->Remove(itt.value(),Standard_False);
            }
        }
    }
    myOccView->getContext()->Remove(tempLine,Standard_True);
}
