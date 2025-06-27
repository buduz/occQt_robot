#include "modeling.h"
#include <qobject.h>
#include "occQt.h"

#include <QDialog>
#include <QLabel>
#include "occView.h"
#include "occQt.h"
Modeling::Modeling()
{

}

void Modeling::makeBox(occQt* myOccQt,QVector<newModel>& currentExistModel)
{
    OccView* myOccView=myOccQt->myOccView;

    QDialog *dlg = new QDialog(myOccView); //建立堆区，防止一闪而过
    dlg->setWindowFlags(Qt::Dialog | Qt::CustomizeWindowHint);

    dlg->resize(500, 250);
    dlg->setWindowTitle("构造立方体");
    dlg->setAttribute(Qt::WA_DeleteOnClose); // 55号属性
    dlg->move(200, 200);
    QVBoxLayout *layout = new QVBoxLayout(dlg);
    layout->setSpacing(20); // 设置布局中的空间大小为20像素
    layout->setContentsMargins(5, 5, 5, 5); // 设置布局的边距为5像素

    // 设置立方体位置文本
    QLabel *text1 = new QLabel("设置立方体位置:");
    text1->setAlignment(Qt::AlignLeft | Qt::AlignVCenter); // 设置文本左对齐
    layout->addWidget(text1);

    // 位置（立方体构造起点）
    QHBoxLayout *spinBoxLayout1 = new QHBoxLayout();
    QLabel *label1 = new QLabel("X:");
    label1->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox1 = new QDoubleSpinBox();
    QLabel *label2 = new QLabel("Y:");
    label2->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox2 = new QDoubleSpinBox();
    QLabel *label3 = new QLabel("Z:");
    label3->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox3 = new QDoubleSpinBox();
    QSizePolicy spLabel(QSizePolicy::Fixed, QSizePolicy::Preferred); // 设置标签的大小策略
    label1->setSizePolicy(spLabel);
    label2->setSizePolicy(spLabel);
    label3->setSizePolicy(spLabel);
    spinBoxLayout1->addWidget(label1);
    spinBoxLayout1->addWidget(doubleSpinBox1);
    spinBoxLayout1->addWidget(label2);
    spinBoxLayout1->addWidget(doubleSpinBox2);
    spinBoxLayout1->addWidget(label3);
    spinBoxLayout1->addWidget(doubleSpinBox3);
    layout->addLayout(spinBoxLayout1);

    // 设置立方体大小文本
    QLabel *text2 = new QLabel("设置立方体大小:");
    text2->setAlignment(Qt::AlignLeft | Qt::AlignVCenter); // 设置文本左对齐
    layout->addWidget(text2);

    // 大小（立方体长宽高）
    QHBoxLayout *spinBoxLayout2 = new QHBoxLayout();
    QLabel *label4 = new QLabel("长:");
    label4->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox4 = new QDoubleSpinBox();
    QLabel *label5 = new QLabel("宽:");
    label5->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox5 = new QDoubleSpinBox();
    QLabel *label6 = new QLabel("高:");
    label6->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox6 = new QDoubleSpinBox();
    label4->setSizePolicy(spLabel);
    label5->setSizePolicy(spLabel);
    label6->setSizePolicy(spLabel);
    spinBoxLayout2->addWidget(label4);
    spinBoxLayout2->addWidget(doubleSpinBox4);
    spinBoxLayout2->addWidget(label5);
    spinBoxLayout2->addWidget(doubleSpinBox5);
    spinBoxLayout2->addWidget(label6);
    spinBoxLayout2->addWidget(doubleSpinBox6);
    layout->addLayout(spinBoxLayout2);

    layout->addStretch();

    doubleSpinBox1->setRange(-100,100);
    doubleSpinBox2->setRange(-100,100);
    doubleSpinBox3->setRange(-100,100);
    doubleSpinBox4->setRange(1e-4,100); //建模长方体长宽高最小为1e-4
    doubleSpinBox5->setRange(1e-4,100);
    doubleSpinBox6->setRange(1e-4,100);
    doubleSpinBox1->setSingleStep(0.01);
    doubleSpinBox2->setSingleStep(0.01);
    doubleSpinBox3->setSingleStep(0.01);
    doubleSpinBox4->setSingleStep(0.01);
    doubleSpinBox5->setSingleStep(0.01);
    doubleSpinBox6->setSingleStep(0.01);
    doubleSpinBox4->setValue(0.1);
    doubleSpinBox5->setValue(0.1);
    doubleSpinBox6->setValue(0.1);
    // 添加按钮
    QHBoxLayout *buttonLayout = new QHBoxLayout();
    QPushButton *okButton=new QPushButton("确定");
    okButton->setFixedWidth(150); // 设置按钮宽度为100像素
    buttonLayout->addWidget(okButton);
    QPushButton *cancelButton = new QPushButton("取消");
    cancelButton->setFixedWidth(150); // 设置按钮宽度为100像素
    buttonLayout->addWidget(cancelButton);
    layout->addLayout(buttonLayout);

    layout->addStretch();

    dlg->show();

    TopoDS_Shape aTopoBox = BRepPrimAPI_MakeBox(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value()),
                                                doubleSpinBox4->value(), doubleSpinBox5->value(), doubleSpinBox6->value()).Shape();
    newModel myModel;
    myModel.shape = new AIS_Shape(aTopoBox);
    myModel.Id = "temp";
    currentExistModel.append(myModel);
    myModel.shape->SetTransparency(0.7);
    myModel.shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
    myOccView->getContext()->Display(myModel.shape, Standard_True);
    myOccView->fitAll();

    // 点击确定按钮，完成建模
    connect(okButton,&QPushButton::clicked,[=,&currentExistModel](){
        myOccView->getContext()->Remove(currentExistModel.last().shape,Standard_False);
        TopoDS_Shape aTopoBox = BRepPrimAPI_MakeBox(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value()),
                                                    doubleSpinBox4->value(), doubleSpinBox5->value(), doubleSpinBox6->value()).Shape();
        currentExistModel.last().shape=new AIS_Shape(aTopoBox);
//        currentExistModel.last().shape->Shape()
        QString type="立方体";
        currentExistModel.last().Id=type.append(QString::number(currentExistModel.size()));
        //currentExistModel.last().shape->SetTransparency(0.7);
        currentExistModel.last().shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
        myOccView->getContext()->Display(currentExistModel.last().shape, Standard_True);
        myOccView->Redraw();
        dlg->close();;
        myOccQt->createTreeNode();
    });
    // 点击取消按钮，取消建模(混合使用引用捕获和值捕获方式,dlg采用引用捕获会闪退)
    connect(cancelButton,&QPushButton::clicked,[=,&currentExistModel](){
        if(!currentExistModel.isEmpty()&&currentExistModel.last().Id=="temp"){
            myOccView->getContext()->Remove(currentExistModel.last().shape,Standard_False);
//            delete currentExistModel.last().shape; // 释放指针指向的内存
//            currentExistModel.last().shape = nullptr; // 将指针设为 nullptr(这里会闪退)
            currentExistModel.removeLast(); // 删除最后一项
        }
        dlg->close();
    });
    // 使用 auto 关键字来声明 lambda 表达式的类型，并将其存储在一个变量中
    auto myLambda=[=,&currentExistModel](){
        if(!currentExistModel.isEmpty()&&currentExistModel.last().Id=="temp"){
            myOccView->getContext()->Remove(currentExistModel.last().shape,Standard_False);
            TopoDS_Shape aTopoBox = BRepPrimAPI_MakeBox(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value()),
                                                        doubleSpinBox4->value(), doubleSpinBox5->value(), doubleSpinBox6->value()).Shape();
            currentExistModel.last().shape=new AIS_Shape(aTopoBox);
            currentExistModel.last().shape->SetTransparency(0.7);
            currentExistModel.last().shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
            myOccView->getContext()->Display(currentExistModel.last().shape, Standard_True);
            myOccView->Redraw();
        }
        else{
            TopoDS_Shape aTopoBox = BRepPrimAPI_MakeBox(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value()),
                                                        doubleSpinBox4->value(), doubleSpinBox5->value(), doubleSpinBox6->value()).Shape();
    //        TopoDS_Shape* boxShape=new TopoDS_Shape(aTopoBox.Shape());
            newModel myModel;
            myModel.shape = new AIS_Shape(aTopoBox);
            myModel.Id = "temp";
            currentExistModel.append(myModel);
            myModel.shape->SetTransparency(0.7);
            myModel.shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
            myOccView->getContext()->Display(myModel.shape, Standard_True);
            myOccView->Redraw();
        }
    };
    // 通过微调框控件控制建模的参数，此时模型为透明的，表示未确定完成建模
    void(QDoubleSpinBox:: *dspsingle)(double)=&QDoubleSpinBox::valueChanged;
    connect(doubleSpinBox1,dspsingle,myLambda);
    connect(doubleSpinBox2,dspsingle,myLambda);
    connect(doubleSpinBox3,dspsingle,myLambda);
    connect(doubleSpinBox4,dspsingle,myLambda);
    connect(doubleSpinBox5,dspsingle,myLambda);
    connect(doubleSpinBox6,dspsingle,myLambda);

}

void Modeling::makeCone(occQt* myOccQt,QVector<newModel>& currentExistModel)
{
    OccView* myOccView=myOccQt->myOccView;
    QDialog *dlg = new QDialog(myOccView); //建立堆区，防止一闪而过
    dlg->setWindowFlags(Qt::Dialog | Qt::CustomizeWindowHint);

    dlg->resize(500, 250);
    dlg->setWindowTitle("构造圆锥/圆台");
    dlg->setAttribute(Qt::WA_DeleteOnClose); // 55号属性
    dlg->move(200, 200);
    QVBoxLayout *layout = new QVBoxLayout(dlg);
    layout->setSpacing(20); // 设置布局中的空间大小为20像素
    layout->setContentsMargins(5, 5, 5, 5); // 设置布局的边距为5像素

    // 设置位置文本
    QLabel *text1 = new QLabel("设置圆锥/圆台下底面位置:");
    text1->setAlignment(Qt::AlignLeft | Qt::AlignVCenter); // 设置文本左对齐
    layout->addWidget(text1);

    // 位置
    QHBoxLayout *spinBoxLayout1 = new QHBoxLayout();
    QLabel *label1 = new QLabel("X:");
    label1->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox1 = new QDoubleSpinBox();
    QLabel *label2 = new QLabel("Y:");
    label2->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox2 = new QDoubleSpinBox();
    QLabel *label3 = new QLabel("Z:");
    label3->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox3 = new QDoubleSpinBox();
    QSizePolicy spLabel(QSizePolicy::Fixed, QSizePolicy::Preferred); // 设置标签的大小策略
    label1->setSizePolicy(spLabel);
    label2->setSizePolicy(spLabel);
    label3->setSizePolicy(spLabel);
    spinBoxLayout1->addWidget(label1);
    spinBoxLayout1->addWidget(doubleSpinBox1);
    spinBoxLayout1->addWidget(label2);
    spinBoxLayout1->addWidget(doubleSpinBox2);
    spinBoxLayout1->addWidget(label3);
    spinBoxLayout1->addWidget(doubleSpinBox3);
    layout->addLayout(spinBoxLayout1);

    // 设置圆锥/圆台底部半径，顶部半径，高度
    QLabel *text2 = new QLabel("设置圆锥/圆台相关参数:(底面半径和顶面半径不能相同)");
    text2->setAlignment(Qt::AlignLeft | Qt::AlignVCenter); // 设置文本左对齐
    layout->addWidget(text2);

    // 大小
    QHBoxLayout *spinBoxLayout2 = new QHBoxLayout();
    QLabel *label4 = new QLabel("底面半径:");
    label4->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox4 = new QDoubleSpinBox();
    QLabel *label5 = new QLabel("顶面半径:");
    label5->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox5 = new QDoubleSpinBox();
    QLabel *label6 = new QLabel("高:");
    label6->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox6 = new QDoubleSpinBox();
    label4->setSizePolicy(spLabel);
    label5->setSizePolicy(spLabel);
    label6->setSizePolicy(spLabel);
    spinBoxLayout2->addWidget(label4);
    spinBoxLayout2->addWidget(doubleSpinBox4);
    spinBoxLayout2->addWidget(label5);
    spinBoxLayout2->addWidget(doubleSpinBox5);
    spinBoxLayout2->addWidget(label6);
    spinBoxLayout2->addWidget(doubleSpinBox6);
    layout->addLayout(spinBoxLayout2);

    layout->addStretch();

    doubleSpinBox1->setRange(-100,100);
    doubleSpinBox2->setRange(-100,100);
    doubleSpinBox3->setRange(-100,100);
    doubleSpinBox4->setRange(0,100);
    doubleSpinBox5->setRange(0,100);
    doubleSpinBox6->setRange(1e-4,100);
    doubleSpinBox1->setSingleStep(0.01);
    doubleSpinBox2->setSingleStep(0.01);
    doubleSpinBox3->setSingleStep(0.01);
    doubleSpinBox4->setSingleStep(0.01);
    doubleSpinBox5->setSingleStep(0.01);
    doubleSpinBox6->setSingleStep(0.01);
    doubleSpinBox4->setValue(0.1);
    doubleSpinBox5->setValue(0);
    doubleSpinBox6->setValue(0.1);
    // 添加按钮
    QHBoxLayout *buttonLayout = new QHBoxLayout();
    QPushButton *okButton=new QPushButton("确定");
    okButton->setFixedWidth(150); // 设置按钮宽度为100像素
    buttonLayout->addWidget(okButton);
    QPushButton *cancelButton = new QPushButton("取消");
    cancelButton->setFixedWidth(150); // 设置按钮宽度为100像素
    buttonLayout->addWidget(cancelButton);
    layout->addLayout(buttonLayout);

    layout->addStretch();

    dlg->show();

    gp_Ax2 anAxis;
    anAxis.SetLocation(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value()));
    TopoDS_Shape aTopoReducer = BRepPrimAPI_MakeCone(anAxis,doubleSpinBox4->value(),doubleSpinBox5->value(),doubleSpinBox6->value()).Shape();
    newModel myModel;
    myModel.shape = new AIS_Shape(aTopoReducer);
    myModel.Id = "temp";
    currentExistModel.append(myModel);
    myModel.shape->SetTransparency(0.7);
    myModel.shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
    myOccView->getContext()->Display(myModel.shape, Standard_True);
    myOccView->fitAll();

    // 点击确定按钮，完成建模
    connect(okButton,&QPushButton::clicked,[=,&currentExistModel](){
        myOccView->getContext()->Remove(currentExistModel.last().shape,Standard_False);
        gp_Ax2 anAxis;
        anAxis.SetLocation(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value()));
        TopoDS_Shape aTopoReducer = BRepPrimAPI_MakeCone(anAxis,doubleSpinBox4->value(),doubleSpinBox5->value(),doubleSpinBox6->value()).Shape();
        currentExistModel.last().shape=new AIS_Shape(aTopoReducer);
//        currentExistModel.last().shape->Shape()
        QString type="圆锥/台";
        currentExistModel.last().Id=type.append(QString::number(currentExistModel.size()));
        //currentExistModel.last().shape->SetTransparency(0.7);
        currentExistModel.last().shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
        myOccView->getContext()->Display(currentExistModel.last().shape, Standard_True);
        myOccView->Redraw();
        dlg->close();
        myOccQt->createTreeNode();
    });
    // 点击取消按钮，取消建模(混合使用引用捕获和值捕获方式,dlg采用引用捕获会闪退)
    connect(cancelButton,&QPushButton::clicked,[=,&currentExistModel](){
        if(!currentExistModel.isEmpty()&&currentExistModel.last().Id=="temp"){
            myOccView->getContext()->Remove(currentExistModel.last().shape,Standard_False);
            currentExistModel.removeLast(); // 删除最后一项
        }
        dlg->close();
    });
    // 使用 auto 关键字来声明 lambda 表达式的类型，并将其存储在一个变量中
    auto myLambda1=[=,&currentExistModel](){
        if(!currentExistModel.isEmpty()&&currentExistModel.last().Id=="temp"){
            myOccView->getContext()->Remove(currentExistModel.last().shape,Standard_False);
            gp_Ax2 anAxis;
            anAxis.SetLocation(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value()));
            TopoDS_Shape aTopoReducer = BRepPrimAPI_MakeCone(anAxis,doubleSpinBox4->value(),doubleSpinBox5->value(),doubleSpinBox6->value()).Shape();
            currentExistModel.last().shape=new AIS_Shape(aTopoReducer);
            currentExistModel.last().shape->SetTransparency(0.7);
            currentExistModel.last().shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
            myOccView->getContext()->Display(currentExistModel.last().shape, Standard_True);
            myOccView->Redraw();
        }
        else{
            gp_Ax2 anAxis;
            anAxis.SetLocation(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value()));
            TopoDS_Shape aTopoReducer = BRepPrimAPI_MakeCone(anAxis,doubleSpinBox4->value(),doubleSpinBox5->value(),doubleSpinBox6->value()).Shape();
            newModel myModel;
            myModel.shape = new AIS_Shape(aTopoReducer);
            myModel.Id = "temp";
            currentExistModel.append(myModel);
            myModel.shape->SetTransparency(0.7);
            myModel.shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
            myOccView->getContext()->Display(myModel.shape, Standard_True);
            myOccView->Redraw();
        }
    };
    // 通过微调框控件控制建模的参数，此时模型为透明的，表示未确定完成建模
    void(QDoubleSpinBox:: *dspsingle)(double)=&QDoubleSpinBox::valueChanged;
    connect(doubleSpinBox1,dspsingle,myLambda1);
    connect(doubleSpinBox2,dspsingle,myLambda1);
    connect(doubleSpinBox3,dspsingle,myLambda1);
    connect(doubleSpinBox4,dspsingle,myLambda1);
    connect(doubleSpinBox5,dspsingle,myLambda1);
    connect(doubleSpinBox6,dspsingle,myLambda1);
}

void Modeling::makeSphere(occQt* myOccQt,QVector<newModel>& currentExistModel)
{
    OccView* myOccView=myOccQt->myOccView;
    QDialog *dlg = new QDialog(myOccView); //建立堆区，防止一闪而过
    dlg->setWindowFlags(Qt::Dialog | Qt::CustomizeWindowHint);

    dlg->resize(500, 250);
    dlg->setWindowTitle("构造球体");
    dlg->setAttribute(Qt::WA_DeleteOnClose); // 55号属性
    dlg->move(200, 200);
    QVBoxLayout *layout = new QVBoxLayout(dlg);
    layout->setSpacing(20); // 设置布局中的空间大小为20像素
    layout->setContentsMargins(5, 5, 5, 5); // 设置布局的边距为5像素

    // 设置位置文本
    QLabel *text1 = new QLabel("设置球心位置:");
    text1->setAlignment(Qt::AlignLeft | Qt::AlignVCenter); // 设置文本左对齐
    layout->addWidget(text1);

    // 位置
    QHBoxLayout *spinBoxLayout1 = new QHBoxLayout();
    QLabel *label1 = new QLabel("X:");
    label1->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox1 = new QDoubleSpinBox();
    QLabel *label2 = new QLabel("Y:");
    label2->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox2 = new QDoubleSpinBox();
    QLabel *label3 = new QLabel("Z:");
    label3->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox3 = new QDoubleSpinBox();
    QSizePolicy spLabel(QSizePolicy::Fixed, QSizePolicy::Preferred); // 设置标签的大小策略
    label1->setSizePolicy(spLabel);
    label2->setSizePolicy(spLabel);
    label3->setSizePolicy(spLabel);
    spinBoxLayout1->addWidget(label1);
    spinBoxLayout1->addWidget(doubleSpinBox1);
    spinBoxLayout1->addWidget(label2);
    spinBoxLayout1->addWidget(doubleSpinBox2);
    spinBoxLayout1->addWidget(label3);
    spinBoxLayout1->addWidget(doubleSpinBox3);
    layout->addLayout(spinBoxLayout1);

    // 设置球体半径
    QLabel *text2 = new QLabel("设置球体半径:");
    text2->setAlignment(Qt::AlignLeft | Qt::AlignVCenter); // 设置文本左对齐
    layout->addWidget(text2);

    // 大小
    QHBoxLayout *spinBoxLayout2 = new QHBoxLayout();
    QLabel *label4 = new QLabel("底面半径:");
    label4->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox4 = new QDoubleSpinBox();
    label4->setSizePolicy(spLabel);
    spinBoxLayout2->addWidget(label4);
    spinBoxLayout2->addWidget(doubleSpinBox4);
    layout->addLayout(spinBoxLayout2);

    layout->addStretch();

    doubleSpinBox1->setRange(-100,100);
    doubleSpinBox2->setRange(-100,100);
    doubleSpinBox3->setRange(-100,100);
    doubleSpinBox4->setRange(0,100);
    doubleSpinBox1->setSingleStep(0.01);
    doubleSpinBox2->setSingleStep(0.01);
    doubleSpinBox3->setSingleStep(0.01);
    doubleSpinBox4->setSingleStep(0.01);
    doubleSpinBox4->setValue(0.1);
    // 添加按钮
    QHBoxLayout *buttonLayout = new QHBoxLayout();
    QPushButton *okButton=new QPushButton("确定");
    okButton->setFixedWidth(150); // 设置按钮宽度为100像素
    buttonLayout->addWidget(okButton);
    QPushButton *cancelButton = new QPushButton("取消");
    cancelButton->setFixedWidth(150); // 设置按钮宽度为100像素
    buttonLayout->addWidget(cancelButton);
    layout->addLayout(buttonLayout);

    layout->addStretch();

    dlg->show();

    gp_Ax2 anAxis;
    anAxis.SetLocation(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value()));
    TopoDS_Shape aTopoSphere = BRepPrimAPI_MakeSphere(anAxis,doubleSpinBox4->value()).Shape();
    newModel myModel;
    myModel.shape = new AIS_Shape(aTopoSphere);
    myModel.Id = "temp";
    currentExistModel.append(myModel);
    myModel.shape->SetTransparency(0.7);
    myModel.shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
    myOccView->getContext()->Display(myModel.shape, Standard_True);
    myOccView->fitAll();

    // 点击确定按钮，完成建模
    connect(okButton,&QPushButton::clicked,[=,&currentExistModel](){
        myOccView->getContext()->Remove(currentExistModel.last().shape,Standard_False);
        gp_Ax2 anAxis;
        anAxis.SetLocation(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value()));
        TopoDS_Shape aTopoSphere = BRepPrimAPI_MakeSphere(anAxis,doubleSpinBox4->value()).Shape();
        currentExistModel.last().shape=new AIS_Shape(aTopoSphere);
//        currentExistModel.last().shape->Shape()
        QString type="球";
        currentExistModel.last().Id=type.append(QString::number(currentExistModel.size()));
        //currentExistModel.last().shape->SetTransparency(0.7);
        currentExistModel.last().shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
        myOccView->getContext()->Display(currentExistModel.last().shape, Standard_True);
        myOccView->Redraw();
        dlg->close();
        myOccQt->createTreeNode();
    });
    // 点击取消按钮，取消建模(混合使用引用捕获和值捕获方式,dlg采用引用捕获会闪退)
    connect(cancelButton,&QPushButton::clicked,[=,&currentExistModel](){
        if(!currentExistModel.isEmpty()&&currentExistModel.last().Id=="temp"){
            myOccView->getContext()->Remove(currentExistModel.last().shape,Standard_False);
            currentExistModel.removeLast(); // 删除最后一项
        }
        dlg->close();
    });
    // 使用 auto 关键字来声明 lambda 表达式的类型，并将其存储在一个变量中
    auto myLambda1=[=,&currentExistModel](){
        if(!currentExistModel.isEmpty()&&currentExistModel.last().Id=="temp"){
            myOccView->getContext()->Remove(currentExistModel.last().shape,Standard_False);
            gp_Ax2 anAxis;
            anAxis.SetLocation(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value()));
            TopoDS_Shape aTopoSphere = BRepPrimAPI_MakeSphere(anAxis,doubleSpinBox4->value()).Shape();
            currentExistModel.last().shape=new AIS_Shape(aTopoSphere);
            currentExistModel.last().shape->SetTransparency(0.7);
            currentExistModel.last().shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
            myOccView->getContext()->Display(currentExistModel.last().shape, Standard_True);
            myOccView->Redraw();
        }
        else{
            gp_Ax2 anAxis;
            anAxis.SetLocation(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value()));
            TopoDS_Shape aTopoSphere = BRepPrimAPI_MakeSphere(anAxis,doubleSpinBox4->value()).Shape();
            newModel myModel;
            myModel.shape = new AIS_Shape(aTopoSphere);
            myModel.Id = "temp";
            currentExistModel.append(myModel);
            myModel.shape->SetTransparency(0.7);
            myModel.shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
            myOccView->getContext()->Display(myModel.shape, Standard_True);
            myOccView->Redraw();
        }
    };
    // 通过微调框控件控制建模的参数，此时模型为透明的，表示未确定完成建模
    void(QDoubleSpinBox:: *dspsingle)(double)=&QDoubleSpinBox::valueChanged;
    connect(doubleSpinBox1,dspsingle,myLambda1);
    connect(doubleSpinBox2,dspsingle,myLambda1);
    connect(doubleSpinBox3,dspsingle,myLambda1);
    connect(doubleSpinBox4,dspsingle,myLambda1);

//    gp_Ax2 anAxis;
//    anAxis.SetLocation(gp_Pnt(0.0, 20.0, 0.0));

//    TopoDS_Shape aTopoSphere = BRepPrimAPI_MakeSphere(anAxis, 3.0).Shape();
//    Handle(AIS_Shape) anAisSphere = new AIS_Shape(aTopoSphere);

//    anAisSphere->SetColor(Quantity_NOC_BLUE1);

//    myOccView->getContext()->Display(anAisSphere, Standard_True);
}

void Modeling::makeCylinder(occQt* myOccQt,QVector<newModel>& currentExistModel)
{
    OccView* myOccView=myOccQt->myOccView;
    QDialog *dlg = new QDialog(myOccView); //建立堆区，防止一闪而过
    dlg->setWindowFlags(Qt::Dialog | Qt::CustomizeWindowHint);

    dlg->resize(500, 250);
    dlg->setWindowTitle("构造圆柱/圆盘");
    dlg->setAttribute(Qt::WA_DeleteOnClose); // 55号属性
    dlg->move(200, 200);
    QVBoxLayout *layout = new QVBoxLayout(dlg);
    layout->setSpacing(20); // 设置布局中的空间大小为20像素
    layout->setContentsMargins(5, 5, 5, 5); // 设置布局的边距为5像素

    // 设置立方体位置文本
    QLabel *text1 = new QLabel("设置圆柱/圆盘体下底面中心位置:");
    text1->setAlignment(Qt::AlignLeft | Qt::AlignVCenter); // 设置文本左对齐
    layout->addWidget(text1);

    // 位置
    QHBoxLayout *spinBoxLayout1 = new QHBoxLayout();
    QLabel *label1 = new QLabel("X:");
    label1->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox1 = new QDoubleSpinBox();
    QLabel *label2 = new QLabel("Y:");
    label2->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox2 = new QDoubleSpinBox();
    QLabel *label3 = new QLabel("Z:");
    label3->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox3 = new QDoubleSpinBox();
    QSizePolicy spLabel(QSizePolicy::Fixed, QSizePolicy::Preferred); // 设置标签的大小策略
    label1->setSizePolicy(spLabel);
    label2->setSizePolicy(spLabel);
    label3->setSizePolicy(spLabel);
    spinBoxLayout1->addWidget(label1);
    spinBoxLayout1->addWidget(doubleSpinBox1);
    spinBoxLayout1->addWidget(label2);
    spinBoxLayout1->addWidget(doubleSpinBox2);
    spinBoxLayout1->addWidget(label3);
    spinBoxLayout1->addWidget(doubleSpinBox3);
    layout->addLayout(spinBoxLayout1);

    // 设置圆柱大小
    QLabel *text2 = new QLabel("设置圆柱/圆盘相关参数:");
    text2->setAlignment(Qt::AlignLeft | Qt::AlignVCenter); // 设置文本左对齐
    layout->addWidget(text2);

    // 大小（立方体长宽高）
    QHBoxLayout *spinBoxLayout2 = new QHBoxLayout();
    QLabel *label4 = new QLabel("底面半径:");
    label4->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox4 = new QDoubleSpinBox();
    QLabel *label5 = new QLabel("圆柱高:");
    label5->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox5 = new QDoubleSpinBox();
    QLabel *label6 = new QLabel("截取部分:");
    label6->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox6 = new QDoubleSpinBox();
    label4->setSizePolicy(spLabel);
    label5->setSizePolicy(spLabel);
    label6->setSizePolicy(spLabel);
    spinBoxLayout2->addWidget(label4);
    spinBoxLayout2->addWidget(doubleSpinBox4);
    spinBoxLayout2->addWidget(label5);
    spinBoxLayout2->addWidget(doubleSpinBox5);
    spinBoxLayout2->addWidget(label6);
    spinBoxLayout2->addWidget(doubleSpinBox6);
    layout->addLayout(spinBoxLayout2);

    layout->addStretch();

    doubleSpinBox1->setRange(-100,100);
    doubleSpinBox2->setRange(-100,100);
    doubleSpinBox3->setRange(-100,100);
    doubleSpinBox4->setRange(1e-4,100); //建模长方体长宽高最小为1e-4
    doubleSpinBox5->setRange(1e-4,100);
    doubleSpinBox6->setRange(0,360);
    doubleSpinBox1->setSingleStep(0.01);
    doubleSpinBox2->setSingleStep(0.01);
    doubleSpinBox3->setSingleStep(0.01);
    doubleSpinBox4->setSingleStep(0.01);
    doubleSpinBox5->setSingleStep(0.01);
    doubleSpinBox6->setSingleStep(1);
    doubleSpinBox4->setValue(0.1);
    doubleSpinBox5->setValue(0.1);
    doubleSpinBox6->setValue(360);
    // 添加按钮
    QHBoxLayout *buttonLayout = new QHBoxLayout();
    QPushButton *okButton=new QPushButton("确定");
    okButton->setFixedWidth(150); // 设置按钮宽度为100像素
    buttonLayout->addWidget(okButton);
    QPushButton *cancelButton = new QPushButton("取消");
    cancelButton->setFixedWidth(150); // 设置按钮宽度为100像素
    buttonLayout->addWidget(cancelButton);
    layout->addLayout(buttonLayout);

    layout->addStretch();

    dlg->show();

    gp_Ax2 anAxis;
    anAxis.SetLocation(gp_Pnt(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value())));
    TopoDS_Shape aTopoCylinder = BRepPrimAPI_MakeCylinder(anAxis,doubleSpinBox4->value(), doubleSpinBox5->value(), doubleSpinBox6->value()/360*2*M_PI).Shape();
    newModel myModel;
    myModel.shape = new AIS_Shape(aTopoCylinder);
    myModel.Id = "temp";
    currentExistModel.append(myModel);
    myModel.shape->SetTransparency(0.7);
    myModel.shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
    myOccView->getContext()->Display(myModel.shape, Standard_True);
    myOccView->fitAll();

    // 点击确定按钮，完成建模
    connect(okButton,&QPushButton::clicked,[=,&currentExistModel](){
        myOccView->getContext()->Remove(currentExistModel.last().shape,Standard_False);
        gp_Ax2 anAxis;
        anAxis.SetLocation(gp_Pnt(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value())));
        TopoDS_Shape aTopoCylinder = BRepPrimAPI_MakeCylinder(anAxis,doubleSpinBox4->value(), doubleSpinBox5->value(), doubleSpinBox6->value()/360*2*M_PI).Shape();
        currentExistModel.last().shape=new AIS_Shape(aTopoCylinder);
//        currentExistModel.last().shape->Shape()
        QString type="圆柱/圆盘";
        currentExistModel.last().Id=type.append(QString::number(currentExistModel.size()));
        //currentExistModel.last().shape->SetTransparency(0.7);
        currentExistModel.last().shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
        myOccView->getContext()->Display(currentExistModel.last().shape, Standard_True);
        myOccView->Redraw();
        dlg->close();
        myOccQt->createTreeNode();
    });
    // 点击取消按钮，取消建模(混合使用引用捕获和值捕获方式,dlg采用引用捕获会闪退)
    connect(cancelButton,&QPushButton::clicked,[=,&currentExistModel](){
        if(!currentExistModel.isEmpty()&&currentExistModel.last().Id=="temp"){
            myOccView->getContext()->Remove(currentExistModel.last().shape,Standard_False);
//            delete currentExistModel.last().shape; // 释放指针指向的内存
//            currentExistModel.last().shape = nullptr; // 将指针设为 nullptr(这里会闪退)
            currentExistModel.removeLast(); // 删除最后一项
        }
        dlg->close();
    });
    // 使用 auto 关键字来声明 lambda 表达式的类型，并将其存储在一个变量中
    auto myLambda=[=,&currentExistModel](){
        if(!currentExistModel.isEmpty()&&currentExistModel.last().Id=="temp"){
            myOccView->getContext()->Remove(currentExistModel.last().shape,Standard_False);
            gp_Ax2 anAxis;
            anAxis.SetLocation(gp_Pnt(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value())));
            TopoDS_Shape aTopoCylinder = BRepPrimAPI_MakeCylinder(anAxis,doubleSpinBox4->value(), doubleSpinBox5->value(), doubleSpinBox6->value()/360*2*M_PI).Shape();
            currentExistModel.last().shape=new AIS_Shape(aTopoCylinder);
            currentExistModel.last().shape->SetTransparency(0.7);
            currentExistModel.last().shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
            myOccView->getContext()->Display(currentExistModel.last().shape, Standard_True);
            myOccView->Redraw();
        }
        else{
            gp_Ax2 anAxis;
            anAxis.SetLocation(gp_Pnt(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value())));
            TopoDS_Shape aTopoCylinder = BRepPrimAPI_MakeCylinder(anAxis,doubleSpinBox4->value(), doubleSpinBox5->value(), doubleSpinBox6->value()/360*2*M_PI).Shape();
            newModel myModel;
            myModel.shape = new AIS_Shape(aTopoCylinder);
            myModel.Id = "temp";
            currentExistModel.append(myModel);
            myModel.shape->SetTransparency(0.7);
            myModel.shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
            myOccView->getContext()->Display(myModel.shape, Standard_True);
            myOccView->Redraw();
        }
    };
    // 通过微调框控件控制建模的参数，此时模型为透明的，表示未确定完成建模
    void(QDoubleSpinBox:: *dspsingle)(double)=&QDoubleSpinBox::valueChanged;
    connect(doubleSpinBox1,dspsingle,myLambda);
    connect(doubleSpinBox2,dspsingle,myLambda);
    connect(doubleSpinBox3,dspsingle,myLambda);
    connect(doubleSpinBox4,dspsingle,myLambda);
    connect(doubleSpinBox5,dspsingle,myLambda);
    connect(doubleSpinBox6,dspsingle,myLambda);

}

void Modeling::makeTorus(occQt* myOccQt,QVector<newModel>& currentExistModel)
{
    OccView* myOccView=myOccQt->myOccView;
    QDialog *dlg = new QDialog(myOccView); //建立堆区，防止一闪而过
    dlg->setWindowFlags(Qt::Dialog | Qt::CustomizeWindowHint);

    dlg->resize(500, 250);
    dlg->setWindowTitle("构造圆环");
    dlg->setAttribute(Qt::WA_DeleteOnClose); // 55号属性
    dlg->move(200, 200);
    QVBoxLayout *layout = new QVBoxLayout(dlg);
    layout->setSpacing(20); // 设置布局中的空间大小为20像素
    layout->setContentsMargins(5, 5, 5, 5); // 设置布局的边距为5像素

    // 设置立方体位置文本
    QLabel *text1 = new QLabel("设置圆环下底面中心位置:");
    text1->setAlignment(Qt::AlignLeft | Qt::AlignVCenter); // 设置文本左对齐
    layout->addWidget(text1);

    // 位置
    QHBoxLayout *spinBoxLayout1 = new QHBoxLayout();
    QLabel *label1 = new QLabel("X:");
    label1->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox1 = new QDoubleSpinBox();
    QLabel *label2 = new QLabel("Y:");
    label2->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox2 = new QDoubleSpinBox();
    QLabel *label3 = new QLabel("Z:");
    label3->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox3 = new QDoubleSpinBox();
    QSizePolicy spLabel(QSizePolicy::Fixed, QSizePolicy::Preferred); // 设置标签的大小策略
    label1->setSizePolicy(spLabel);
    label2->setSizePolicy(spLabel);
    label3->setSizePolicy(spLabel);
    spinBoxLayout1->addWidget(label1);
    spinBoxLayout1->addWidget(doubleSpinBox1);
    spinBoxLayout1->addWidget(label2);
    spinBoxLayout1->addWidget(doubleSpinBox2);
    spinBoxLayout1->addWidget(label3);
    spinBoxLayout1->addWidget(doubleSpinBox3);
    layout->addLayout(spinBoxLayout1);

    // 设置圆柱大小
    QLabel *text2 = new QLabel("设置圆柱/圆盘相关参数:");
    text2->setAlignment(Qt::AlignLeft | Qt::AlignVCenter); // 设置文本左对齐
    layout->addWidget(text2);

    // 大小（立方体长宽高）
    QHBoxLayout *spinBoxLayout2 = new QHBoxLayout();
    QLabel *label4 = new QLabel("外半径:");
    label4->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox4 = new QDoubleSpinBox();
    QLabel *label5 = new QLabel("内半径:");
    label5->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox5 = new QDoubleSpinBox();
    QLabel *label6 = new QLabel("截取部分:");
    label6->setAlignment(Qt::AlignRight | Qt::AlignVCenter); // 设置标签右对齐
    QDoubleSpinBox *doubleSpinBox6 = new QDoubleSpinBox();
    label4->setSizePolicy(spLabel);
    label5->setSizePolicy(spLabel);
    label6->setSizePolicy(spLabel);
    spinBoxLayout2->addWidget(label4);
    spinBoxLayout2->addWidget(doubleSpinBox4);
    spinBoxLayout2->addWidget(label5);
    spinBoxLayout2->addWidget(doubleSpinBox5);
    spinBoxLayout2->addWidget(label6);
    spinBoxLayout2->addWidget(doubleSpinBox6);
    layout->addLayout(spinBoxLayout2);

    layout->addStretch();

    doubleSpinBox1->setRange(-100,100);
    doubleSpinBox2->setRange(-100,100);
    doubleSpinBox3->setRange(-100,100);
    doubleSpinBox4->setRange(1e-4,100); //建模长方体长宽高最小为1e-4
    doubleSpinBox5->setRange(1e-4,100);
    doubleSpinBox6->setRange(0,360);
    doubleSpinBox1->setSingleStep(0.01);
    doubleSpinBox2->setSingleStep(0.01);
    doubleSpinBox3->setSingleStep(0.01);
    doubleSpinBox4->setSingleStep(0.01);
    doubleSpinBox5->setSingleStep(0.01);
    doubleSpinBox6->setSingleStep(1);
    doubleSpinBox4->setValue(0.3);
    doubleSpinBox5->setValue(0.1);
    doubleSpinBox6->setValue(360);
    // 添加按钮
    QHBoxLayout *buttonLayout = new QHBoxLayout();
    QPushButton *okButton=new QPushButton("确定");
    okButton->setFixedWidth(150); // 设置按钮宽度为100像素
    buttonLayout->addWidget(okButton);
    QPushButton *cancelButton = new QPushButton("取消");
    cancelButton->setFixedWidth(150); // 设置按钮宽度为100像素
    buttonLayout->addWidget(cancelButton);
    layout->addLayout(buttonLayout);

    layout->addStretch();

    dlg->show();

    gp_Ax2 anAxis;
    anAxis.SetLocation(gp_Pnt(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value())));
    TopoDS_Shape aTopoCylinder = BRepPrimAPI_MakeTorus(anAxis,doubleSpinBox4->value(), doubleSpinBox5->value(), doubleSpinBox6->value()/360*2*M_PI).Shape();
    newModel myModel;
    myModel.shape = new AIS_Shape(aTopoCylinder);
    myModel.Id = "temp";
    currentExistModel.append(myModel);
    myModel.shape->SetTransparency(0.7);
    myModel.shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
    myOccView->getContext()->Display(myModel.shape, Standard_True);
    myOccView->fitAll();

    // 点击确定按钮，完成建模
    connect(okButton,&QPushButton::clicked,[=,&currentExistModel](){
        myOccView->getContext()->Remove(currentExistModel.last().shape,Standard_False);
        gp_Ax2 anAxis;
        anAxis.SetLocation(gp_Pnt(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value())));
        TopoDS_Shape aTopoCylinder = BRepPrimAPI_MakeTorus(anAxis,doubleSpinBox4->value(), doubleSpinBox5->value(), doubleSpinBox6->value()/360*2*M_PI).Shape();
        currentExistModel.last().shape=new AIS_Shape(aTopoCylinder);
//        currentExistModel.last().shape->Shape()
        QString type="圆柱/圆盘";
        currentExistModel.last().Id=type.append(QString::number(currentExistModel.size()));
        //currentExistModel.last().shape->SetTransparency(0.7);
        currentExistModel.last().shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
        myOccView->getContext()->Display(currentExistModel.last().shape, Standard_True);
        myOccView->Redraw();
        dlg->close();
        myOccQt->createTreeNode();
    });
    // 点击取消按钮，取消建模(混合使用引用捕获和值捕获方式,dlg采用引用捕获会闪退)
    connect(cancelButton,&QPushButton::clicked,[=,&currentExistModel](){
        if(!currentExistModel.isEmpty()&&currentExistModel.last().Id=="temp"){
            myOccView->getContext()->Remove(currentExistModel.last().shape,Standard_False);
//            delete currentExistModel.last().shape; // 释放指针指向的内存
//            currentExistModel.last().shape = nullptr; // 将指针设为 nullptr(这里会闪退)
            currentExistModel.removeLast(); // 删除最后一项
        }
        dlg->close();
    });
    // 使用 auto 关键字来声明 lambda 表达式的类型，并将其存储在一个变量中
    auto myLambda=[=,&currentExistModel](){
        if(!currentExistModel.isEmpty()&&currentExistModel.last().Id=="temp"){
            myOccView->getContext()->Remove(currentExistModel.last().shape,Standard_False);
            gp_Ax2 anAxis;
            anAxis.SetLocation(gp_Pnt(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value())));
            TopoDS_Shape aTopoCylinder = BRepPrimAPI_MakeTorus(anAxis,doubleSpinBox4->value(), doubleSpinBox5->value(), doubleSpinBox6->value()/360*2*M_PI).Shape();
            currentExistModel.last().shape=new AIS_Shape(aTopoCylinder);
            currentExistModel.last().shape->SetTransparency(0.7);
            currentExistModel.last().shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
            myOccView->getContext()->Display(currentExistModel.last().shape, Standard_True);
            myOccView->Redraw();
        }
        else{
            gp_Ax2 anAxis;
            anAxis.SetLocation(gp_Pnt(gp_Pnt(doubleSpinBox1->value(),doubleSpinBox2->value(),doubleSpinBox3->value())));
            TopoDS_Shape aTopoCylinder = BRepPrimAPI_MakeTorus(anAxis,doubleSpinBox4->value(), doubleSpinBox5->value(), doubleSpinBox6->value()/360*2*M_PI).Shape();
            newModel myModel;
            myModel.shape = new AIS_Shape(aTopoCylinder);
            myModel.Id = "temp";
            currentExistModel.append(myModel);
            myModel.shape->SetTransparency(0.7);
            myModel.shape->SetColor(Quantity_Color(0.5,0.5,0.5,Quantity_TOC_RGB));
            myOccView->getContext()->Display(myModel.shape, Standard_True);
            myOccView->Redraw();
        }
    };
    // 通过微调框控件控制建模的参数，此时模型为透明的，表示未确定完成建模
    void(QDoubleSpinBox:: *dspsingle)(double)=&QDoubleSpinBox::valueChanged;
    connect(doubleSpinBox1,dspsingle,myLambda);
    connect(doubleSpinBox2,dspsingle,myLambda);
    connect(doubleSpinBox3,dspsingle,myLambda);
    connect(doubleSpinBox4,dspsingle,myLambda);
    connect(doubleSpinBox5,dspsingle,myLambda);
    connect(doubleSpinBox6,dspsingle,myLambda);
}
