#include "robot.h"
#include <QElapsedTimer>                //用于计时
#include "teachwidget.h"
#include "weldinformation.h"
#include "readmodel.h"
#include "occQt.h"
#include <GeomAPI_Interpolate.hxx>
#include <Geom_BSplineCurve.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <GC_MakeSegment.hxx>

robot::robot(const QString& filePath,OccView* occView)
{
    ConfigurationReader configReader(filePath+"/robot_config.json");
    this->filePath=filePath;
    configReader.init(); //初始化
    myoccView=occView;
    robotName=configReader.readRobotname(); //读取机器人/末端执行器型号
    modelKind=configReader.readModelKind(); //读取模型类型
    // 读取模型文件类型
    modelFileType=configReader.readModelFileType();
    if(modelKind=="robot")  //如果读取的模型是robot
    {
        // 读取DH参数
        theta=configReader.readDH_theta();
        d=configReader.readDH_d();
        a=configReader.readDH_a();
        alpha=configReader.readDH_alpha();
        DOF=configReader.readDOF(); //读取机器人自由度数目
        //初始化当前关节角
        for(int i=0;i<DOF;i++)
        {currentQ.append(0);}
        kind=configReader.readKind(); //读取机器人关节类型
        velmax=configReader.readVelmax(); //读取机器人运行关节范围
        for(int i=0;i<velmax.size();i++)
        {
            accelmax.append(velmax[i]/0.1);
        }
        linear_velmax=1.0;
        //读取机器人关节速度
        for(int i=0;i<DOF;i++) maxangle.append(configReader.readMaxangle(i));
        //读取机器人相对于大地坐标系的位置
        T0=configReader.readT0();
    //    qDebug()<<kind;
    //    for(int i=0;i<6;i++){
    //        qDebug()<<velmax.at(i);
    //    }
        readAllLinks(filePath.toStdString().c_str()); //读取机器人关节文件（stl）
    }
    else if(modelKind=="endtool") //如果读取的模型是endtool
    {
        DOF=configReader.readDOF(); //读取末端执行器自由度
        T0=configReader.readT0();   //读取机器人相对于大地坐标系的位置
        readAllLinks(filePath.toStdString().c_str()); //读取机器人关节文件（stl）
    }
    else if(modelKind=="equipment") //如果读取的模型是equipment
    {
        DOF=configReader.readDOF();
        T0=configReader.readT0();   //读取工件相对于大地坐标系的位置
        readAllLinks(filePath.toStdString().c_str()); //读取工件模型文件
    }

}

void robot::readStep()
{
//    //读取STEP文件
//    STEPControl_Reader reader;
//    reader.ReadFile("D:\\tmp\\occQt-master\\Robot\\ABB\\IRB120\\STEP Files\\IRB120_3-58_IRB5_rev1_STEP_c\\IRB120_3-58_IRC5_rev1.STEP");
//    //检查文件加载状态
//    reader.PrintCheckLoad(Standard_False,IFSelect_ItemsByEntity);
//    //加载STEP文件
//    Standard_Integer NbRoots = reader.NbRootsForTransfer();// 获取可转移根的数量
//    Standard_Integer num = reader.TransferRoots();//翻译所有可转换的根，并返回//成功翻译的次数

//    //读取到TopoDS_Shape结构中
//    TopoDS_Shape aShape = reader.OneShape();
//    Handle(AIS_Shape) myAISSphere = new AIS_Shape(aShape);
//    myOccView->getContext()->Display(myAISSphere, Standard_False);
//    //myAISSphere->SetColor(Quantity_NOC_CYAN);//设置模型颜色

//    //设置边界线条
//    myOccView->getContext()->DefaultDrawer()->SetFaceBoundaryDraw(true);
//    myOccView->getContext()->DefaultDrawer()->SetFaceBoundaryAspect(
//                new Prs3d_LineAspect(Quantity_NOC_CYAN, Aspect_TOL_SOLID, 1.0));
//    myOccView->getContext()->DefaultDrawer()->SetIsoOnTriangulation(true);    //（显示线框）
}

//TopoDS_Shape robot::readSingleLink(Standard_CString filePath)
//{
//    StlAPI_Reader aReader_Stl;
//    TopoDS_Shape shape_Stl;
//    bool isread=aReader_Stl.Read(shape_Stl, filePath);
//    qDebug()<<filePath+isread;
//    Handle(AIS_Shape) myAISShape=new AIS_Shape(shape_Stl);
//    return shape_Stl;
//}

void robot::readAllLinks(Standard_CString filePath)
{
    //qDebug()<<filePath;
    for(int i=0;i<=DOF;i++)
    {
        QString linkPath=QString::fromUtf8(filePath)+"/"+modelFileType.toLower()+"/link"+QString::number(i)+"."+modelFileType;
        qDebug()<<linkPath;
        AIS_Shape* myais_shape;
        if(modelFileType.toLower()=="stl")
        {
            links.append(ReadModel::readStlModel(linkPath.toStdString().c_str()));
            myais_shape=new AIS_Shape(ReadModel::readStlModel(linkPath.toStdString().c_str()));
        }
        else if(modelFileType.toLower()=="step")
        {
            links.append(ReadModel::readStepModel(linkPath.toStdString().c_str()));
            myais_shape=new AIS_Shape(ReadModel::readStepModel(linkPath.toStdString().c_str()));
        }
        displinks.append(myais_shape);
        //displinks.push_back(AIS_Shape(readSingleLink(linkPath.toStdString().c_str())));
        //displinks.append(AIS_Shape(readSingleLink(linkPath.toStdString().c_str())));
    }
}

void robot::dispLinks()
{
    //myoccView->getContext()->EraseAll(Standard_True); //标记模型为待擦除状态
    gp_Trsf T=T0; //变换初始化
    if(!isHaveDrawBase)
    {
        myoccView->getContext()->Remove(displinks[0],Standard_False);
        BRepBuilderAPI_Transform myBRepTransformation(links[0],T0);
        //links[0]=myBRepTransformation.Shape();
        displinks[0]=new AIS_Shape(myBRepTransformation.Shape());
     //    Handle(AIS_Shape) myStl=new AIS_Shape(links[0]);
        myoccView->getContext()->Display(displinks[0],Standard_False);
        isHaveDrawBase=Standard_True;
    }
    for(int i=1;i<=DOF;i++)
    {
        myoccView->getContext()->Remove(displinks[i],Standard_False);
    }
    if(isHaveTool) myoccView->getContext()->Remove(tool->displinks[0],Standard_False);
    //myoccView->getContext()->Remove(links[0],Standard_False);

    for(int i=0;i<DOF;i++)
    {
        T=T*rotz(currentQ[i]+theta[i])*transl(gp_Vec(0,0,d[i]))*transl(gp_Vec(a[i],0,0))*rotx(alpha[i]);
        BRepBuilderAPI_Transform myBRepTransformation(links[i+1],T);
        //links[i+1]=myBRepTransformation.Shape();
//         Handle(AIS_Shape) myStl=new AIS_Shape(myBRepTransformation.Shape());
        displinks[i+1]=new AIS_Shape(myBRepTransformation.Shape());
        myoccView->getContext()->Display(displinks[i+1],Standard_False);
    }
    T06=T;

//    for (AIS_Shape* shape : displinks) {
//        delete shape;
//    }

//    displinks.clear();  // 清空 QVector

    //BRepBuilderAPI_Transform myBRepTransformation(links[6],rotx(60*M_PI/180));
    //TopoDS_Shape a=myBRepTransformation.ModifiedShape(links[6]);
    //myBRepTransformation.Modified(links[0]);
    //links[6]=myBRepTransformation.Shape();

//    for(int i=0;i<=DOF;i++)
//    {
//        Handle(AIS_Shape) myStl=new AIS_Shape(links[i]);
//        myoccView->getContext()->Display(myStl,Standard_False);
//    }
//    Handle(AIS_Shape) myStl=new AIS_Shape(myBRepTransformation.Shape()); //不是？我不加.shape()你也不报错？
//    occView->getContext()->Display(myStl,Standard_False);

    if(isHaveTool)  //绘制末端执行器
    {
        BRepBuilderAPI_Transform myBRepTransformation(tool->links[0],T06);
        TCP=T06*tool->T0;
        tool->displinks[0]=new AIS_Shape(myBRepTransformation.Shape());
        myoccView->getContext()->Display(tool->displinks[0],Standard_False);
    }
    else
    {
        TCP=T06;
        //tool->T0.SetValues(1,0,0,0,0,1,0,0,0,0,1,0);
    }
//    std::cout<<RelatedMath::occ2eigen(TCP);
//    std::cout<<RelatedMath::tr2rpy(RelatedMath::occ2eigen(TCP));
    rpy = RelatedMath::tr2rpy(RelatedMath::occ2eigen(TCP));
//    std::cout<<rpy;
    if(isTheFirstDraw)
    {
        myoccView->fitAll(); //如果是第一次绘制，则进行视角调整（调整视图和深度）并重新绘制
        isTheFirstDraw=Standard_False;
    }
    else
    {
        myoccView->Redraw(); //若不是第一次绘制，则认为视角已经调整好了，直接重新绘制
    }
}

void robot::dispTool(void)
{
    BRepBuilderAPI_Transform myBRepTransformation(tool->links[0],T06);
    TCP=T06*tool->T0;
    rpy = RelatedMath::tr2rpy(RelatedMath::occ2eigen(TCP));
//    std::cout<<RelatedMath::occ2eigen(TCP);
    tool->displinks[0]=new AIS_Shape(myBRepTransformation.Shape());
    myoccView->getContext()->Display(tool->displinks[0],Standard_False);
    myoccView->Redraw();
}

void robot::disEquipment()
{
    BRepBuilderAPI_Transform myBRepTransformation(equipment.last()->links[0],equipment.last()->T0);
    equipment.last()->displinks[0]=new AIS_Shape(myBRepTransformation.Shape());
    myoccView->getContext()->Display(equipment.last()->displinks[0],Standard_False);
    myoccView->Redraw();

}

// 机器人正运动学计算
Eigen::Matrix<double,4,4> robot::forwardkinematic(QVector<Standard_Real> Q,bool isTCP)
{
    gp_Trsf T=T0;
    for(int i=0;i<DOF;i++)
    {
        T=T*rotz(Q[i]+theta[i])*transl(gp_Vec(0,0,d[i]))*transl(gp_Vec(a[i],0,0))*rotx(alpha[i]);
    }
    if(isTCP&&isHaveTool) return RelatedMath::occ2eigen(T*tool->T0);
    else return RelatedMath::occ2eigen(T);
}

// 机器人逆解计算，以IRB120为例,返回8组逆解（8×6的矩阵）
Eigen::Matrix<Standard_Real,8,6> robot::inverkinematic(Eigen::Matrix4d T06temp)
{
    Eigen::Matrix4d T0_temp = RelatedMath::occ2eigen(T0);
    Eigen::Matrix4d T06_temp;

    if(T06temp.isIdentity()) // 使用当前类中的变换矩阵计算逆解
    {
        T06_temp = RelatedMath::occ2eigen(T06);
    }
    else                     // 使用指定变换矩阵计算逆解
    {
        T06=RelatedMath::eigen2occ(T06temp);
        T06_temp = RelatedMath::occ2eigen(T06);
//        T06_temp=T06temp;
    }
    T06_temp=T0_temp.inverse()*T06_temp;
    T06_temp(0,3)=T06_temp(0,3)*1000;
    T06_temp(1,3)=T06_temp(1,3)*1000;
    T06_temp(2,3)=T06_temp(2,3)*1000;
    Eigen::Matrix<Standard_Real,8,6> q_arr;
    q_arr.fill(0); //初始化

    Standard_Real w_x=T06_temp(0,3)-d[5]*1000*T06_temp(0,2);
    Standard_Real w_y=T06_temp(1,3)-d[5]*1000*T06_temp(1,2);
    Standard_Real w_z=T06_temp(2,3)-d[5]*1000*T06_temp(2,2);
    // theta1求解
    q_arr.block<4,1>(0,0).setConstant(atan2(0,sqrt(pow(w_x,2)+pow(w_y,2)))-atan2(-w_y,w_x));
    q_arr.block<4,1>(4,0).setConstant(atan2(0,-sqrt(pow(w_x,2)+pow(w_y,2)))-atan2(-w_y,w_x));
    // theta2求解
    Standard_Real A1=w_x*cos(q_arr(0,0))+w_y*sin(q_arr(0,0))-a[0]*1000;
    Standard_Real A2=w_x*cos(q_arr(4,0))+w_y*sin(q_arr(4,0))-a[0]*1000;
    Standard_Real B=w_z-d[0]*1000;
    Standard_Real C1=(pow(A1,2)+pow(B,2)+pow(a[1]*1000,2)-pow(a[2]*1000,2)-pow(d[3]*1000,2))/(a[1]*1000*2);
    Standard_Real C2=(pow(A2,2)+pow(B,2)+pow(a[1]*1000,2)-pow(a[2]*1000,2)-pow(d[3]*1000,2))/(a[1]*1000*2);
    //std::cout<<pow(A1,2)+pow(B,2)-pow(C1,2);
    if((pow(A1,2)+pow(B,2)-pow(C1,2)<0)||(pow(A2,2)+pow(B,2)-pow(C2,2)<0))
    {
        return q_arr.setZero();
    }
    q_arr.block<2,1>(0,1).setConstant(atan2(C1,sqrt(pow(A1,2)+pow(B,2)-pow(C1,2)))-atan2(B,A1));
    q_arr.block<2,1>(2,1).setConstant(atan2(C1,-sqrt(pow(A1,2)+pow(B,2)-pow(C1,2)))-atan2(B,A1));
    q_arr.block<2,1>(4,1).setConstant(atan2(C2,sqrt(pow(A2,2)+pow(B,2)-pow(C2,2)))-atan2(B,A2));
    q_arr.block<2,1>(6,1).setConstant(atan2(C2,-sqrt(pow(A2,2)+pow(B,2)-pow(C2,2)))-atan2(B,A2));
    // theta3求解
    Standard_Real D1_1=A1-a[1]*1000*sin(q_arr(0,1));
    Standard_Real D1_2=A1-a[1]*1000*sin(q_arr(2,1));
    Standard_Real E1_1=B-a[1]*1000*cos(q_arr(0,1));
    Standard_Real E1_2=B-a[1]*1000*cos(q_arr(2,1));
    q_arr.block<2,1>(0,2).setConstant(atan2(a[2]*1000*D1_1-d[3]*1000*E1_1,a[2]*1000*E1_1+d[3]*1000*D1_1)-q_arr(0,1));
    q_arr.block<2,1>(2,2).setConstant(atan2(a[2]*1000*D1_2-d[3]*1000*E1_2,a[2]*1000*E1_2+d[3]*1000*D1_2)-q_arr(2,1));
    Standard_Real D2_1=A2-a[1]*1000*sin(q_arr(4,1));
    Standard_Real D2_2=A2-a[1]*1000*sin(q_arr(6,1));
    Standard_Real E2_1=B-a[1]*1000*cos(q_arr(4,1));
    Standard_Real E2_2=B-a[1]*1000*cos(q_arr(6,1));
    q_arr.block<2,1>(4,2).setConstant(atan2(a[2]*1000*D2_1-d[3]*1000*E2_1,a[2]*1000*E2_1+d[3]*1000*D2_1)-q_arr(4,1));
    q_arr.block<2,1>(6,2).setConstant(atan2(a[2]*1000*D2_2-d[3]*1000*E2_2,a[2]*1000*E2_2+d[3]*1000*D2_2)-q_arr(6,1));
    // theta5求解
    for(int i=0;i<4;i++)
    {
        Eigen::Matrix3d T36=calT36(q_arr.block<1,3>(2*i,0));
        q_arr(2*i,4)=atan2(sqrt(pow(T36(0,2),2)+pow(T36(1,2),2)),T36(2,2));
        q_arr(2*i+1,4)=atan2(-sqrt(pow(T36(0,2),2)+pow(T36(1,2),2)),T36(2,2));
    }
    // theta4和theta6求解
    for(int i=0;i<8;i++)
    {
        Eigen::Matrix3d T36=calT36(q_arr.block<1,3>(i,0));
        if(sin(q_arr(i,4))==0)  // 机器人处于奇异位置
        {
            // 机器人处于奇异位置，需要根据实际情况选取适当的值
            q_arr(i,3)=0;
            q_arr(i,5)=atan2(T36(0,1),-T36(1,1));
        }
        else
        {
            q_arr(i,3)=atan2(-T36(1,2)/sin(q_arr(i,4)),-T36(0,2)/sin(q_arr(i,4)));
            q_arr(i,5)=atan2(T36(2,1)/sin(q_arr(i,4)),-T36(2,0)/sin(q_arr(i,4)));
        }
    }
    return q_arr;

}



Eigen::Matrix3d robot::calT36(Eigen::Matrix<double,1,3> q1_3)
{
    gp_Trsf T01=rotz(q1_3(0,0)+theta[0])*transl(gp_Vec(0,0,d[0]))*transl(gp_Vec(a[0],0,0))*rotx(alpha[0]);
    gp_Trsf T12=rotz(q1_3(0,1)+theta[1])*transl(gp_Vec(0,0,d[1]))*transl(gp_Vec(a[1],0,0))*rotx(alpha[1]);
    gp_Trsf T23=rotz(q1_3(0,2)+theta[2])*transl(gp_Vec(0,0,d[2]))*transl(gp_Vec(a[2],0,0))*rotx(alpha[2]);
    Eigen::Matrix4d T06_temp = RelatedMath::occ2eigen(T06);
    Eigen::Matrix4d T01_temp = RelatedMath::occ2eigen(T01);
    Eigen::Matrix4d T12_temp = RelatedMath::occ2eigen(T12);
    Eigen::Matrix4d T23_temp = RelatedMath::occ2eigen(T23);
    return T23_temp.block<3,3>(0,0).inverse()*T12_temp.block<3,3>(0,0).inverse()*T01_temp.block<3,3>(0,0).inverse()*T06_temp.block<3,3>(0,0);
}

void robot::MoveJ(QVector<Standard_Real> targetQ)
{
    Standard_Real maxQStep=0;
    for(int i=0;i<DOF;i++)
    {
        if(abs(targetQ[i]-currentQ[i])>maxQStep) maxQStep=abs(targetQ[i]-currentQ[i]);
    }
    QVector<Eigen::VectorXd> q_trajectory;
    for(int i=0;i<DOF;i++)
    {
        Eigen::VectorXd trajectory =Eigen::VectorXd::LinSpaced(qRound(maxQStep*180/M_PI*2), currentQ[i], targetQ[i]);
        q_trajectory.append(trajectory);
    }

    Eigen::Matrix4d T=RelatedMath::occ2eigen(TCP);
    gp_Pnt start_p(T(0,3), T(1,3), T(2,3));
    for(int i=1;i<qRound(maxQStep*180/M_PI*2);i++)
    {
        currentQ.clear();
        for(int j=0;j<DOF;j++)
        {
            currentQ.append(q_trajectory[j][i]);
        }
//        qDebug()<<"q2:"<<currentQ[2]*180/M_PI;
//        qDebug()<<"q5:"<<currentQ[5]*180/M_PI;
        QCoreApplication::processEvents();   //不停地处理事件，让程序保持响应
        dispLinks();
        updataTeachWidget1();
        updataTeachWidget2();
        updataCurrentPosDock();
        Eigen::Matrix4d T=RelatedMath::occ2eigen(TCP);
        gp_Pnt end_p(T(0,3), T(1,3), T(2,3));
        Handle(Geom_TrimmedCurve) segmentCurve = GC_MakeSegment(start_p,end_p);

        start_p.SetXYZ(gp_XYZ(T(0,3), T(1,3), T(2,3)));
        BRepBuilderAPI_MakeEdge edge(segmentCurve);
        Handle(AIS_Shape) aisshape=new AIS_Shape(edge);
        myoccView->getContext()->Display(aisshape,Standard_True);

    }
//    currentQ.clear();
//    currentQ=targetQ;
//    std::cout<<currentQ[2];
//    updataTeach();
//    QCoreApplication::processEvents();   //不停地处理事件，让程序保持响应
//    dispLinks();
}

void robot::MoveJ(Eigen::Matrix<double,4,4> TCP_eigen)
{
    Eigen::Matrix4d Tool;
    if(isHaveTool)
        Tool=RelatedMath::occ2eigen(tool->T0);
    else
    {
        gp_Trsf trsf;
        trsf.SetValues(1,0,0,0,0,1,0,0,0,0,1,0);
        Tool=RelatedMath::occ2eigen(trsf);
    }
    T06=RelatedMath::eigen2occ(TCP_eigen*Tool.inverse());
    Eigen::Matrix<double,8,6> q_arr = inverkinematic();
//    if(q_arr.isZero())
//    {
//        currentRobot->updataTeachWidget1();
//        currentRobot->updataCurrentPosDock();
//        return;
//    }

    int index = RelatedMath::Find_the_nearest_inverse_solution(q_arr,currentQ);
    QVector<Standard_Real> targetQ;
    for(int i=0;i<DOF;i++)
    {
        targetQ.append(q_arr(index,i));
    }

    Standard_Real maxQStep=0;
    for(int i=0;i<DOF;i++)
    {
        if(abs(targetQ[i]-currentQ[i])>maxQStep) maxQStep=abs(targetQ[i]-currentQ[i]);
    }
    QVector<Eigen::VectorXd> q_trajectory;
    for(int i=0;i<DOF;i++)
    {
        Eigen::VectorXd trajectory =Eigen::VectorXd::LinSpaced(qRound(maxQStep*180/M_PI), currentQ[i], targetQ[i]);
        q_trajectory.append(trajectory);
    }

    Eigen::Matrix4d T=RelatedMath::occ2eigen(TCP);
    gp_Pnt start_p(T(0,3), T(1,3), T(2,3));
    for(int i=1;i<qRound(maxQStep*180/M_PI);i++)
    {
        currentQ.clear();
        for(int j=0;j<DOF;j++)
        {
            currentQ.append(q_trajectory[j][i]);
        }
        QCoreApplication::processEvents();   //不停地处理事件，让程序保持响应
        dispLinks();
        updataTeachWidget1();
        updataTeachWidget2();
        updataCurrentPosDock();
        Eigen::Matrix4d T=RelatedMath::occ2eigen(TCP);
        gp_Pnt end_p(T(0,3), T(1,3), T(2,3));
        Handle(Geom_TrimmedCurve) segmentCurve = GC_MakeSegment(start_p,end_p);

        start_p.SetXYZ(gp_XYZ(T(0,3), T(1,3), T(2,3)));
        BRepBuilderAPI_MakeEdge edge(segmentCurve);
        Handle(AIS_Shape) aisshape=new AIS_Shape(edge);
        myoccView->getContext()->Display(aisshape,Standard_False);

    }
}

void robot::MoveL(Eigen::Matrix<double,4,4> targetTCP,Standard_Boolean isPriorityComputationSequence)
{
    Eigen::Matrix4d currentTCP=RelatedMath::occ2eigen(TCP);  //机器人当前的运动学正解
    Eigen::Vector3d currentP(currentTCP.block<3,1>(0,3));          //机器人当前末端坐标
    Eigen::Vector4d currentQU(Eigen::Quaterniond(currentTCP.block<3,3>(0,0)).coeffs()); //机器人当前姿态四元数
    Eigen::Vector3d targetP(targetTCP.block<3,1>(0,3));          //机器人当前末端坐标
    Eigen::Vector4d targetQU(Eigen::Quaterniond(targetTCP.block<3,3>(0,0)).coeffs()); //机器人当前姿态四元数
    // 计算方向矢量 u
    double distance=(targetP-currentP).norm();



    Eigen::Vector3d u = (targetP - currentP).normalized();
    Eigen::VectorXd pos =Eigen::VectorXd::LinSpaced(qRound(distance/0.005), 0, distance);

    Eigen::Matrix4d T=RelatedMath::occ2eigen(TCP);
    gp_Pnt start_p(T(0,3), T(1,3), T(2,3));
    for(double i=0;i<pos.size();i++)
    {

        Eigen::Vector3d pj=currentP+u*pos(int(i));
//        double t=i/pos.size();
        Eigen::Vector4d Qm=slerp(currentQU,targetQU,i/pos.size(),0.01);
//        std::cout<<"i="<<2/115;

        currentTCP.block<3,3>(0,0)=Eigen::Quaterniond(Qm).toRotationMatrix();
        currentTCP.block<3,1>(0,3)=pj;
//        if(isHaveTool)
//        T06=RelatedMath::eigen2occ(currentTCP*RelatedMath::occ2eigen(tool->T0).inverse());
        Eigen::Matrix<double,8,6> q_arr=inverkinematic(currentTCP*RelatedMath::occ2eigen(tool->T0).inverse());
        if(q_arr.isZero())
        {
            return;
        }
        int index=RelatedMath::Find_the_nearest_inverse_solution(q_arr,currentQ);
        currentQ.clear();
        for(int i=0;i<DOF;i++)
        {
            currentQ.append(q_arr(index,i));
        }
        QCoreApplication::processEvents();   //不停地处理事件，让程序保持响应
        //std::cout<<q_arr;
        dispLinks();
        updataTeachWidget1();
        updataTeachWidget2();
        updataCurrentPosDock();

        Eigen::Matrix4d T=RelatedMath::occ2eigen(TCP);
        gp_Pnt end_p(T(0,3), T(1,3), T(2,3));
        Handle(Geom_TrimmedCurve) segmentCurve = GC_MakeSegment(start_p,end_p);

        start_p.SetXYZ(gp_XYZ(T(0,3), T(1,3), T(2,3)));
        BRepBuilderAPI_MakeEdge edge(segmentCurve);
        Handle(AIS_Shape) aisshape=new AIS_Shape(edge);
        myoccView->getContext()->Display(aisshape,Standard_False);
    }

}

void robot::getTeach(teachWidget* teachwidget1,teachWidget* teachwidget2)
{
    this->teachwidget1=teachwidget1;
    this->teachwidget2=teachwidget2;

}

void robot::getCurrentPosDock(QTableWidget* TableQWidget)
{
    this->TableQWidget=TableQWidget;
}

void robot::updataTeachWidget1()
{
    teachwidget1->q1->discon();
    teachwidget1->q2->discon();
    teachwidget1->q3->discon();
    teachwidget1->q4->discon();
    teachwidget1->q5->discon();
    teachwidget1->q6->discon();

    teachwidget1->q1->setNum(currentQ[0]*180/M_PI);
    teachwidget1->q2->setNum(currentQ[1]*180/M_PI);
    teachwidget1->q3->setNum(currentQ[2]*180/M_PI);
    teachwidget1->q4->setNum(currentQ[3]*180/M_PI);
    teachwidget1->q5->setNum(currentQ[4]*180/M_PI);
    teachwidget1->q6->setNum(currentQ[5]*180/M_PI);

    teachwidget1->q1->con();
    teachwidget1->q2->con();
    teachwidget1->q3->con();
    teachwidget1->q4->con();
    teachwidget1->q5->con();
    teachwidget1->q6->con();

}

void robot::updataTeachWidget2()
{
    teachwidget2->q1->discon();
    teachwidget2->q2->discon();
    teachwidget2->q3->discon();
    teachwidget2->q4->discon();
    teachwidget2->q5->discon();
    teachwidget2->q6->discon();
    Eigen::Matrix4d T=RelatedMath::occ2eigen(TCP);
    Eigen::Vector3d rpy=RelatedMath::rad2deg(RelatedMath::tr2rpy(T));
    teachwidget2->q1->setNum(T(0,3)*1000);
    teachwidget2->q2->setNum(T(1,3)*1000);
    teachwidget2->q3->setNum(T(2,3)*1000);
    teachwidget2->q4->setNum(rpy(0));
    teachwidget2->q5->setNum(rpy(1));
    teachwidget2->q6->setNum(rpy(2));

    teachwidget2->q1->con();
    teachwidget2->q2->con();
    teachwidget2->q3->con();
    teachwidget2->q4->con();
    teachwidget2->q5->con();
    teachwidget2->q6->con();
}

void robot::updataCurrentPosDock()
{
    Eigen::Matrix4d T=RelatedMath::occ2eigen(TCP);
    Eigen::Vector3d rpy=RelatedMath::rad2deg(RelatedMath::tr2rpy(T));
    QTableWidgetItem *headerItem1 = new QTableWidgetItem(QString::number(T(0,3)*1000, 'f', 3));
    QTableWidgetItem *headerItem2 = new QTableWidgetItem(QString::number(T(1,3)*1000, 'f', 3));
    QTableWidgetItem *headerItem3 = new QTableWidgetItem(QString::number(T(2,3)*1000, 'f', 3));
    QTableWidgetItem *headerItem4 = new QTableWidgetItem(QString::number(rpy(0), 'f', 3));
    QTableWidgetItem *headerItem5 = new QTableWidgetItem(QString::number(rpy(1), 'f', 3));
    QTableWidgetItem *headerItem6 = new QTableWidgetItem(QString::number(rpy(2), 'f', 3));
    headerItem1->setTextAlignment(Qt::AlignCenter);
    headerItem2->setTextAlignment(Qt::AlignCenter);
    headerItem3->setTextAlignment(Qt::AlignCenter);
    headerItem4->setTextAlignment(Qt::AlignCenter);
    headerItem5->setTextAlignment(Qt::AlignCenter);
    headerItem6->setTextAlignment(Qt::AlignCenter);
    TableQWidget->setItem(1, 0, headerItem1);
    TableQWidget->setItem(1, 1, headerItem2);
    TableQWidget->setItem(1, 2, headerItem3);
    TableQWidget->setItem(1, 3, headerItem4);
    TableQWidget->setItem(1, 4, headerItem5);
    TableQWidget->setItem(1, 5, headerItem6);
}

void robot::setWeldSeam(weldSeam weldseam)
{
    weldseam.weldSeamIndex=this->myweldSeam.size()+1;
    this->myweldSeam.append(weldseam);
}

void robot::setWeldTaskInfo(weldTaskInfo weldtaskinfo)
{
    this->myweldTaskInfo.append(weldtaskinfo);
}

void robot::setPathPoints(QVector<pathPoint> pathPoints)
{
    myPathPoints=pathPoints;
}

void robot::setGOPath(QVector<QVector3D> myGOPath)
{
    this->myGOPath=myGOPath;
}

gp_Trsf robot::rotx(Standard_Real theta)
{
    gp_Trsf theTransFormation;
    gp_Ax1 axes(gp_Pnt(0,0,0),gp_Dir(1,0,0)); //以x为旋转轴
    theTransFormation.SetRotation(axes,theta);
    return theTransFormation;
}

gp_Trsf robot::rotz(Standard_Real theta)
{
    gp_Trsf theTransFormation;
    gp_Ax1 axes(gp_Pnt(0,0,0),gp_Dir(0,0,1)); //以z为旋转轴
    theTransFormation.SetRotation(axes,theta);
    return theTransFormation;
}

gp_Trsf robot::transl(gp_Vec vec)
{
    gp_Trsf theTransFormation;
    theTransFormation.SetTranslation(vec);
    return theTransFormation;
}

Eigen::Vector4d robot::slerp(const Eigen::Vector4d& qi, const Eigen::Vector4d& qn, double t, double eps)
{
    if (t == 0.0) {
        return qi;
    } else if (t == 1.0) {
        return qn;
    } else {
        Eigen::Vector4d qm;

        double C = qi.dot(qn);  // 计算单位四元数之间的夹角的余弦值

        double theta = std::acos(C);

        if (std::abs(1 - C) <= eps) {
            // 如果夹角接近0度，使用线性插值
            qm = qi * (1 - t) + qn * t;
        } else if (std::abs(1 + C) <= eps) {
            // 如果夹角接近180度，结果未定义，无最短旋转方向
            Eigen::Quaterniond q2_Q(qi.w(), -qi.z(), qi.y(), -qi.x());
            Eigen::Vector4d q2(q2_Q.coeffs());
            qm = qi * std::sin((1 - t) * (M_PI / 2)) + q2 * std::sin(t * (M_PI / 2));
        } else {
            // 一般情况下使用SLERP公式
            qm = (qi * std::sin((1 - t) * theta) + qn * std::sin(t * theta)) / std::sin(theta);
        }

        return qm;
    }
}
