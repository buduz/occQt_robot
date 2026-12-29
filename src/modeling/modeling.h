#ifndef MODELING_H
#define MODELING_H
#include <QDebug>
#include <iostream>

#include <gp_Circ.hxx>  //描述圆的类
#include <gp_Elips.hxx> //描述椭圆的类
#include <gp_Pln.hxx>   //描述平面的类

#include <gp_Lin2d.hxx> //描述2D直线的类

#include <Geom_ConicalSurface.hxx>     //描述圆锥曲面的类
#include <Geom_ToroidalSurface.hxx>    //描述环面曲面的类
#include <Geom_CylindricalSurface.hxx> //描述圆柱曲面的类

#include <GCE2d_MakeSegment.hxx>       //2D平面上创建线段的类

#include <TopoDS.hxx>                  //用于表示和操作拓扑数据的类
#include <TopExp.hxx>                  //用于拓扑数据探索的类和函数
#include <TopExp_Explorer.hxx>
#include <TColgp_Array1OfPnt2d.hxx>    //描述2D点的数组类

#include <BRepLib.hxx>                 //用于构建和修改几何模型的实用函数

#include <BRepBuilderAPI_MakeVertex.hxx>  //创建点的类
#include <BRepBuilderAPI_MakeEdge.hxx>    //创建边的类
#include <BRepBuilderAPI_MakeWire.hxx>    //创建线的类
#include <BRepBuilderAPI_MakeFace.hxx>    //创建面的类
#include <BRepBuilderAPI_Transform.hxx>   //进行几何变换的类
#include <BRepBuilderAPI_MakePolygon.hxx> //创建多边形的类

#include <BRepPrimAPI_MakeBox.hxx>        //创建立方体的类
#include <BRepPrimAPI_MakeCone.hxx>       //创建圆锥体的类
#include <BRepPrimAPI_MakeSphere.hxx>     //创建球体的类
#include <BRepPrimAPI_MakeCylinder.hxx>   //创建圆柱体的类
#include <BRepPrimAPI_MakeTorus.hxx>      //创建圆环体的类
#include <BRepPrimAPI_MakePrism.hxx>      //创建棱柱体的类
#include <BRepPrimAPI_MakeRevol.hxx>      //创建旋转体的类

#include <BRepFilletAPI_MakeFillet.hxx>   //创建倒角的类
#include <BRepFilletAPI_MakeChamfer.hxx>  //创建倒棱的类

#include <BRepOffsetAPI_MakePipe.hxx>     //创建管道的类
#include <BRepOffsetAPI_ThruSections.hxx> //通过截面创建几何体的类

#include <BRepAlgoAPI_Cut.hxx>            //进行几何体的类
#include <BRepAlgoAPI_Fuse.hxx>           //进行几何体融合的类
#include <BRepAlgoAPI_Common.hxx>         //进行几何体求交的类

#include <AIS_Shape.hxx>                  //用于可视化几何体的类
#include <AIS_InteractiveContext.hxx>
#include <QVBoxLayout>
#include <QPushButton>


class occQt;
struct newModel {
    AIS_Shape* shape;
    QString Id;
    
};

class Modeling : public QObject
{
    Q_OBJECT
public:
    Modeling();
    static void makeBox(occQt* myOccQt,QVector<newModel>& currentExistModel);
    static void makeCone(occQt* myOccQt,QVector<newModel>& currentExistModel);
    static void makeSphere(occQt* myOccQt,QVector<newModel>& currentExistModel);
    static void makeCylinder(occQt* myOccQt,QVector<newModel>& currentExistModel);
    static void makeTorus(occQt* myOccQt,QVector<newModel>& currentExistModel);
};

#endif // MODELING_H
