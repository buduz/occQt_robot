#include "readmodel.h"
#include <qdebug.h>
#include <Interface_Static.hxx>
ReadModel::ReadModel()
{

}

TopoDS_Shape ReadModel::readStlModel(Standard_CString filePath)
{
    StlAPI_Reader aReader_Stl;
    TopoDS_Shape shape_Stl;
    bool isread=aReader_Stl.Read(shape_Stl, filePath);
    //qDebug()<<filePath+isread;
    Handle(AIS_Shape) myAISShape=new AIS_Shape(shape_Stl);
    return shape_Stl;
}

TopoDS_Shape ReadModel::readStepModel(Standard_CString filePath)
{


    //读取STEP文件
    STEPControl_Reader reader;
    reader.ReadFile(filePath);

    // 创建存储单位信息的序列对象
    TColStd_SequenceOfAsciiString unitLengthNames;
    TColStd_SequenceOfAsciiString unitAngleNames;
    TColStd_SequenceOfAsciiString unitSolidAngleNames;

    // 获取文件中的单位信息
    reader.FileUnits(unitLengthNames, unitAngleNames, unitSolidAngleNames);

    // 打印长度单位信息
    std::cout << "Length Units: " << std::endl;
    for (Standard_Integer i = 1; i <= unitLengthNames.Length(); ++i) {
        std::cout << unitLengthNames.Value(i) << std::endl;
    }

    // 设置系统长度单位为米(将1000个单位在occ中绘制成1个单位)
    if(QString(filePath).endsWith(".stp")) reader.SetSystemLengthUnit(1);
    else  reader.SetSystemLengthUnit(1000);

//    // 获取文件中的单位信息
//    reader.FileUnits(unitLengthNames, unitAngleNames, unitSolidAngleNames);

//    // 打印长度单位信息
//    std::cout << "Length Units: " << std::endl;
//    for (Standard_Integer i = 1; i <= unitLengthNames.Length(); ++i) {
//        std::cout << unitLengthNames.Value(i) << std::endl;
//    }

//    // 获取系统长度单位
//    Standard_Real systemLengthUnit = reader.SystemLengthUnit();
//    std::cout << "System Length Unit: " << systemLengthUnit << std::endl;


    //检查文件加载状态
    reader.PrintCheckLoad(Standard_False,IFSelect_ItemsByEntity);
    //加载STEP文件
    Standard_Integer NbRoots = reader.NbRootsForTransfer();// 获取可转移根的数量
    //        reader.TransferRoot()
    Standard_Integer num = reader.TransferRoots();//翻译所有可转换的根，并返回//成功翻译的次数


    //        // 在一次操作中翻译整个实体列表
    //        Standard_Integer nbtrans = reader.TransferList(list);
    //        // nbtrans 给出产生形状的列表项数

    //        // 或者逐个实体逐个翻译
    //        Standard_Integer nb = list->Length();
    //        for (Standard_Integer i = 1; i <= nb; i++) {
    //            Handle(Standard_Transient) ent = list->Value(i);
    //            Standard_Boolean OK = reader.TransferEntity(ent);
    //            // 在这里可以检查每个实体是否成功翻译
    //        }

    //读取到TopoDS_Shape结构中
    TopoDS_Shape aShape = reader.Shape(1);
    //    Handle(AIS_Shape) myAISSphere = new AIS_Shape(aShape);
    //    myOccView->getContext()->Display(myAISSphere, Standard_False);
    //    //myAISSphere->SetColor(Quantity_NOC_CYAN);//设置模型颜色

    //    //设置边界线条
    //    myOccView->getContext()->DefaultDrawer()->SetFaceBoundaryDraw(true);
    //    myOccView->getContext()->DefaultDrawer()->SetFaceBoundaryAspect(
    //                new Prs3d_LineAspect(Quantity_NOC_CYAN, Aspect_TOL_SOLID, 1.0));
    //    myOccView->getContext()->DefaultDrawer()->SetIsoOnTriangulation(true);    //（显示线框）
    return aShape;
}

void ReadModel::writeStepModel(TopoDS_Shape shape,Standard_CString filePath)
{
    Interface_Static::SetCVal("write.step.unit", "MM");
    STEPControl_Writer write;
//    STEPControl_AsIs,
//    STEPControl_ManifoldSolidBrep,
//    STEPControl_BrepWithVoids,
//    STEPControl_FacetedBrep,
//    STEPControl_FacetedBrepAndBrepWithVoids,
//    STEPControl_ShellBasedSurfaceModel,
//    STEPControl_GeometricCurveSet,
//    STEPControl_Hybrid
    IFSelect_ReturnStatus stat1 =  write.Transfer(shape,STEPControl_AsIs);

    IFSelect_ReturnStatus stat2 = write.Write(filePath);
    qDebug()<<stat1;
    qDebug()<<stat2;

}
