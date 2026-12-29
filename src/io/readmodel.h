#ifndef READMODEL_H
#define READMODEL_H

#include <TopoDS.hxx>
#include <StlAPI_Reader.hxx>
#include <AIS_Shape.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>


class ReadModel
{
public:
    ReadModel();

    static TopoDS_Shape readStlModel(Standard_CString filePath);
    static TopoDS_Shape readStepModel(Standard_CString filePath);
    static void writeStepModel(TopoDS_Shape shape,Standard_CString filePath);
};

#endif // READMODEL_H
