#pragma once

#include <TopoDS_Shape.hxx>

namespace ReadModel
{
TopoDS_Shape readStlModel(Standard_CString filePath);
TopoDS_Shape readStepModel(Standard_CString filePath);
void writeStepModel(const TopoDS_Shape &shape, Standard_CString filePath);
} // namespace ReadModel
