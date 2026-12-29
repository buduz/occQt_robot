#include "readmodel.h"

#include <QString>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <StlAPI_Reader.hxx>
#include <stdexcept>

namespace ReadModel {
TopoDS_Shape readStlModel(Standard_CString filePath)
{
    StlAPI_Reader reader;
    TopoDS_Shape shape;
    if (!reader.Read(shape, filePath) || shape.IsNull())
        throw std::runtime_error(std::string("Cannot read STL: ") + filePath);
    return shape;
}

TopoDS_Shape readStepModel(Standard_CString filePath)
{
    STEPControl_Reader reader;
    if (reader.ReadFile(filePath) != IFSelect_RetDone)
        throw std::runtime_error(std::string("Cannot read STEP: ") + filePath);

    // Legacy .stp exports already use scene coordinates. The supplied .STEP
    // workpieces use millimetres and need conversion to the scene's metres.
    const bool sceneUnits = QString::fromUtf8(filePath).endsWith(".stp", Qt::CaseInsensitive);
    reader.SetSystemLengthUnit(sceneUnits ? 1.0 : 1000.0);
    if (!reader.TransferRoots() || reader.NbShapes() == 0 || reader.Shape(1).IsNull())
        throw std::runtime_error(std::string("No geometry in STEP: ") + filePath);
    return reader.Shape(1);
}

void writeStepModel(const TopoDS_Shape &shape, Standard_CString filePath)
{
    STEPControl_Writer writer;
    if (shape.IsNull() || writer.Transfer(shape, STEPControl_AsIs) != IFSelect_RetDone ||
        writer.Write(filePath) != IFSelect_RetDone)
        throw std::runtime_error(std::string("Cannot write STEP: ") + filePath);
}
} // namespace ReadModel
