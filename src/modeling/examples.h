#pragma once
#include <AIS_InteractiveContext.hxx>

namespace Examples
{
void makeFillet(const Handle(AIS_InteractiveContext) & context);
void makeChamfer(const Handle(AIS_InteractiveContext) & context);
void makeExtrude(const Handle(AIS_InteractiveContext) & context);
void makeRevol(const Handle(AIS_InteractiveContext) & context);
void makeLoft(const Handle(AIS_InteractiveContext) & context);
void testCut(const Handle(AIS_InteractiveContext) & context);
void testFuse(const Handle(AIS_InteractiveContext) & context);
void testCommon(const Handle(AIS_InteractiveContext) & context);
void testHelix(const Handle(AIS_InteractiveContext) & context);
void makeCylindricalHelix(const Handle(AIS_InteractiveContext) & context);
void makeConicalHelix(const Handle(AIS_InteractiveContext) & context);
void makeToroidalHelix(const Handle(AIS_InteractiveContext) & context);
} // namespace Examples
