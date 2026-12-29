#pragma once

#include <AIS_Shape.hxx>
#include <QString>

#include <functional>
class OccView;

struct SceneShape
{
    Handle(AIS_Shape) shape;
    QString id;
};

namespace Modeling
{
using OnCreated = std::function<void(SceneShape)>;
void makeBox(OccView *view, OnCreated created);
void makeCone(OccView *view, OnCreated created);
void makeSphere(OccView *view, OnCreated created);
void makeCylinder(OccView *view, OnCreated created);
void makeTorus(OccView *view, OnCreated created);
} // namespace Modeling
