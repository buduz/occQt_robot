#ifndef MODELING_H
#define MODELING_H

#include <AIS_Shape.hxx>
#include <QString>
#include <QVector>

#include <functional>
class OccView;

struct newModel
{
    Handle(AIS_Shape) shape;
    QString Id;
};

namespace Modeling
{
using OnCreated = std::function<void(newModel)>;
void makeBox(OccView *view, OnCreated created);
void makeCone(OccView *view, OnCreated created);
void makeSphere(OccView *view, OnCreated created);
void makeCylinder(OccView *view, OnCreated created);
void makeTorus(OccView *view, OnCreated created);
} // namespace Modeling

#endif // MODELING_H
