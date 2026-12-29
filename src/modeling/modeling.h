#ifndef MODELING_H
#define MODELING_H

#include <AIS_Shape.hxx>
#include <QString>
#include <QVector>

class occQt;

struct newModel
{
    Handle(AIS_Shape) shape;
    QString Id;
};

namespace Modeling
{
void makeBox(occQt *window, QVector<newModel> &models);
void makeCone(occQt *window, QVector<newModel> &models);
void makeSphere(occQt *window, QVector<newModel> &models);
void makeCylinder(occQt *window, QVector<newModel> &models);
void makeTorus(occQt *window, QVector<newModel> &models);
} // namespace Modeling

#endif // MODELING_H
