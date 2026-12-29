#ifndef PATHPLANNING_H
#define PATHPLANNING_H

#include "rrtplanner.h"

#include <AIS_InteractiveObject.hxx>
#include <QDialog>

class QGroupBox;
class QLineEdit;
class OccView;
struct newModel;
class AIS_Line;
class robot;

class PathPlanning : public QDialog
{
    Q_OBJECT

public:
    explicit PathPlanning(QWidget *parent, robot &arm, const QVector<newModel> &models);
signals:
    void planningStarted();
    void pathLineCreated(const Handle(AIS_Line) &line);


private:
    void run(const planning::Parameters &parameters, bool benchmark);
    void clearSearchGraphics();
    void drawExpansion(const QVector3D &from, const QVector3D &point, bool accepted);
    void drawPath(const planning::Path &path, bool optimized);

    robot *arm;
    const QVector<newModel> &models;
    QVector<Handle(AIS_InteractiveObject)> searchGraphics;

    QGroupBox *results;
    QLineEdit *iterations;
    QLineEdit *elapsed;
    QLineEdit *rawLength;
    QLineEdit *optimizedLength;
    QLineEdit *rawCount;
    QLineEdit *optimizedCount;
};

#endif
