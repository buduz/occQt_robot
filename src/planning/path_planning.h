#pragma once

#include "rrt_planner.h"

#include <AIS_InteractiveObject.hxx>
#include <QDialog>

class QGroupBox;
class QLineEdit;
struct SceneShape;
class AIS_Line;
class RobotModel;

class PathPlanning : public QDialog
{
    Q_OBJECT

public:
    explicit PathPlanning(QWidget *parent, RobotModel &arm, const QVector<SceneShape> &models);
signals:
    void planningStarted();
    void pathLineCreated(const Handle(AIS_Line) & line);

private:
    void run(const planning::Parameters &parameters, bool benchmark);
    void clearSearchGraphics();
    void drawExpansion(const QVector3D &from, const QVector3D &point, bool accepted);
    void drawPath(const planning::Path &path, bool optimized);

    RobotModel *arm;
    const QVector<SceneShape> &models;
    QVector<Handle(AIS_InteractiveObject)> searchGraphics;

    QGroupBox *results;
    QLineEdit *iterations;
    QLineEdit *elapsed;
    QLineEdit *rawLength;
    QLineEdit *optimizedLength;
    QLineEdit *rawCount;
    QLineEdit *optimizedCount;
};
