#ifndef PATHPLANNING_H
#define PATHPLANNING_H

#include "rrtplanner.h"

#include <AIS_InteractiveObject.hxx>
#include <QDialog>

class QGroupBox;
class QLineEdit;
class occQt;
class robot;

class PathPlanning : public QDialog
{
    Q_OBJECT

public:
    explicit PathPlanning(QWidget *parent, robot *arm, occQt *window);

private:
    void run(const planning::Parameters &parameters, bool benchmark);
    void clearSearchGraphics();
    void drawExpansion(const QVector3D &from, const QVector3D &point, bool accepted);
    void drawPath(const planning::Path &path, bool optimized);

    robot *arm;
    occQt *window;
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
