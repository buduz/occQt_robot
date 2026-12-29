#pragma once

#include "robot_types.h"
#include "step_workpiece.h"

#include <QMainWindow>

class OccView;
class RobotModel;
namespace Ui
{
class WeldInformation;
}

class WeldInformation : public QMainWindow
{
    Q_OBJECT

public:
    explicit WeldInformation(QWidget *parent = nullptr, RobotModel *currentRobot = nullptr,
                             OccView *occView = nullptr);
    ~WeldInformation() override;

signals:
    void seamsChanged();

protected:
    void closeEvent(QCloseEvent *event) override;

private:
    struct Workpiece
    {
        RobotModel *model;
        StepWorkpiece document;
        StepWeldTask draft;
        QVector<Handle(AIS_Point)> markers;
    };

    void selectWorkpiece(int index);
    void selectPoint();
    void updatePreview();
    void hideMarkers();
    void addSeam();
    WeldSeam makeSeam(Workpiece &piece, int start, int end, const QString &joint) const;
    void appendRow(const WeldSeam &seam);
    StepWeldTask readForm() const;
    void fillForm(const StepWeldTask &task);
    void writeWeldInfo();
    void readWeldInfo();
    void clearWeldInfo();

    Ui::WeldInformation *ui;
    RobotModel *robot_;
    OccView *view_;
    QList<Workpiece> pieces_;
    int active_ = -1;
    Handle(AIS_Line) preview_;
};
