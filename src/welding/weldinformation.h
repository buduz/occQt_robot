#pragma once

#include "ptextract.h"
#include "robottypes.h"

#include <QMainWindow>

class OccView;
class robot;
namespace Ui
{
class WeldInformation;
}

class WeldInformation : public QMainWindow
{
    Q_OBJECT

public:
    explicit WeldInformation(QWidget *parent = nullptr, robot *currentRobot = nullptr,
                             OccView *occView = nullptr);
    ~WeldInformation() override;

signals:
    void seamsChanged();

protected:
    void closeEvent(QCloseEvent *event) override;

private:
    struct Workpiece
    {
        robot *model;
        PTExtract document;
        StepWeldTask draft;
        QVector<Handle(AIS_Point)> markers;
    };

    void selectWorkpiece(int index);
    void selectPoint();
    void updatePreview();
    void hideMarkers();
    void addSeam();
    weldSeam makeSeam(Workpiece &piece, int start, int end, const QString &joint) const;
    void appendRow(const weldSeam &seam);
    StepWeldTask readForm() const;
    void fillForm(const StepWeldTask &task);
    void writeWeldInfo();
    void readWeldInfo();
    void clearWeldInfo();

    Ui::WeldInformation *ui;
    robot *robot_;
    OccView *view_;
    QList<Workpiece> pieces_;
    int active_ = -1;
    Handle(AIS_Line) preview_;
};
