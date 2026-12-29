#pragma once

#include <QByteArray>
#include <QHash>
#include <QString>
#include <QVector>

// STEP 中的实体编号与文件行号、界面点号相互独立。
struct StepPoint
{
    int id;
    double x, y, z; // mm
};

struct StepSeam
{
    int startId, endId;
    QString jointType;
};

struct StepWeldTask
{
    QString id, author, time;
    QString current, voltage, speed;
    QString workpieceMaterial, electrodeMaterial;
    QVector<StepSeam> seams;
};

// 仅解析本项目所需的 B-Rep 顶点和附加焊接信息，保留模型原始字节。
class StepWorkpiece
{
public:
    explicit StepWorkpiece(const QString &filePath);
    const QString &filePath() const
    {
        return filePath_;
    }
    const QString &error() const
    {
        return error_;
    }
    const QVector<StepPoint> &points() const
    {
        return points_;
    }
    int pointIndex(int id) const
    {
        return pointIndices_.value(id, -1);
    }
    bool hasTask() const
    {
        return hasTask_;
    }
    const StepWeldTask &task() const
    {
        return task_;
    }
    bool saveTask(const StepWeldTask &task, QString &error);

private:
    QString parse();
    QString filePath_, error_;
    QByteArray source_;
    QVector<StepPoint> points_;
    QHash<int, int> pointIndices_;
    StepWeldTask task_;
    bool hasTask_ = false;
    int weldBegin_ = -1;
    int weldEnd_ = -1;
    int maxGeometryId_ = 0;
};
