#pragma once

#include <QString>
#include <QVector>
#include <gp_Trsf.hxx>

// Distances in metres, DH angles and speeds in radians (per second).
// maxangle stays in degrees for the joint editors.
struct ModelConfig
{
    QString robotName;
    QString modelKind;
    QString modelFileType;
    int dof = 0;
    gp_Trsf basePose;
    QString kind;
    QVector<double> theta, d, a, alpha, maxSpeeds;
    QVector<QVector<double>> jointLimits;
    double maxLinearSpeed = 1.0;

    static ModelConfig load(const QString &path);
    static void savePose(const QString &path, const gp_Trsf &pose);
};

QString modelDirectory();
