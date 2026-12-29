#include "model_config.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <QtMath>
#include <stdexcept>

namespace
{
[[noreturn]] void fail(const QString &path, const QString &reason)
{
    throw std::runtime_error((path + ": " + reason).toStdString());
}

QJsonObject readObject(const QString &path)
{
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly))
        fail(path, file.errorString());
    QJsonParseError error;
    const auto doc = QJsonDocument::fromJson(file.readAll(), &error);
    if (error.error != QJsonParseError::NoError)
        fail(path, error.errorString());
    if (!doc.isObject())
        fail(path, "Expected a JSON object");
    return doc.object();
}

QVector<double> numbers(const QJsonValue &value, int count, const QString &field, double scale = 1)
{
    const auto array = value.toArray();
    if (array.size() != count)
        fail(field, QString("Expected %1 numbers").arg(count));
    QVector<double> result;
    for (const auto &element : array)
    {
        const double number = element.toDouble() * scale;
        if (!element.isDouble() || !qIsFinite(number))
            fail(field, "Expected a finite number");
        result.append(number);
    }
    return result;
}

gp_Trsf readPose(const QJsonArray &rows, const QString &path)
{
    if (rows.size() != 4)
        fail(path, "Expected a 4x4 T0 matrix");
    QVector<double> t;
    for (const auto &row : rows)
        t += numbers(row, 4, path + ": T0");
    if (t[12] != 0 || t[13] != 0 || t[14] != 0 || t[15] != 1)
        fail(path, "Invalid homogeneous row in T0");
    // Some supplied tool rotations are rounded to four decimal places.
    const gp_XYZ x(t[0], t[1], t[2]), y(t[4], t[5], t[6]), z(t[8], t[9], t[10]);
    if (qAbs(x.Modulus() - 1) > 1e-3 || qAbs(y.Modulus() - 1) > 1e-3 || qAbs(x.Dot(y)) > 1e-3 ||
        (x.Crossed(y) - z).Modulus() > 1e-3)
        fail(path, "T0 must contain a proper rotation");
    gp_Trsf pose;
    pose.SetValues(t[0], t[1], t[2], t[3], t[4], t[5], t[6], t[7], t[8], t[9], t[10], t[11]);
    return pose;
}
} // namespace

ModelConfig ModelConfig::load(const QString &path)
{
    const auto json = readObject(path);
    ModelConfig config;
    config.robotName = json["name"].toString().trimmed();
    config.modelKind = json["modelkind"].toString();
    config.modelFileType = json["modelFileType"].toString();
    config.dof = json["DOF"].toInt(-1);
    if (config.robotName.isEmpty() ||
        (config.modelKind != "robot" && config.modelKind != "endtool" &&
         config.modelKind != "equipment"))
        fail(path, "Invalid name or modelkind");
    const auto type = config.modelFileType.toLower();
    if (type != "stl" && type != "step")
        fail(path, "Unsupported modelFileType");
    const bool arm = config.modelKind == "robot";
    if (config.dof != (arm ? 6 : 0))
        fail(path, "Expected DOF 6 for arms and 0 for tools and workpieces");
    config.basePose = readPose(json["T0"].toArray(), path);
    if (!arm)
        return config;

    config.kind = json["kind"].toString();
    if (config.kind != "RRRRRR")
        fail(path, "Expected six revolute joints");
    const auto dh = json["DH"].toObject();
    config.theta = numbers(dh["theta"], 6, path + ": DH.theta", M_PI);
    config.alpha = numbers(dh["alpha"], 6, path + ": DH.alpha", M_PI);
    config.a = numbers(dh["a"], 6, path + ": DH.a");
    config.d = numbers(dh["d"], 6, path + ": DH.d");
    config.maxSpeeds = numbers(json["velmax"], 6, path + ": velmax", M_PI / 180);
    if (json.contains("linearVelmax"))
        config.maxLinearSpeed = json["linearVelmax"].toDouble(-1);
    const auto limits = json["maxangle"].toArray();
    if (limits.size() != 6 || config.maxLinearSpeed <= 0)
        fail(path, "Invalid maxangle or linearVelmax");
    for (int i = 0; i < 6; ++i)
    {
        const auto range = numbers(limits[i], 2, path + ": maxangle");
        if (range[0] >= range[1] || config.maxSpeeds[i] <= 0)
            fail(path, QString("Invalid limits for joint %1").arg(i + 1));
        config.jointLimits.append(range);
    }
    return config;
}

void ModelConfig::savePose(const QString &path, const gp_Trsf &pose)
{
    auto json = readObject(path);
    QJsonArray rows;
    for (int i = 1; i <= 3; ++i)
        rows.append(
            QJsonArray{pose.Value(i, 1), pose.Value(i, 2), pose.Value(i, 3), pose.Value(i, 4)});
    rows.append(QJsonArray{0, 0, 0, 1});
    json["T0"] = rows;
    const auto data = QJsonDocument(json).toJson();
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly) || file.write(data) != data.size() || !file.commit())
        fail(path, file.errorString());
}

QString modelDirectory()
{
    const auto overridePath = qEnvironmentVariable("OCCQT_ROBOT_DIR");
    if (!overridePath.isEmpty())
        return QDir(overridePath).absolutePath();
    const auto local = QDir(QCoreApplication::applicationDirPath()).filePath("Robot");
    if (QDir(local).exists())
        return local;
    return QDir(QString::fromUtf8(OCCQT_SOURCE_DIR)).filePath("Robot");
}
