#include "model_config.h"
#include "model_io.h"
#include "robot_model.h"

#include <BRepBndLib.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <Bnd_Box.hxx>
#include <QCoreApplication>
#include <QDirIterator>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTemporaryDir>
#include <QtMath>
#include <iostream>
#include <stdexcept>

namespace
{
void require(bool valid, const char *message)
{
    if (!valid)
        throw std::runtime_error(message);
}

void checkInvalid(const QString &path, const QByteArray &contents)
{
    QFile file(path);
    require(file.open(QIODevice::WriteOnly) && file.write(contents) == contents.size(),
            "write fixture");
    file.close();
    try
    {
        ModelConfig::load(path);
    }
    catch (const std::runtime_error &)
    {
        return;
    }
    throw std::runtime_error("Accepted a broken model configuration");
}

void run(const QString &root)
{
    QTemporaryDir temp;
    require(temp.isValid(), "create temporary directory");
    qputenv("OCCQT_ROBOT_DIR", root.toUtf8());
    require(modelDirectory() == QDir(root).absolutePath(), "model directory override");
    QDirIterator it(root, {"robot_config.json"}, QDir::Files, QDirIterator::Subdirectories);
    int count = 0;
    while (it.hasNext())
    {
        const QString configPath = it.next();
        RobotModel model(QFileInfo(configPath).absolutePath(), nullptr);
        require(model.links.size() == model.dof + 1 &&
                    model.links.size() == model.linkShapes.size(),
                "link count");
        for (const auto &link : model.links)
            require(!link.IsNull(), "null model");
        if (model.modelKind == "robot")
        {
            require(model.dof == 6 && qAbs(model.theta.at(1) + M_PI_2) < 1e-10,
                    "DH theta in radians");
            require(qAbs(model.maxSpeeds[0] -
                         qDegreesToRadians(model.robotName == "ABB_IRB120" ? 250.0 : 440.0)) <
                        1e-10,
                    "joint speed");
            const auto pose = model.forwardKinematics(model.currentQ);
            QVector<double> q;
            require(model.solveTarget(pose, q) && model.forwardKinematics(q).isApprox(pose, 1e-6),
                    "home IK");
        }
        ++count;
    }
    require(count >= 10, "expected all supplied model folders");

    const auto example = QDir(root).filePath("ABB/IRB120/robot_config.json");
    const auto copy = temp.filePath("model.json");
    require(QFile::copy(example, copy), "copy configuration");
    gp_Trsf pose;
    pose.SetTranslation(gp_Vec(0.3, 0.4, 0.5));
    ModelConfig::savePose(copy, pose);
    const auto saved = ModelConfig::load(copy);
    require(saved.robotName == "ABB_IRB120" && saved.basePose.Value(2, 4) == 0.4,
            "round trip pose");
    QFile input(copy);
    require(input.open(QIODevice::ReadOnly), "open copy");
    const auto original = QJsonDocument::fromJson(input.readAll()).object();
    input.close();
    for (const auto &key : {"DH", "maxangle", "T0", "velmax", "name", "DOF"})
    {
        auto malformed = original;
        malformed.remove(key);
        checkInvalid(copy, QJsonDocument(malformed).toJson());
    }
    checkInvalid(copy, "{");
    checkInvalid(copy, "[]");
    // .stp files exported by the application must reload at the same scale.
    const auto exported = temp.filePath("part.stp").toUtf8();
    ReadModel::writeStepModel(BRepPrimAPI_MakeBox(0.25, 0.1, 0.05).Shape(), exported.constData());
    Bnd_Box bounds;
    BRepBndLib::Add(ReadModel::readStepModel(exported.constData()), bounds);
    require(qAbs(bounds.CornerMax().X() - 0.25) < 1e-5, "STEP round trip scale");
    bool failed = false;
    try
    {
        ReadModel::readStepModel(temp.filePath("missing.step").toUtf8().constData());
    }
    catch (const std::runtime_error &)
    {
        failed = true;
    }
    require(failed, "missing STEP");
    std::cout << count << " models loaded\n";
}
} // namespace

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    try
    {
        run(app.arguments().at(1));
        return 0;
    }
    catch (const Standard_Failure &error)
    {
        std::cerr << error.GetMessageString() << std::endl;
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << std::endl;
    }
    return 1;
}
