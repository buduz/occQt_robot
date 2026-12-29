#include "configurationreader.h"
#include "readmodel.h"
#include "robot.h"

#include <QCoreApplication>
#include <QDirIterator>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTemporaryDir>
#include <QtMath>
#include <iostream>
#include <stdexcept>

namespace {
void require(bool valid, const char *message)
{
    if (!valid) throw std::runtime_error(message);
}

void checkInvalid(const QString &path, const QByteArray &contents)
{
    QFile file(path);
    require(file.open(QIODevice::WriteOnly) && file.write(contents)==contents.size(),"write fixture");
    file.close();
    try {
        ModelConfig::load(path);
    } catch (const std::runtime_error &) {
        return;
    }
    throw std::runtime_error("Accepted a broken model configuration");
}

void run(const QString &root)
{
    QTemporaryDir temp;
    require(temp.isValid(), "create temporary directory");
    qputenv("OCCQT_ROBOT_DIR",root.toUtf8());
    require(modelDirectory()==QDir(root).absolutePath(),"model directory override");
    QDirIterator it(root,{"robot_config.json"},QDir::Files,QDirIterator::Subdirectories);
    int count = 0;
    while (it.hasNext()) {
        const QString configPath = it.next();
        robot model(QFileInfo(configPath).absolutePath(),nullptr);
        require(model.links.size()==model.DOF+1 && model.links.size()==model.displinks.size(),"link count");
        for (const auto &link : model.links) require(!link.IsNull(),"null model");
        if (model.modelKind=="robot") {
            require(model.DOF==6 && qAbs(model.theta.at(1)+M_PI_2)<1e-10,"DH degrees");
            require(qAbs(model.velmax[0]-qDegreesToRadians(model.robotName=="ABB_IRB120" ? 250.0 : 440.0))<1e-10,"joint speed");
            const auto pose = model.forwardkinematic(model.currentQ);
            QVector<double> q;
            require(model.solveTarget(pose,q) && model.forwardkinematic(q).isApprox(pose,1e-6),"home IK");
        }
        ++count;
    }
    require(count>=10,"expected all supplied model folders");

    const auto example = QDir(root).filePath("ABB/IRB120/robot_config.json");
    const auto copy = temp.filePath("model.json");
    require(QFile::copy(example,copy),"copy configuration");
    gp_Trsf pose;
    pose.SetTranslation(gp_Vec(0.3,0.4,0.5));
    ModelConfig::savePose(copy,pose);
    const auto saved = ModelConfig::load(copy);
    require(saved.robotName=="ABB_IRB120" && saved.T0.Value(2,4)==0.4,"round trip pose");
    QFile input(copy);
    require(input.open(QIODevice::ReadOnly),"open copy");
    const auto original = QJsonDocument::fromJson(input.readAll()).object();
    input.close();
    for (const auto &key : {"DH","maxangle","T0","velmax","name","DOF"}) {
        auto malformed = original;
        malformed.remove(key);
        checkInvalid(copy,QJsonDocument(malformed).toJson());
    }
    checkInvalid(copy,"{");
    checkInvalid(copy,"[]");
    bool failed = false;
    try { ReadModel::readStepModel(temp.filePath("missing.step").toUtf8().constData()); }
    catch (const std::runtime_error &) { failed = true; }
    require(failed,"missing STEP");
    std::cout << count << " models loaded\n";
}
}

int main(int argc, char **argv)
{
    QCoreApplication app(argc,argv);
    try {
        run(app.arguments().at(1));
        return 0;
    } catch (const Standard_Failure &error) {
        std::cerr << error.GetMessageString() << std::endl;
    } catch (const std::exception &error) {
        std::cerr << error.what() << std::endl;
    }
    return 1;
}
