#include "main_window.h"
#include "model_config.h"
#include "model_io.h"
#include "robot_model.h"
#include "tcp_server.h"
#include "weld_information.h"
#include "workpiece_pose.h"

#include <QDir>
#include <QDockWidget>
#include <QFileDialog>
#include <QInputDialog>
#include <QMessageBox>
#include <QTreeWidget>
#include <stdexcept>

void MainWindow::removeModel(const RobotModel &model)
{
    for (const auto &shape : model.linkShapes)
        view->getContext()->Remove(shape, false);
    delete modelNodes.take(&model);
}

namespace
{
void saveShapes(QWidget *parent, const QString &name, const QVector<TopoDS_Shape> &shapes)
{
    QString path =
        QFileDialog::getSaveFileName(parent, QObject::tr("导出 STEP"), name, "STEP (*.stp)");
    if (path.isEmpty())
        return;
    if (!path.endsWith(".stp", Qt::CaseInsensitive))
        path += ".stp";
    const QFileInfo info(path);
    QStringList files;
    for (int i = 0; i < shapes.size(); ++i)
        files << (shapes.size() == 1 ? path
                                     : info.dir().filePath(info.completeBaseName() +
                                                           QString("_link_%1.stp").arg(i)));
    if (files.size() > 1)
    {
        for (const auto &target : files)
        {
            if (!QFileInfo::exists(target))
                continue;
            if (QMessageBox::question(parent, QObject::tr("导出 STEP"),
                                      QObject::tr("导出目标中已有同名连杆文件，是否覆盖？")) !=
                QMessageBox::Yes)
                return;
            break;
        }
    }
    try
    {
        for (int i = 0; i < files.size(); ++i)
            ReadModel::writeStepModel(shapes[i], files[i].toUtf8().constData());
    }
    catch (const std::exception &error)
    {
        QMessageBox::warning(parent, QObject::tr("导出失败"), QString::fromUtf8(error.what()));
    }
    catch (const Standard_Failure &error)
    {
        QMessageBox::warning(parent, QObject::tr("导出失败"),
                             QString::fromUtf8(error.GetMessageString()));
    }
}
} // namespace

void MainWindow::clearRobot()
{
    if (!currentRobot)
        return;
    if (weldWindow)
    {
        weldWindow->close();
        delete weldWindow.data();
    }
    if (serverWindow)
    {
        serverWindow->close();
        delete serverWindow.data();
    }
    clearPath();
    delete jointDock;
    jointDock = nullptr;
    delete poseDock;
    poseDock = nullptr;
    for (const auto &seam : currentRobot->weldSeams)
        view->getContext()->Remove(seam.aisLine, false);
    for (const auto &model : equipment)
        removeModel(*model);
    equipment.clear();
    if (tool)
        removeModel(*tool);
    tool.reset();
    removeModel(*currentRobot);
    currentRobot.reset();
}

void MainWindow::loadModel(const QString &folder, const QString &kind)
{
    if (kind != "robot" && !requireRobot())
        return;
    try
    {
        // Read the entire replacement first. A broken asset must leave the scene intact.
        std::unique_ptr<RobotModel> model(
            new RobotModel(QDir(modelDirectory()).filePath(folder), view));
        if (model->modelKind != kind)
            throw std::runtime_error((folder + ": unexpected modelkind").toStdString());
        if (kind == "robot")
        {
            clearRobot();
            currentRobot = std::move(model);
            currentRobot->displayLinks();
            initTeach();
            createTreeNode(currentRobot.get());
        }
        else if (kind == "endtool")
        {
            clearPath();
            if (tool)
                removeModel(*tool);
            tool = std::move(model);
            currentRobot->tool = tool.get();
            currentRobot->displayTool();
            createTreeNode(tool.get());
        }
        else if (editWorkpiecePose(this, *model))
        {
            if (weldWindow)
                weldWindow->close();
            equipment.push_back(std::move(model));
            currentRobot->equipment.append(equipment.back().get());
            createTreeNode(equipment.back().get());
            invalidatePlan();
        }
    }
    catch (const std::exception &e)
    {
        showError(e.what());
    }
    catch (const Standard_Failure &e)
    {
        showError(e.GetMessageString());
    }
}

void MainWindow::exportRobot()
{
    if (!requireRobot())
        return;
    QStringList names{currentRobot->robotName};
    if (tool)
        names << tool->robotName;
    const auto name =
        QInputDialog::getItem(this, tr("选择模型"), tr("选择导出的模型对象"), names, 0, false);
    if (!name.isEmpty())
        saveShapes(this, name, name == currentRobot->robotName ? currentRobot->links : tool->links);
}

void MainWindow::exportModel()
{
    QStringList names;
    QVector<TopoDS_Shape> shapes;
    const auto add = [&](const QString &name, const Handle(AIS_Shape) & shape)
    {
        names << QString("%1. %2").arg(names.size() + 1).arg(name);
        shapes << shape->Shape();
    };
    for (const auto &model : sceneShapes)
        add(model.id, model.shape);
    for (const auto &model : equipment)
        add(model->robotName, model->linkShapes.first());
    if (names.isEmpty())
    {
        QMessageBox::warning(this, tr("注意"), tr("没有可导出的模型"));
        return;
    }
    const auto name =
        QInputDialog::getItem(this, tr("选择模型"), tr("选择导出的模型对象"), names, 0, false);
    if (!name.isEmpty())
        saveShapes(this, name.section(". ", 1), {shapes.at(names.indexOf(name))});
}

void MainWindow::importModel()
{
    const auto path = QFileDialog::getOpenFileName(
        this, tr("打开文件"), {}, "STEP / STL (*.stp *.step *.stl *.STP *.STEP *.STL)");
    if (path.isEmpty())
        return;
    try
    {
        const auto file = path.toUtf8();
        const auto shape = path.endsWith(".stl", Qt::CaseInsensitive)
                               ? ReadModel::readStlModel(file.constData())
                               : ReadModel::readStepModel(file.constData());
        SceneShape model{new AIS_Shape(shape), QFileInfo(path).completeBaseName()};
        model.shape->SetColor(path.endsWith("桌子.stp")
                                  ? Quantity_Color(0.75, 0.53, 0.22, Quantity_TOC_RGB)
                                  : Quantity_Color(0.5, 0.5, 0.5, Quantity_TOC_RGB));
        view->getContext()->Display(model.shape, true);
        sceneShapes.append(model);
        createTreeNode();
        view->fitAll();
    }
    catch (const std::exception &e)
    {
        showError(e.what());
    }
    catch (const Standard_Failure &e)
    {
        showError(e.GetMessageString());
    }
}
