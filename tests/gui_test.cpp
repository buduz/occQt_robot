#include "main_window.h"
#include "path_planning.h"
#include "teach_panel.h"
#include "weld_information.h"

#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QTableWidget>
#include <QTimer>
#include <QTreeWidget>
#include <QWindow>
#include <iostream>
#include <stdexcept>

namespace
{
void require(bool valid, const char *message)
{
    if (!valid)
        throw std::runtime_error(message);
}

void events()
{
    QApplication::processEvents();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
}

void run()
{
    MainWindow window;
    window.show();
    events();
    QStringList errors;
    QTimer watchdog;
    QObject::connect(&watchdog, &QTimer::timeout,
                     [&]
                     {
                         if (auto *message =
                                 qobject_cast<QMessageBox *>(QApplication::activeModalWidget()))
                         {
                             errors.append(message->text());
                             message->reject();
                         }
                     });
    watchdog.start(50);
    auto trigger = [&](const char *name)
    {
        auto *action = window.findChild<QAction *>(name);
        require(action, name);
        action->trigger();
        events();
        if (!errors.isEmpty())
            throw std::runtime_error(errors.join("\n").toStdString());
    };

    auto *tree = window.findChild<QTreeWidget *>();
    require(tree, "scene tree");
    for (const auto *name :
         {"actionpathPlanning", "actionsimulate", "actioninit", "actiontransmitPoint"})
    {
        auto *action = window.findChild<QAction *>(name);
        require(action, name);
        action->trigger();
        require(errors.size() == 1, "missing robot warning");
        errors.clear();
    }
    trigger("actionBox");
    trigger("actionSphere");
    auto dialogs = window.findChildren<QDialog *>();
    require(dialogs.size() == 2, "independent primitive previews");
    dialogs.first()->reject();
    dialogs.last()->accept();
    events();
    require(tree->topLevelItemCount() == 1 && window.shapeCount() == 1, "commit one preview");
    tree->itemClicked(tree->topLevelItem(0), 0);

    trigger("actionXB7");
    require(tree->topLevelItemCount() == 2 && tree->topLevelItem(1)->childCount() == 7,
            "XB7 links");
    const auto root = qgetenv("OCCQT_ROBOT_DIR");
    qputenv("OCCQT_ROBOT_DIR", root + "/missing");
    window.findChild<QAction *>("actionIRB120")->trigger();
    require(errors.size() == 1 && tree->topLevelItem(1)->text(0) == "ROKAE_XB7",
            "failed load preserves current arm");
    errors.clear();
    qputenv("OCCQT_ROBOT_DIR", root);
    trigger("actionSpintecTool");
    trigger("actionecustModel");
    require(tree->topLevelItem(1)->childCount() == 8, "replace tool");
    trigger("actionteach");
    require(window.findChildren<TeachPanel *>().size() == 2, "teach panels");
    const auto loadPiece = [&](bool accept)
    {
        // Wait for the native dialog before closing it, including under Xvfb.
        QTimer respond;
        QObject::connect(
            &respond, &QTimer::timeout, &window,
            [accept, &respond]
            {
                auto *dialog = qobject_cast<QDialog *>(QApplication::activeModalWidget());
                if (!dialog || !dialog->windowHandle() || !dialog->windowHandle()->isExposed())
                    return;
                respond.stop();
                auto *save = dialog->findChild<QCheckBox *>();
                auto *buttons = dialog->findChild<QDialogButtonBox *>();
                if (!save || !buttons)
                {
                    dialog->reject();
                    return;
                }
                save->setChecked(false);
                buttons->button(accept ? QDialogButtonBox::Ok : QDialogButtonBox::Cancel)->click();
            });
        respond.start(20);
        trigger("action01_2");
    };
    loadPiece(false);
    require(tree->topLevelItemCount() == 2, "cancelled workpiece must leave no node");
    loadPiece(true);
    require(tree->topLevelItemCount() == 3, "committed workpiece");
    trigger("actionWeldInformation");
    auto *weld = window.findChild<WeldInformation *>();
    require(weld && weld->isVisible(), "welding editor");
    auto *start = weld->findChild<QComboBox *>("startPoint");
    auto *end = weld->findChild<QComboBox *>("endPoint");
    require(start && end && start->count() >= 2, "STEP vertices");
    start->setCurrentIndex(0);
    end->setCurrentIndex(1);
    weld->findChild<QPushButton *>("pushButton")->click();
    require(weld->findChild<QTableWidget *>()->rowCount() == 1, "add seam");
    trigger("actionIRB120");
    require(tree->topLevelItemCount() == 2 && tree->topLevelItem(1)->childCount() == 7 &&
                !window.findChild<WeldInformation *>() &&
                window.findChildren<TeachPanel *>().size() == 2,
            "replace robot and close previous session");

    trigger("actionteach");
    trigger("actioninit");
    trigger("actionsetStartPoint");
    const auto panels = window.findChildren<TeachPanel *>();
    for (auto *panel : panels)
    {
        auto *table = panel->findChild<QTableWidget *>();
        if (table->rowCount() != 7)
            continue;
        auto *editor = table->cellWidget(1, 1)->findChild<QDoubleSpinBox *>();
        editor->setValue(0.45);
        require(qAbs(editor->value() - 0.45) < 1e-6, "fractional edits");
    }
    trigger("actionsetEndPoint");
    trigger("actionpathPlanning");
    auto *planner = window.findChild<PathPlanning *>();
    require(planner && planner->isVisible(), "planner");
    for (auto *input : planner->findChildren<QSpinBox *>())
        input->setValue(input->suffix() == "%" ? 100 : 5);
    planner->findChild<QPushButton *>()->click();
    require(window.hasPlannedPath(), "deterministic RRT route");
    planner->close();
    events();
    trigger("actionsimulate");
    trigger("actionsetStartPoint");
    require(!window.hasPlannedPath(), "new start clears route");
    window.close();
}
} // namespace

int main(int argc, char **argv)
{
    QApplication app(argc, argv);
    qputenv("OCCQT_ROBOT_DIR", app.arguments().at(1).toUtf8());
    try
    {
        run();
        return 0;
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << std::endl;
    }
    catch (const Standard_Failure &e)
    {
        std::cerr << e.GetMessageString() << std::endl;
    }
    return 1;
}
