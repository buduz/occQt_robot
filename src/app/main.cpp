#include "main_window.h"
#include <QApplication>
#include <QMessageBox>
#include <Standard_Failure.hxx>

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    try
    {
        MainWindow window;
        window.setWindowTitle("occQt-robot");
        window.show();
        return app.exec();
    }
    catch (const Standard_Failure &error)
    {
        QMessageBox::critical(nullptr, "OpenCASCADE", QString::fromUtf8(error.GetMessageString()));
        return 1;
    }
}
