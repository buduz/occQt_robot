#pragma once

#include "point_protocol.h"

#include <QMainWindow>
#include <memory>

namespace Ui
{
class TcpServer;
}

class QLabel;
class QTcpServer;
class QTcpSocket;
class RobotModel;

class TcpServer : public QMainWindow
{
    Q_OBJECT

public:
    explicit TcpServer(QWidget *parent = nullptr, RobotModel *currentRobot = nullptr);
    ~TcpServer() override;
    void cancelTransfer();

protected:
    void closeEvent(QCloseEvent *event) override;

private slots:
    void on_actStart_triggered();
    void on_actStop_triggered();
    void on_actClear_triggered();
    void on_btnSend_clicked();
    void on_actionResend_triggered();

private:
    void listAddresses();
    void acceptClient();
    void disconnectClient();
    void readClient();
    bool send(const QByteArray &packet);
    void updateControls();

    std::unique_ptr<Ui::TcpServer> ui;
    QLabel *listenStatus;
    QLabel *socketStatus;
    QTcpServer *server;
    QTcpSocket *client = nullptr;
    RobotModel *arm;
    pointprotocol::Transfer transfer;
};
