#pragma once

#include "pointprotocol.h"

#include <QMainWindow>
#include <memory>

namespace Ui
{
class TCPServer;
}

class QLabel;
class QTcpServer;
class QTcpSocket;
class robot;

class TCPServer : public QMainWindow
{
    Q_OBJECT

public:
    explicit TCPServer(QWidget *parent = nullptr, robot *currentRobot = nullptr);
    ~TCPServer() override;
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

    std::unique_ptr<Ui::TCPServer> ui;
    QLabel *listenStatus;
    QLabel *socketStatus;
    QTcpServer *server;
    QTcpSocket *client = nullptr;
    robot *arm;
    pointprotocol::Transfer transfer;
};
