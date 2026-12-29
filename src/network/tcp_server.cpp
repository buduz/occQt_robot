#include "tcp_server.h"

#include "robot_model.h"
#include "ui_tcp_server.h"

#include <QCloseEvent>
#include <QHostInfo>
#include <QNetworkInterface>
#include <QTcpServer>
#include <QTcpSocket>

namespace
{
constexpr qint64 readChunk = 4096;
constexpr qint64 maxPendingBytes = 64 * 1024;
} // namespace

TcpServer::TcpServer(QWidget *parent, RobotModel *currentRobot)
    : QMainWindow(parent), ui(new Ui::TcpServer), listenStatus(new QLabel(this)),
      socketStatus(new QLabel(this)), server(new QTcpServer(this)), arm(currentRobot)
{
    ui->setupUi(this);
    setAttribute(Qt::WA_DeleteOnClose);
    ui->toolBar->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    ui->statusBar->addWidget(listenStatus);
    ui->statusBar->addWidget(socketStatus);
    ui->plainTextEdit->setMaximumBlockCount(500);
    ui->plainTextEdit->setReadOnly(true);
    ui->editMsg->setMaxLength(readChunk);

    connect(server, &QTcpServer::newConnection, this, &TcpServer::acceptClient);
    connect(ui->actQuit, &QAction::triggered, this, &TcpServer::close);
    listAddresses();
    updateControls();
}

TcpServer::~TcpServer()
{
    disconnectClient();
}

void TcpServer::closeEvent(QCloseEvent *event)
{
    on_actStop_triggered();
    QMainWindow::closeEvent(event);
}

void TcpServer::updateControls()
{
    const bool listening = server->isListening();
    ui->actStart->setEnabled(!listening);
    ui->actStop->setEnabled(listening);
    ui->comboIP->setEnabled(!listening);
    ui->spinPort->setEnabled(!listening);
    ui->btnSend->setEnabled(client != nullptr);
    ui->actionResend->setEnabled(client && transfer.finished());
    listenStatus->setText(listening ? "正在监听" : "未监听");
    socketStatus->setText(
        client
            ? QString("已连接 %1:%2").arg(client->peerAddress().toString()).arg(client->peerPort())
            : "客户端未连接");
}

void TcpServer::acceptClient()
{
    while (server->hasPendingConnections())
    {
        auto *incoming = server->nextPendingConnection();
        if (!incoming)
            break;
        if (client || !server->isListening() ||
            incoming->state() != QAbstractSocket::ConnectedState)
        {
            incoming->abort();
            incoming->deleteLater();
            continue;
        }
        client = incoming;
        client->setReadBufferSize(maxPendingBytes);
        transfer = pointprotocol::Transfer(arm ? arm->plannedPath : QVector<QVector3D>{});
        connect(client, &QTcpSocket::disconnected, this, &TcpServer::disconnectClient);
        connect(client, &QTcpSocket::readyRead, this, &TcpServer::readClient);
        updateControls();
        ui->plainTextEdit->appendPlainText(socketStatus->text());
        if (client->bytesAvailable())
            readClient();
    }
}

void TcpServer::cancelTransfer()
{
    if (client)
    {
        ui->plainTextEdit->appendPlainText("规划路径已改变，请重新连接。");
        disconnectClient();
    }
}

void TcpServer::disconnectClient()
{
    if (!client)
        return;
    client->disconnect(this);
    client->abort();
    client->deleteLater();
    client = nullptr;
    transfer = pointprotocol::Transfer();
    ui->plainTextEdit->appendPlainText("客户端连接已断开");
    updateControls();
}

void TcpServer::readClient()
{
    while (client && client->bytesAvailable() > 0)
    {
        const QByteArray bytes = client->read(readChunk);
        if (bytes.isEmpty())
            break;
        ui->plainTextEdit->appendPlainText("[in] " + QString::fromUtf8(bytes));
        if (!arm)
            continue;
        if (!transfer.matches(arm->plannedPath))
        {
            cancelTransfer();
            return;
        }
        const int requests = transfer.readRequests(bytes);
        for (int i = 0; i < requests; ++i)
        {
            const auto packet = transfer.reply(ui->spinBox->value());
            if (packet.isEmpty() || !send(packet))
                return;
            transfer.advance();
        }
        updateControls();
    }
}

bool TcpServer::send(const QByteArray &packet)
{
    if (!client || client->state() != QAbstractSocket::ConnectedState || packet.isEmpty())
        return false;
    if (client->bytesToWrite() + packet.size() > maxPendingBytes ||
        client->write(packet) != packet.size())
    {
        ui->plainTextEdit->appendPlainText("发送失败或发送队列已满，连接已停止。");
        disconnectClient();
        return false;
    }
    ui->plainTextEdit->appendPlainText("[out] " +
                                       QString::fromUtf8(packet.constData(), packet.size() - 1));
    return true;
}

void TcpServer::on_actStart_triggered()
{
    const QHostAddress address(ui->comboIP->currentText());
    if (address.isNull() || !server->listen(address, ui->spinPort->value()))
    {
        ui->plainTextEdit->appendPlainText("监听失败：" + server->errorString());
    }
    else
    {
        ui->plainTextEdit->appendPlainText(QString("开始监听 %1:%2")
                                               .arg(server->serverAddress().toString())
                                               .arg(server->serverPort()));
    }
    updateControls();
}

void TcpServer::on_actStop_triggered()
{
    server->close();
    disconnectClient();
    updateControls();
}

void TcpServer::on_actClear_triggered()
{
    ui->plainTextEdit->clear();
}

void TcpServer::on_btnSend_clicked()
{
    const auto message = ui->editMsg->text().toUtf8();
    if (!message.isEmpty() && send(message + '\r'))
    {
        ui->editMsg->clear();
        ui->editMsg->setFocus();
    }
}

void TcpServer::listAddresses()
{
    ui->plainTextEdit->appendPlainText("本机主机名：" + QHostInfo::localHostName());
    for (const auto &address : QNetworkInterface::allAddresses())
    {
        if (address.protocol() != QAbstractSocket::IPv4Protocol)
            continue;
        const auto ip = address.toString();
        ui->plainTextEdit->appendPlainText("本机 IP 地址：" + ip);
        if (ui->comboIP->findText(ip) < 0)
            ui->comboIP->addItem(ip);
    }
}

void TcpServer::on_actionResend_triggered()
{
    transfer.rewind();
    updateControls();
}
