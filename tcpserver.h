#ifndef TCPSERVER_H
#define TCPSERVER_H

#include <QMainWindow>
#include <QTcpServer>
#include <QLabel>
#include "robot.h"

namespace Ui {
class TCPServer;
}

class TCPServer : public QMainWindow
{
    Q_OBJECT

private:
    QLabel  *LabListen;//状态栏标签
    QLabel  *LabSocketState;//状态栏标签
    QTcpServer *tcpServer; //TCP服务器
    QTcpSocket *tcpSocket;//TCP通讯的Socket
    robot* currentRobot;
    int index=0;

    QString getLocalIP();//获取本机IP地址
    QString formatConvert(QVector3D point);



protected:
    void    closeEvent(QCloseEvent *event);

public:
    explicit TCPServer(QWidget *parent = nullptr,robot* currentRobot=nullptr);
    ~TCPServer();

private slots:
//自定义槽函数
    void  onNewConnection();//QTcpServer的newConnection()信号

    void  onSocketStateChange(QAbstractSocket::SocketState socketState);
    void  onClientConnected(); //Client Socket connected
    void  onClientDisconnected();//Client Socket disconnected
    void  onSocketReadyRead();//读取socket传入的数据
//UI生成的
    void on_actStart_triggered();

    void on_actStop_triggered();

    void on_actClear_triggered();

    void on_btnSend_clicked();

    void on_actHostInfo_triggered();

    void on_actionResend_triggered();

private:
    Ui::TCPServer *ui;
};

#endif // TCPSERVER_H
