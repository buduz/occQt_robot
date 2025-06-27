#ifndef CONFIGURATIONREADER_H
#define CONFIGURATIONREADER_H

#include <QString>
#include <QVector>
#include <QByteArray>
#include <QJsonObject>
#include <QJsonArray>
#include <QJsonValue>
#include <QJsonParseError>
#include <QtMath>
#include <QJsonDocument>
#include <AIS_InteractiveContext.hxx>
#include <QMatrix4x4>
class ConfigurationReader
{
public:
    ConfigurationReader(const QString& configFile);
    //! 初始化参数读取
    void init();
    //! 返回机器人名称
    QString readRobotname(void);
    //! 返回模型的种类
    QString readModelKind(void);
    //! 返回模型文件类型（文件后缀）
    QString readModelFileType(void);
    //! 返回DH参数-theta
    QVector<Standard_Real> readDH_theta(void);
    //! 返回DH参数-d
    QVector<Standard_Real> readDH_d(void);
    //! 返回DH参数-a
    QVector<Standard_Real> readDH_a(void);
    //! 返回DH参数-alpha
    QVector<Standard_Real> readDH_alpha(void);
    //! 返回DOF(自由度)
    Standard_Real readDOF(void);
    //! 返回机器人关节类型
    QString readKind(void);
    //! 返回各关节速度范围
    QVector<Standard_Real> readMaxangle(int flag);
    //! 返回各关节运行最大速度
    QVector<Standard_Real> readVelmax(void);
    //! 返回大地坐标系
    gp_Trsf readT0(void);
private:
    QString configFile;
    QJsonObject rootObj;
};

#endif // CONFIGURATIONREADER_H
