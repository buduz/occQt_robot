#include "configurationreader.h"
#include <QFile>
#include <QDebug>
ConfigurationReader::ConfigurationReader(const QString& configFile): configFile(configFile) {}

void ConfigurationReader::init(){
    QFile file(configFile);
    if(!file.open(QFile::ReadOnly | QFile::Text)){
        qDebug()<<"can't open error";
        return;
    }
    // 读取文件的全部内容
    QByteArray str=file.readAll();
    file.close();

    // QJsonParseError类用于在Json解析期间报告错误
    QJsonParseError jsonError;
    // 将json解析为UTF-8编码的json文档，并从中创建一个QJsonDocument
    // 如果解析成功，返回QJsonDocument,否则返回null
    QJsonDocument doc=QJsonDocument::fromJson(str,&jsonError);
    // 判断是否解析失败
    if(jsonError.error != QJsonParseError::NoError){
        qDebug()<<"Json formatting error!"<<jsonError.error;
        return;
    }
    rootObj=doc.object();
//    //根据键获得值
//    QJsonValue nameValue=rootObj.value("name");
//    if(rootObj.contains("name")){
//        qDebug()<<"name="<<nameValue.toString();
//    }

//    QJsonDocument doc = QJsonDocument::fromJson(file.readAll());
//    file.close();
//    return doc.object();
}

QString ConfigurationReader::readRobotname()
{
    QJsonValue nameValue=rootObj.value("name");
    return nameValue.toString();
}

QString ConfigurationReader::readModelKind(void)
{
    QJsonValue modelKindValue=rootObj.value("modelkind");
    return modelKindValue.toString();
}

QString ConfigurationReader::readModelFileType(void)
{
    QJsonValue modelFileType=rootObj.value("modelFileType");
    return modelFileType.toString();
}

QVector<Standard_Real> ConfigurationReader::readDH_theta()
{
    QVector<Standard_Real> thetaArray;
    QJsonValue DHValue=rootObj.value("DH");
    if(DHValue.type()==QJsonValue::Object){
        QJsonObject DHObj=DHValue.toObject();
        QJsonValue thetaValue = DHObj.value("theta");
        // 判断是否是Array类型
        if (thetaValue.type() == QJsonValue::Array) {
            // 转换为QJsonArray类型
            QJsonArray thetaArray1 = thetaValue.toArray();
            for (int i = 0; i < thetaArray1.size(); i++) {
                QJsonValue theta = thetaArray1.at(i);
                thetaArray.append(theta.toDouble()*M_PI);
            }
        }
    }
    return thetaArray;
}

QVector<Standard_Real> ConfigurationReader::readDH_d(void)
{
    QVector<Standard_Real> dArray;
    QJsonValue DHValue=rootObj.value("DH");
    if(DHValue.type()==QJsonValue::Object){
        QJsonObject DHObj=DHValue.toObject();
        QJsonValue dValue = DHObj.value("d");
        // 判断是否是Array类型
        if (dValue.type() == QJsonValue::Array) {
            // 转换为QJsonArray类型
            QJsonArray dArray1 = dValue.toArray();
            for (int i = 0; i < dArray1.size(); i++) {
                QJsonValue theta = dArray1.at(i);
                dArray.append(theta.toDouble());
            }
        }
    }
    return dArray;
}

QVector<Standard_Real> ConfigurationReader::readDH_a(void)
{
    QVector<Standard_Real> aArray;
    QJsonValue DHValue=rootObj.value("DH");
    if(DHValue.type()==QJsonValue::Object){
        QJsonObject DHObj=DHValue.toObject();
        QJsonValue aValue = DHObj.value("a");
        // 判断是否是Array类型
        if (aValue.type() == QJsonValue::Array) {
            // 转换为QJsonArray类型
            QJsonArray aArray1 = aValue.toArray();
            for (int i = 0; i < aArray1.size(); i++) {
                QJsonValue theta = aArray1.at(i);
                aArray.append(theta.toDouble());
            }
        }
    }
    return aArray;
}

QVector<Standard_Real> ConfigurationReader::readDH_alpha(void)
{
    QVector<Standard_Real> alphaArray;
    QJsonValue DHValue=rootObj.value("DH");
    if(DHValue.type()==QJsonValue::Object){
        QJsonObject DHObj=DHValue.toObject();
        QJsonValue alphaValue = DHObj.value("alpha");
        // 判断是否是Array类型
        if (alphaValue.type() == QJsonValue::Array) {
            // 转换为QJsonArray类型
            QJsonArray alphaArray1 = alphaValue.toArray();
            for (int i = 0; i < alphaArray1.size(); i++) {
                QJsonValue theta = alphaArray1.at(i);
                alphaArray.append(theta.toDouble()*M_PI);
            }
        }
    }
    return alphaArray;
}

Standard_Real ConfigurationReader::readDOF(void)
{
    QJsonValue DOFValue=rootObj.value("DOF");
    return DOFValue.toInt();
}

QString ConfigurationReader::readKind()
{
    QJsonValue kindValue=rootObj.value("kind");
    return kindValue.toString();
}

QVector<Standard_Real> ConfigurationReader::readMaxangle(int flag)
{
    QVector<Standard_Real> maxangle;
    // 根键获取值
    QJsonValue maxangleValue = rootObj.value("maxangle");
    // 判断类型是否是数组类型
    if (maxangleValue.type() == QJsonValue::Array) {
        // 转换成数组类型
        QJsonArray maxangleArray = maxangleValue.toArray();
        // 遍历数组

        // 获取数组的第一个元素，类型是QJsonValue
        QJsonValue maxangleValueChild = maxangleArray.at(flag);
        // 判断是不是数组类型
        if (maxangleValueChild.type() == QJsonValue::Array) {
            // 转换成数组类型
            QJsonArray maxangleArr = maxangleValueChild.toArray();

            for (int i = 0; i < maxangleArr.size(); i++) {
                QJsonValue maxangle1 = maxangleArr.at(i);
                maxangle.append(maxangle1.toDouble());
            }

        }

    }
    return maxangle;

}

QVector<Standard_Real> ConfigurationReader::readVelmax(void)
{
    QVector<Standard_Real> velmaxArray;
    QJsonValue velmaxValue = rootObj.value("velmax");
    // 判断是否是Array类型
    if (velmaxValue.type() == QJsonValue::Array) {
        // 转换为QJsonArray类型
        QJsonArray velmaxArray1 = velmaxValue.toArray();
        for (int i = 0; i < velmaxArray1.size(); i++) {
            QJsonValue velmax = velmaxArray1.at(i);
            velmaxArray.append(velmax.toDouble()/180*M_PI);
        }
    }
    return velmaxArray;
}

gp_Trsf ConfigurationReader::readT0(void)
{
    QVector<QVector<Standard_Real>> T0_VEC;
    //QVector<Standard_Real> T0_ROW;
    // 根键获取值
    QJsonValue T0Value = rootObj.value("T0");
    // 判断类型是否是数组类型
    if (T0Value.type() == QJsonValue::Array) {
        // 转换成数组类型
        QJsonArray T0Array = T0Value.toArray();
        // 遍历数组
        // 获取数组的第一个元素，类型是QJsonValue
        for(int flag=0;flag<4;flag++)
        {
            QJsonValue T0ValueChild = T0Array.at(flag);
            // 判断是不是数组类型
            if (T0ValueChild.type() == QJsonValue::Array) {
                // 转换成数组类型
                QJsonArray T0_row = T0ValueChild.toArray();

                QVector<Standard_Real> T0_ROW;  //每行的向量初始化

                for (int i = 0; i < T0_row.size(); i++) {
                    QJsonValue element = T0_row.at(i);
                    T0_ROW.append(element.toDouble());
                }
                T0_VEC.append(T0_ROW);
            }
        }
    }
//    gp_Trsf test;
//    test.SetTranslation(gp_Vec(0,0,0));
    gp_Trsf T0;
    T0.SetValues(T0_VEC[0][0],T0_VEC[0][1],T0_VEC[0][2],T0_VEC[0][3],
                 T0_VEC[1][0],T0_VEC[1][1],T0_VEC[1][2],T0_VEC[1][3],
                 T0_VEC[2][0],T0_VEC[2][1],T0_VEC[2][2],T0_VEC[2][3]);
    return T0;
}
