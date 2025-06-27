#ifndef PTEXTRACT_H
#define PTEXTRACT_H
#include <QObject>
#include <QVector>
struct everyEntity{
    QString entity_ID;              //实体标识符
    QString entity_Keyword;         //实体关键字
    QVector<QString> entity_Attr;   //实体属性
};
struct cartesianPoint{
    int point_Id;
    QString point_Name;
    double x,y,z;
};
class PTExtract
{
public:
    PTExtract(const QString& stepFile);
    QVector<cartesianPoint> getPoint(void);
    QVector<QString> getEntityAttr(QString line);
    QString getEntityKeyword(QString in);
    int startWeld=0;
    int endWeld=0;
    int entityNum=0;
    QVector<QString> allTextLine;
    QVector<everyEntity> entityInformation;
private:
    int dataProcess(QString str);
    void extractPoint(int cartesianPointIndex);
    bool ifHaveExist(int id);
    QVector<QString> textLine;
    bool isDataFlag=false;
    bool isBRep=false;
    QVector<QString> shellIndex;
    QVector<cartesianPoint> point;
};
#endif // PTEXTRACT_H
