#pragma execution_character_set("utf-8")
#include "ptextract.h"
#include <QMessageBox>
#include <QFile>
#include <QTextStream>
#include <QDebug>
#include <iostream>
PTExtract::PTExtract(const QString& stepFile)
{
    if(!(stepFile.endsWith(".stp")||stepFile.endsWith(".step")||stepFile.endsWith(".STEP")))
    {
        QMessageBox::warning(nullptr,"注意","模型文件不是step格式！");
        return;
    }
    QFile file(stepFile);
    if(!file.open(QIODevice::ReadOnly | QIODevice::Text))
    {
        QMessageBox::warning(nullptr,"注意","文件无法进行阅读！");
        return;
    }
    QTextStream in(&file);
    while(!in.atEnd())
    {
        QString line = in.readLine();
        allTextLine.append(line);
        if(getEntityKeyword(line)=="WELDTASK")
        {
            startWeld=allTextLine.size()-1;
        }
        if(line=="ENDSEC;"&&entityNum!=0)
        {
            endWeld=allTextLine.size();
        }
        if(line=="DATA;")
        {
            isDataFlag=true;
        }
        else if((line=="ENDSEC;"&&entityNum!=0)||(getEntityKeyword(line)=="WELDTASK"&&entityNum!=0))
        {
            isDataFlag=false;
        }
        if(line.contains("MANIFOLD_SOLID_BREP"))
        {
            isBRep=true;
        }
        if(isDataFlag)
        {
            textLine.append(line);
            entityNum=entityNum+1;
        }
    }
    if(startWeld==0) startWeld=endWeld-1;
    textLine.remove(0);
    entityNum=entityNum-1;
    if(!isBRep)
    {
        QMessageBox::warning(nullptr,"注意","工件模型没有使用边界表示法（B_Rep）构建模型");
        return;
    }
    for(int i=0;i<entityNum;i++)
    {
        everyEntity myEntity;
        QStringList parts1 = textLine[i].split("=");
        QString beforeEqual=parts1.first();
        myEntity.entity_ID=beforeEqual.trimmed(); //去掉提取到的字符串的空格
        QString afterEqual=parts1.at(1);
        QStringList parts2=afterEqual.split("(");
        myEntity.entity_Keyword=parts2.first().trimmed();
        if(myEntity.entity_Keyword=="CLOSED_SHELL") shellIndex.append(myEntity.entity_ID);
        int parenthesesIndex = textLine[i].indexOf("("); // 找到第一个“（”的位置
        QString afterFirstParenthesis;
        if (parenthesesIndex != -1) {
            afterFirstParenthesis = textLine[i].mid(parenthesesIndex + 1);
        } else {
            afterFirstParenthesis = afterEqual;
        }
        afterFirstParenthesis.remove("(");
        afterFirstParenthesis.remove(")");
        afterFirstParenthesis.remove(";");
        QStringList attrList=afterFirstParenthesis.split(",");
        QVector<QString> attr;
        for(int j=0;j<attrList.size();j++)
        {
            attr.append(attrList.at(j).trimmed());
        }
        myEntity.entity_Attr=attr;
        entityInformation.append(myEntity);
    }
    for(int i=0;i<shellIndex.size();i++)
    {
        for(int j=0;j<entityInformation[dataProcess(shellIndex[0])].entity_Attr.size();j++)
        {
            QString advancedFaceStr=entityInformation[dataProcess(shellIndex[0])].entity_Attr[j];
            if(!advancedFaceStr.startsWith("#")) continue;
            if(entityInformation[dataProcess(advancedFaceStr)].entity_Keyword!="ADVANCED_FACE") continue;
            int advancedFaceIndex=dataProcess(advancedFaceStr);
            for(int k=0;k<entityInformation[advancedFaceIndex].entity_Attr.size();k++)
            {
                QString faceOuterBoundStr=entityInformation[advancedFaceIndex].entity_Attr[k];
                if(!faceOuterBoundStr.startsWith("#")) continue;
                if(entityInformation[dataProcess(faceOuterBoundStr)].entity_Keyword!="FACE_OUTER_BOUND") continue;
                int faceOuterBoundIndex=dataProcess(faceOuterBoundStr);
                int edgeLoopIndex=dataProcess(entityInformation[faceOuterBoundIndex].entity_Attr[1]);
                for(int x=0;x<entityInformation[edgeLoopIndex].entity_Attr.size();x++)
                {
                    QString orientedEdgeStr=entityInformation[edgeLoopIndex].entity_Attr[x];
                    if(!orientedEdgeStr.startsWith("#")) continue;
                    int orientedEdgeIndex=dataProcess(orientedEdgeStr);
                    int edgeCurveIndex=dataProcess(entityInformation[orientedEdgeIndex].entity_Attr[3]);
                    int vertexPointIndex1=dataProcess(entityInformation[edgeCurveIndex].entity_Attr[1]);
                    int vertexPointIndex2=dataProcess(entityInformation[edgeCurveIndex].entity_Attr[2]);
                    int cartesianPointIndex1=dataProcess(entityInformation[vertexPointIndex1].entity_Attr[1]);
                    int cartesianPointIndex2=dataProcess(entityInformation[vertexPointIndex2].entity_Attr[1]);
                    extractPoint(cartesianPointIndex1);
                    extractPoint(cartesianPointIndex2);
                }
            }
        }
    }
}
int PTExtract::dataProcess(QString str)
{
    QStringList strList=str.split("#");
    return strList[1].toInt()-1;
}
void PTExtract::extractPoint(int cartesianPointIndex)
{
    if(ifHaveExist(cartesianPointIndex)) return;
    cartesianPoint myCartesianPoint;
    myCartesianPoint.point_Id=cartesianPointIndex;
    myCartesianPoint.point_Name=QString("点").append(QString::number((point.size()+1)));
    myCartesianPoint.x=entityInformation[cartesianPointIndex].entity_Attr[1].toDouble();
    myCartesianPoint.y=entityInformation[cartesianPointIndex].entity_Attr[2].toDouble();
    myCartesianPoint.z=entityInformation[cartesianPointIndex].entity_Attr[3].toDouble();
    point.append(myCartesianPoint);
}
bool PTExtract::ifHaveExist(int id)
{
    for(int i=0;i<point.size();i++)
    {
        if(id==point[i].point_Id) return true;
    }
    return false;
}
QVector<cartesianPoint> PTExtract::getPoint(void)
{
    return point;
}
QString PTExtract::getEntityKeyword(QString in)
{
    if(!in.startsWith("#")) return "null";
    QStringList parts1 = in.split("=");
    QString afterEqual=parts1.at(1);
    QStringList parts2=afterEqual.split("(");
    return parts2.first().trimmed();
}
QVector<QString> PTExtract::getEntityAttr(QString line)
{
    QStringList parts1 = line.split("=");
    QString afterEqual=parts1.at(1);
    int parenthesesIndex = line.indexOf("("); // 找到第一个“（”的位置
    QString afterFirstParenthesis;
    if (parenthesesIndex != -1) {
        afterFirstParenthesis = line.mid(parenthesesIndex + 1);
    } else {
        afterFirstParenthesis = afterEqual;
    }
    afterFirstParenthesis.remove("("); //删去“（”、“）”、“；”,使用“，”划分所有的属性
    afterFirstParenthesis.remove(")");
    afterFirstParenthesis.remove(";");
    QStringList attrList=afterFirstParenthesis.split(",");
    QVector<QString> attr;
    for(int j=0;j<attrList.size();j++)
    {
        attr.append(attrList.at(j).trimmed());
    }
    return attr;
}
