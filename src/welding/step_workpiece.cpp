#include "step_workpiece.h"

#include <QFile>
#include <QFileInfo>
#include <QRegularExpression>
#include <QSaveFile>
#include <QSet>
#include <QStringList>

#include <cmath>
#include <limits>

namespace
{
struct Entity
{
    QString type;
    QStringList fields;
};

using Entities = QHash<int, Entity>;

int reference(const QString &field)
{
    return field.startsWith('#') ? field.mid(1).toInt() : 0;
}

// 拆平嵌套的引用列表，但保留引号内的空白、标点和 STEP 双单引号转义。
QStringList splitFields(const QString &text)
{
    QStringList fields;
    QString field;
    bool quoted = false;
    for (const QChar ch : text)
    {
        if (ch == '\'')
            quoted = !quoted;
        if (!quoted && (ch == '(' || ch == ')'))
            continue;
        if (!quoted && ch == ',')
        {
            fields.append(field.trimmed());
            field.clear();
        }
        else
        {
            field += ch;
        }
    }
    if (!field.trimmed().isEmpty())
        fields.append(field.trimmed());
    return fields;
}

QString unquote(const QString &field)
{
    if (field.size() >= 2 && field.startsWith('\'') && field.endsWith('\''))
        return field.mid(1, field.size() - 2).replace("''", "'");
    return field;
}

QString quote(QString value)
{
    return "'" + value.replace("'", "''") + "'";
}

// 严格按外边界拓扑遍历，保持工件原有的选点顺序，忽略曲线控制点和局部坐标系。
void collectVertices(const Entities &entities, int id, int level, QSet<int> &visited,
                     QVector<StepPoint> &points)
{
    static const QStringList path = {"CLOSED_SHELL", "ADVANCED_FACE",  "FACE_OUTER_BOUND",
                                     "EDGE_LOOP",    "ORIENTED_EDGE",  "EDGE_CURVE",
                                     "VERTEX_POINT", "CARTESIAN_POINT"};
    const auto it = entities.constFind(id);
    if (it == entities.cend() || it->type != path.at(level) || visited.contains(id))
        return;
    visited.insert(id);
    if (level + 1 < path.size())
    {
        for (const QString &field : it->fields)
        {
            const int child = reference(field);
            if (child > 0)
                collectVertices(entities, child, level + 1, visited, points);
        }
        return;
    }
    if (it->fields.size() != 4)
        return;
    bool okX, okY, okZ;
    const double x = it->fields.at(1).toDouble(&okX);
    const double y = it->fields.at(2).toDouble(&okY);
    const double z = it->fields.at(3).toDouble(&okZ);
    if (okX && okY && okZ && std::isfinite(x) && std::isfinite(y) && std::isfinite(z))
        points.append(StepPoint{id, x, y, z});
}

bool readTask(const Entities &entities, int taskId, int blockSize, StepWeldTask &task)
{
    const auto fields = entities.value(taskId).fields;
    if (fields.size() < 3 || fields.size() + 1 != blockSize)
        return false;
    const auto management = entities.value(reference(fields.at(0)));
    const auto parameters = entities.value(reference(fields.at(1)));
    const auto materials = entities.value(reference(fields.at(2)));
    if (management.type != "MANAGEMENT_INFO" || management.fields.size() != 3 ||
        parameters.type != "WELD_PARAMETER" || parameters.fields.size() != 3 ||
        materials.type != "MATERIALS" || materials.fields.size() != 2)
        return false;

    task.id = unquote(management.fields.at(0));
    task.author = unquote(management.fields.at(1));
    task.time = unquote(management.fields.at(2));
    task.current = unquote(parameters.fields.at(0));
    task.voltage = unquote(parameters.fields.at(1));
    task.speed = unquote(parameters.fields.at(2));
    task.workpieceMaterial = unquote(materials.fields.at(0));
    task.electrodeMaterial = unquote(materials.fields.at(1));
    QSet<int> seen;
    for (int i = 3; i < fields.size(); ++i)
    {
        const int seamId = reference(fields.at(i));
        const auto seam = entities.value(seamId);
        if (seam.type != "WELD_SEAM" || seam.fields.size() != 3 || seen.contains(seamId))
            return false;
        seen.insert(seamId);
        task.seams.append(StepSeam{reference(seam.fields.at(0)), reference(seam.fields.at(1)),
                                   unquote(seam.fields.at(2))});
    }
    return true;
}

QString ref(int id)
{
    return "#" + QString::number(id);
}

QByteArray serializeTask(const StepWeldTask &task, int id, const QString &newline)
{
    QStringList lines, seams;
    for (int i = 0; i < task.seams.size(); ++i)
        seams.append(ref(id + 4 + i));
    lines << ref(id) + " = WELDTASK(" + ref(id + 1) + ", " + ref(id + 2) + ", " + ref(id + 3) +
                 ",(" + seams.join(",") + "));";
    lines << ref(id + 1) + " = MANAGEMENT_INFO(" + quote(task.id) + "," + quote(task.author) + "," +
                 quote(task.time) + ");";
    lines << ref(id + 2) + " = WELD_PARAMETER(" + quote(task.current) + "," + quote(task.voltage) +
                 "," + quote(task.speed) + ");";
    lines << ref(id + 3) + " = MATERIALS(" + quote(task.workpieceMaterial) + "," +
                 quote(task.electrodeMaterial) + ");";
    for (int i = 0; i < task.seams.size(); ++i)
    {
        const auto &seam = task.seams.at(i);
        lines << seams.at(i) + " = WELD_SEAM(" + ref(seam.startId) + "," + ref(seam.endId) + "," +
                     quote(seam.jointType) + ");";
    }
    return lines.join(newline).toUtf8();
}
} // namespace

StepWorkpiece::StepWorkpiece(const QString &filePath) : filePath_(filePath)
{
    const QString suffix = QFileInfo(filePath).suffix().toLower();
    if (suffix != "step" && suffix != "stp")
    {
        error_ = "请选择 STEP 文件。";
        return;
    }
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly))
    {
        error_ = file.errorString();
        return;
    }
    source_ = file.readAll();
    error_ = file.error() == QFileDevice::NoError ? parse() : file.errorString();
}

QString StepWorkpiece::parse()
{
    static const QRegularExpression entityPattern(R"(^#(\d+)\s*=\s*(\w*)\s*\((.*)\)\s*;$)",
                                                  QRegularExpression::DotMatchesEverythingOption);
    static const QSet<QString> weldingTypes = {"WELDTASK", "MANAGEMENT_INFO", "WELD_PARAMETER",
                                               "MATERIALS", "WELD_SEAM"};
    Entities entities;
    QVector<int> shells;
    bool inData = false;
    bool dataEnded = false;
    bool inString = false;
    int taskId = 0;
    int blockSize = 0;
    int begin = -1;
    QByteArray statement;
    // 分号才是记录边界。字符串、注释内的分号和跨行实体不能作为分隔符。
    for (int i = 0; i < source_.size(); ++i)
    {
        const char ch = source_.at(i);
        if (!inString && ch == '/' && i + 1 < source_.size() && source_.at(i + 1) == '*')
        {
            const int end = source_.indexOf("*/", i + 2);
            if (end < 0)
                return "STEP 注释未闭合。";
            i = end + 1;
            if (begin >= 0)
                statement += ' ';
            continue;
        }
        if (begin < 0)
        {
            if (ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n')
                continue;
            begin = i;
        }
        if (ch == '\'')
            inString = !inString;
        statement += ch;
        if (ch != ';' || inString)
            continue;
        const int recordStart = begin;
        const QString record = QString::fromUtf8(statement);
        statement.clear();
        begin = -1;
        if (!inData)
        {
            inData = (record.trimmed().toUpper() == "DATA;");
            continue;
        }
        if (record.trimmed().toUpper() == "ENDSEC;")
        {
            dataEnded = true;
            if (!taskId)
                weldBegin_ = weldEnd_ = recordStart;
            break;
        }

        const auto match = entityPattern.match(record);
        const int id = match.captured(1).toInt();
        if (!match.hasMatch() || id <= 0 || entities.contains(id))
            return "STEP 实体格式或编号错误。";

        const QString type = match.captured(2).toUpper();
        if (type == "WELDTASK")
        {
            if (taskId)
                return "暂不支持同一文件中的多个焊接任务。";
            taskId = id;
            weldBegin_ = recordStart;
        }
        // 仅替换末尾完整的自定义块，拒绝把后续几何数据当成焊接记录覆盖。
        if (weldingTypes.contains(type) != (taskId != 0))
            return "STEP 焊接信息块位置异常。";
        if (taskId)
        {
            weldEnd_ = i + 1;
            ++blockSize;
        }
        else
        {
            maxGeometryId_ = qMax(maxGeometryId_, id);
        }
        if (type == "CLOSED_SHELL")
            shells.append(id);
        entities.insert(id, Entity{type, splitFields(match.captured(3))});
    }
    if (!dataEnded || weldBegin_ < 0 || weldEnd_ < 0)
        return "找不到完整的 STEP DATA 数据段。";
    QSet<int> visited;
    for (int id : shells)
        collectVertices(entities, id, 0, visited, points_);
    if (points_.isEmpty())
        return "未找到可用的 B-Rep 外边界顶点。";
    for (int i = 0; i < points_.size(); ++i)
        pointIndices_.insert(points_.at(i).id, i);
    if (taskId)
    {
        if (!readTask(entities, taskId, blockSize, task_))
            return "焊接任务的实体或引用不完整。";
        for (const auto &seam : task_.seams)
        {
            if (pointIndex(seam.startId) < 0 || pointIndex(seam.endId) < 0 ||
                seam.startId == seam.endId)
                return "焊缝引用了无效的顶点。";
        }
        hasTask_ = true;
    }
    return {};
}

bool StepWorkpiece::saveTask(const StepWeldTask &task, QString &error)
{
    error = error_;
    if (!error.isEmpty())
        return false;
    if (maxGeometryId_ > std::numeric_limits<int>::max() - 4 - task.seams.size())
    {
        error = "STEP 实体编号超出范围。";
        return false;
    }
    for (const auto &seam : task.seams)
    {
        if (pointIndex(seam.startId) < 0 || pointIndex(seam.endId) < 0 ||
            seam.startId == seam.endId)
        {
            error = "焊缝引用了无效的顶点。";
            return false;
        }
    }

    QFile current(filePath_);
    if (!current.open(QIODevice::ReadOnly) || current.readAll() != source_ ||
        current.error() != QFileDevice::NoError)
    {
        error = "STEP 文件已改变或不可读，请重新读取后再保存。";
        return false;
    }
    current.close();

    const QString newline = source_.contains("\r\n") ? "\r\n" : "\n";
    const QByteArray block = serializeTask(task, maxGeometryId_ + 1, newline);
    QByteArray result = source_.left(weldBegin_) + block;
    if (!hasTask_)
        result += newline.toLatin1();
    result += source_.mid(weldEnd_);

    QSaveFile file(filePath_);
    if (!file.open(QIODevice::WriteOnly) || file.write(result) != result.size() || !file.commit())
    {
        error = file.errorString();
        return false;
    }
    source_ = result;
    task_ = task;
    weldEnd_ = weldBegin_ + block.size();
    hasTask_ = true;
    return true;
}
