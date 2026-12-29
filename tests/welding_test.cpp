#include "step_workpiece.h"

#include <QCoreApplication>
#include <QDebug>
#include <QDir>
#include <QFile>
#include <QTemporaryDir>

#define CHECK(condition)                                                                           \
    do                                                                                             \
    {                                                                                              \
        if (!(condition))                                                                          \
        {                                                                                          \
            qCritical() << __LINE__ << #condition;                                                 \
            return 1;                                                                              \
        }                                                                                          \
    } while (false)

static bool putFile(const QString &path, const QByteArray &bytes)
{
    QFile file(path);
    return file.open(QIODevice::WriteOnly) && file.write(bytes) == bytes.size();
}

static QByteArray readFile(const QString &path)
{
    QFile file(path);
    return file.open(QIODevice::ReadOnly) ? file.readAll() : QByteArray();
}

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    const QDir source(app.arguments().value(1, "."));
    QTemporaryDir temp;
    CHECK(temp.isValid());
    const QString path = temp.filePath("工件.STP");
    for (const QString &name : QStringList{"01", "02", "05", "06"})
    {
        const QString asset = source.filePath("Robot/工件&障碍物/" + name + "/step/link0.STEP");
        const QByteArray original = readFile(asset);
        CHECK(!original.isEmpty() && putFile(path, original));
        StepWorkpiece model(path);
        if (!model.error().isEmpty())
            qCritical() << name << model.error();
        CHECK(model.error().isEmpty() && model.points().size() >= 2);
        CHECK(model.hasTask() == (name == "01" || name == "05"));
        if (model.hasTask())
        {
            CHECK(model.task().seams.size() == 1);
            const auto &seam = model.task().seams.first();
            CHECK(seam.startId == (name == "01" ? 185 : 129));
            CHECK(seam.endId == (name == "01" ? 29 : 304));
            CHECK(seam.jointType == "Tee_joint");
        }

        StepWeldTask task = model.task();
        task.author = "李工, O'Neil; (A)";
        task.seams.append(StepSeam{model.points().at(0).id, model.points().at(1).id, "Butt_joint"});
        QString error;
        CHECK(model.saveTask(task, error));
        const QByteArray once = readFile(path);
        CHECK(model.saveTask(task, error) && readFile(path) == once);
        StepWorkpiece reloaded(path);
        CHECK(reloaded.error().isEmpty() && reloaded.task().author == task.author);
        CHECK(reloaded.task().seams.size() == task.seams.size());
        CHECK(reloaded.task().seams.last().jointType == "Butt_joint");
        CHECK(once.count("WELDTASK(") == 1 &&
              once.endsWith(original.mid(original.lastIndexOf("ENDSEC;"))));
        task.seams.clear();
        CHECK(model.saveTask(task, error));
        StepWorkpiece empty(path);
        CHECK(empty.error().isEmpty() && empty.hasTask() && empty.task().seams.isEmpty());
        CHECK(putFile(path, original));
        CHECK(!model.saveTask(task, error) && readFile(path) == original);
    }

    // 两个壳体、非连续且乱序的实体编号、跨行实体和引用共享。
    const QByteArray data = "ISO-10303-21; HEADER; ENDSEC; DATA;\n"
                            "#302=CARTESIAN_POINT('a;#77', (1.,2.,3.)); #1=CLOSED_SHELL('',(#9));\n"
                            "#9=ADVANCED_FACE('',(#8),#2,.T.); #8=FACE_OUTER_BOUND('',#7,.T.);\n"
                            "#7=EDGE_LOOP('',(#20)); #20=ORIENTED_EDGE('',*,*,#22,.T.);\n"
                            "#22=EDGE_CURVE('',#23,#24,#25,.T.); #23=VERTEX_POINT('',#302);\n"
                            "#24=VERTEX_POINT('',#42); #42=CARTESIAN_POINT('',(0.,\n 0.,0.));\n"
                            "#30=CLOSED_SHELL('',(#9)); #99=MANIFOLD_SOLID_BREP('',#1);\n"
                            "ENDSEC; END-ISO-10303-21;";
    CHECK(putFile(path, data));
    StepWorkpiece model(path);
    CHECK(model.error().isEmpty() && model.points().size() == 2 && model.pointIndex(302) == 0);
    StepWeldTask task;
    QString error;
    task.seams.append(StepSeam{302, 700, "Bad"});
    CHECK(!model.saveTask(task, error) && readFile(path) == data);
    task.seams[0].endId = 42;
    CHECK(model.saveTask(task, error));
    CHECK(readFile(path).contains("#303 = WELDTASK"));
    CHECK(StepWorkpiece(path).error().isEmpty());

    for (const QByteArray &invalid :
         QList<QByteArray>{{},
                           "DATA; #x; ENDSEC;",
                           data.left(data.lastIndexOf("ENDSEC;")),
                           QByteArray(data).replace("#23=VERTEX", "#24=VERTEX"),
                           QByteArray(data).replace("#7=EDGE_LOOP", "#7=BROKEN"),
                           QByteArray(data).replace("#99=", "#101=WELDTASK(#1,#2,#3); #99=")})
    {
        CHECK(putFile(path, invalid));
        StepWorkpiece broken(path);
        CHECK(!broken.error().isEmpty() && !broken.saveTask(task, error) &&
              readFile(path) == invalid);
    }
    return 0;
}
