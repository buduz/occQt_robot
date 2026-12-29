#include "weld_information.h"

#include "occ_view.h"
#include "robot_model.h"
#include "ui_weld_information.h"

#include <Geom_CartesianPoint.hxx>
#include <Precision.hxx>
#include <Prs3d_PointAspect.hxx>
#include <QCloseEvent>
#include <QDateTime>
#include <QDir>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QSignalBlocker>

namespace
{
QString timestamp()
{
    return QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss");
}

gp_Pnt worldPoint(const StepPoint &point, const gp_Trsf &base)
{
    // 自定义 STEP 焊缝坐标为工件局部毫米值，仿真和规划使用世界坐标系下的米。
    return gp_Pnt(point.x / 1000, point.y / 1000, point.z / 1000).Transformed(base);
}

QVector3D asVector(const gp_Pnt &point)
{
    return QVector3D(point.X(), point.Y(), point.Z());
}

void colorMarker(const Handle(AIS_Point) & point, Quantity_NameOfColor color)
{
    point->Attributes()->SetPointAspect(
        new Prs3d_PointAspect(Aspect_TOM_BALL, Quantity_Color(color), 2));
}

void saveMetadata(RobotModel &model, const StepWeldTask &task)
{
    WeldTaskInfo info;
    info.id = task.id;
    info.author = task.author;
    info.time = task.time;
    info.current = task.current;
    info.voltage = task.voltage;
    info.weldSpeed = task.speed;
    info.workpieceM = task.workpieceMaterial;
    info.electrodeM = task.electrodeMaterial;
    info.weldSeams = model.weldSeams;
    model.weldTasks.clear();
    model.addWeldTask(info);
}
} // namespace

WeldInformation::WeldInformation(QWidget *parent, RobotModel *currentRobot, OccView *occView)
    : QMainWindow(parent), ui(new Ui::WeldInformation), robot_(currentRobot), view_(occView)
{
    ui->setupUi(this);
    setWindowTitle(tr("焊接信息设计"));
    ui->tableWidget->setEditTriggers(QAbstractItemView::NoEditTriggers);
    ui->lineEdit_time->setText(timestamp());
    ui->lineEdit_time->setReadOnly(true);
    ui->pushButton->setEnabled(false);
    if (!robot_ || !view_)
        return;

    QStringList warnings;
    QHash<QString, int> nameCounts;
    for (RobotModel *model : robot_->equipment)
    {
        if (!model || model->modelFileType.compare("step", Qt::CaseInsensitive) != 0)
            continue;
        const QDir directory(model->filePath + "/step");
        QString filename = "link0." + model->modelFileType;
        if (!directory.exists(filename))
        {
            const auto matches = directory.entryList(QStringList(filename), QDir::Files);
            if (matches.size() == 1)
                filename = matches.first();
        }
        StepWorkpiece document(directory.filePath(filename));
        if (!document.error().isEmpty())
        {
            warnings.append(document.filePath() + "\n" + document.error());
            continue;
        }
        StepWeldTask draft = readForm();
        if (!model->weldTasks.isEmpty())
        {
            const auto &info = model->weldTasks.last();
            draft = {info.id,         info.author,     info.time,
                     info.current,    info.voltage,    info.weldSpeed,
                     info.workpieceM, info.electrodeM, {}};
        }

        // 下拉列表与可用 STEP 实例一一对应，工件名和原始 equipment 下标都不能作为键。
        pieces_.append(Workpiece{model, document, draft, {}});
        const int occurrence = ++nameCounts[model->robotName];
        ui->comboBox->addItem(occurrence == 1
                                  ? model->robotName
                                  : tr("%1 (%2)").arg(model->robotName).arg(occurrence));
    }
    if (!warnings.isEmpty())
        QMessageBox::warning(this, tr("无法读取工件"), warnings.join("\n"));
    if (pieces_.isEmpty())
        return;

    auto *menu = menuBar()->addMenu(tr("焊接任务"));
    connect(menu->addAction(tr("读取所有工件的焊接信息")), &QAction::triggered, this,
            &WeldInformation::readWeldInfo);
    connect(menu->addAction(tr("写入当前工件的焊接信息")), &QAction::triggered, this,
            &WeldInformation::writeWeldInfo);
    connect(menu->addAction(tr("清空场景中的焊接信息")), &QAction::triggered, this,
            &WeldInformation::clearWeldInfo);
    connect(ui->comboBox, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            &WeldInformation::selectWorkpiece);
    for (auto *box : {ui->startPoint, ui->endPoint})
        connect(box, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
                &WeldInformation::updatePreview);
    connect(ui->pushButton, &QPushButton::clicked, this, &WeldInformation::addSeam);
    connect(view_, &OccView::selectionChanged, this, &WeldInformation::selectPoint);
    selectWorkpiece(0);
}

WeldInformation::~WeldInformation()
{
    delete ui;
}

void WeldInformation::hideMarkers()
{
    if (active_ < 0)
        return;
    const auto &context = view_->getContext();
    if (!preview_.IsNull())
    {
        context->Remove(preview_, Standard_False);
        preview_.Nullify();
    }
    for (const auto &marker : pieces_[active_].markers)
        context->Remove(marker, Standard_False);
}

void WeldInformation::selectWorkpiece(int index)
{
    if (index < 0 || index >= pieces_.size())
        return;
    if (active_ >= 0)
        pieces_[active_].draft = readForm();
    hideMarkers();
    active_ = index;
    auto &piece = pieces_[active_];
    fillForm(piece.draft);
    ui->tableWidget->setRowCount(0);
    for (const auto &seam : piece.model->weldSeams)
        appendRow(seam);

    const QSignalBlocker startBlocker(ui->startPoint), endBlocker(ui->endPoint);
    ui->startPoint->clear();
    ui->endPoint->clear();
    piece.markers.clear();
    for (const auto &point : piece.document.points())
    {
        Handle(AIS_Point) marker =
            new AIS_Point(new Geom_CartesianPoint(worldPoint(point, piece.model->basePose)));
        colorMarker(marker, Quantity_NOC_BLUE1);
        piece.markers.append(marker);
        view_->getContext()->Display(marker, Standard_False);
        const QString label = tr("点%1").arg(piece.markers.size());
        ui->startPoint->addItem(label);
        ui->endPoint->addItem(label);
    }
    ui->startPoint->setCurrentIndex(-1);
    ui->endPoint->setCurrentIndex(-1);
    ui->pushButton->setEnabled(false);
    view_->redraw();
}

void WeldInformation::selectPoint()
{
    const auto &context = view_->getContext();
    if (active_ < 0 || context->NbSelected() != 1)
        return;
    context->InitSelected();
    const auto marker = Handle(AIS_Point)::DownCast(context->SelectedInteractive());
    const int index = pieces_[active_].markers.indexOf(marker);
    if (index < 0)
        return;
    if (ui->startPoint->currentIndex() < 0 || ui->endPoint->currentIndex() >= 0)
    {
        const QSignalBlocker endBlocker(ui->endPoint);
        ui->endPoint->setCurrentIndex(-1);
        const QSignalBlocker startBlocker(ui->startPoint);
        ui->startPoint->setCurrentIndex(index);
        updatePreview();
    }
    else
    {
        ui->endPoint->setCurrentIndex(index);
    }
}

WeldSeam WeldInformation::makeSeam(Workpiece &piece, int start, int end, const QString &joint) const
{
    WeldSeam seam;
    const auto &points = piece.document.points();
    if (start < 0 || start >= points.size() || end < 0 || end >= points.size())
        return seam;
    const auto &a = points.at(start);
    const auto &b = points.at(end);
    const gp_Pnt from = worldPoint(a, piece.model->basePose);
    const gp_Pnt to = worldPoint(b, piece.model->basePose);
    if (from.Distance(to) <= Precision::Confusion())
        return seam;

    seam.fromWhichEquipment = piece.model->robotName;
    seam.startPointIndex = start + 1;
    seam.endPointIndex = end + 1;
    seam.startPointStepIndex = a.id;
    seam.endPointStepIndex = b.id;
    seam.startPointPos = QVector3D(a.x, a.y, a.z);
    seam.endPointPos = QVector3D(b.x, b.y, b.z);
    seam.globalStartPointPos = asVector(from);
    seam.globalEndPointPos = asVector(to);
    seam.jointType = joint;
    seam.aisStartPoint = piece.markers.value(start);
    seam.aisEndPoint = piece.markers.value(end);
    if (seam.aisStartPoint.IsNull())
        seam.aisStartPoint = new AIS_Point(new Geom_CartesianPoint(from));
    if (seam.aisEndPoint.IsNull())
        seam.aisEndPoint = new AIS_Point(new Geom_CartesianPoint(to));
    seam.aisLine = new AIS_Line(new Geom_CartesianPoint(from), new Geom_CartesianPoint(to));
    seam.aisLine->SetColor(Quantity_NOC_RED);
    seam.aisLine->SetWidth(3);
    return seam;
}

void WeldInformation::updatePreview()
{
    if (active_ < 0)
        return;
    auto &piece = pieces_[active_];
    const auto &context = view_->getContext();
    const int start = ui->startPoint->currentIndex();
    const int end = ui->endPoint->currentIndex();
    for (int i = 0; i < piece.markers.size(); ++i)
    {
        colorMarker(piece.markers.at(i),
                    i == start || i == end ? Quantity_NOC_RED : Quantity_NOC_BLUE1);
        context->Redisplay(piece.markers.at(i), Standard_False);
    }
    if (!preview_.IsNull())
        context->Remove(preview_, Standard_False);
    preview_ = makeSeam(piece, start, end, {}).aisLine;
    if (!preview_.IsNull())
        context->Display(preview_, Standard_False);
    ui->pushButton->setEnabled(!preview_.IsNull());
    view_->redraw();
}

void WeldInformation::addSeam()
{
    if (active_ < 0)
        return;
    auto &piece = pieces_[active_];
    const QString joint = ui->joint->currentText().section('(', -1).section(')', 0, 0);
    const auto seam =
        makeSeam(piece, ui->startPoint->currentIndex(), ui->endPoint->currentIndex(), joint);
    if (seam.aisLine.IsNull())
        return;
    piece.model->addWeldSeam(seam);
    robot_->addWeldSeam(seam);
    view_->getContext()->Display(seam.aisLine, Standard_False);
    appendRow(seam);
    const QSignalBlocker startBlocker(ui->startPoint), endBlocker(ui->endPoint);
    ui->startPoint->setCurrentIndex(-1);
    ui->endPoint->setCurrentIndex(-1);
    updatePreview();
    emit seamsChanged();
}

void WeldInformation::appendRow(const WeldSeam &seam)
{
    const int row = ui->tableWidget->rowCount();
    ui->tableWidget->insertRow(row);
    const QStringList values = {QString::number(row + 1), tr("点%1").arg(seam.startPointIndex),
                                tr("点%1").arg(seam.endPointIndex)};
    for (int column = 0; column < values.size(); ++column)
    {
        auto *item = new QTableWidgetItem(values.at(column));
        item->setTextAlignment(Qt::AlignCenter);
        ui->tableWidget->setItem(row, column, item);
    }
}

StepWeldTask WeldInformation::readForm() const
{
    return {
        ui->lineEdit_name->text(),       ui->lineEdit_author->text(),     ui->lineEdit_time->text(),
        ui->lineEdit_current->text(),    ui->lineEdit_voltage->text(),    ui->lineEdit_V->text(),
        ui->lineEdit_equipmentM->text(), ui->lineEdit_electrodeM->text(), {}};
}

void WeldInformation::fillForm(const StepWeldTask &task)
{
    ui->lineEdit_name->setText(task.id);
    ui->lineEdit_author->setText(task.author);
    ui->lineEdit_time->setText(task.time);
    ui->lineEdit_current->setText(task.current);
    ui->lineEdit_voltage->setText(task.voltage);
    ui->lineEdit_V->setText(task.speed);
    ui->lineEdit_equipmentM->setText(task.workpieceMaterial);
    ui->lineEdit_electrodeM->setText(task.electrodeMaterial);
}

void WeldInformation::writeWeldInfo()
{
    if (active_ < 0)
        return;
    auto &piece = pieces_[active_];
    auto task = readForm();
    task.time = timestamp();
    for (const auto &seam : piece.model->weldSeams)
        task.seams.append(
            StepSeam{seam.startPointStepIndex, seam.endPointStepIndex, seam.jointType});
    QString error;
    if (!piece.document.saveTask(task, error))
    {
        QMessageBox::warning(this, tr("写入失败"), piece.document.filePath() + "\n" + error);
        return;
    }
    saveMetadata(*piece.model, task);
    fillForm(task);
    QMessageBox::information(this, tr("写入成功"), piece.document.filePath());
}

void WeldInformation::readWeldInfo()
{
    // 先检查全部文件及端点，任一文件损坏时保留当前设计。
    auto loaded = pieces_;
    QVector<QVector<WeldSeam>> seams(loaded.size());
    bool hasTask = false;
    for (int i = 0; i < loaded.size(); ++i)
    {
        auto &piece = loaded[i];
        piece.document = StepWorkpiece(piece.document.filePath());
        if (!piece.document.error().isEmpty())
        {
            QMessageBox::warning(this, tr("读取失败"),
                                 piece.document.filePath() + "\n" + piece.document.error());
            return;
        }
        piece.markers.clear();
        if (!piece.document.hasTask())
            continue;
        hasTask = true;
        piece.draft = piece.document.task();
        for (const auto &record : piece.draft.seams)
        {
            const auto seam = makeSeam(piece, piece.document.pointIndex(record.startId),
                                       piece.document.pointIndex(record.endId), record.jointType);
            if (seam.aisLine.IsNull())
            {
                QMessageBox::warning(
                    this, tr("读取失败"),
                    tr("焊缝端点重合，请检查工件 %1。").arg(piece.model->robotName));
                return;
            }
            seams[i].append(seam);
        }
    }
    if (!hasTask)
    {
        QMessageBox::information(this, tr("读取焊接信息"), tr("当前工件均未包含焊接任务。"));
        return;
    }

    const int previous = active_;
    hideMarkers();
    active_ = -1;
    clearWeldInfo();
    pieces_ = loaded;
    for (int i = 0; i < pieces_.size(); ++i)
    {
        auto &piece = pieces_[i];
        if (!piece.document.hasTask())
            continue;
        for (const auto &seam : seams.at(i))
        {
            piece.model->addWeldSeam(seam);
            robot_->addWeldSeam(seam);
            view_->getContext()->Display(seam.aisLine, Standard_False);
        }
        saveMetadata(*piece.model, piece.draft);
    }
    selectWorkpiece(previous);
    emit seamsChanged();
}

void WeldInformation::clearWeldInfo()
{
    for (const auto &seam : robot_->weldSeams)
    {
        if (!seam.aisLine.IsNull())
            view_->getContext()->Remove(seam.aisLine, Standard_False);
    }
    robot_->weldSeams.clear();
    for (RobotModel *model : robot_->equipment)
    {
        if (!model)
            continue;
        model->weldSeams.clear();
        model->weldTasks.clear();
    }
    if (active_ >= 0)
    {
        selectWorkpiece(active_);
        emit seamsChanged();
    }
}

void WeldInformation::closeEvent(QCloseEvent *event)
{
    hideMarkers();
    if (view_)
        view_->redraw();
    QMainWindow::closeEvent(event);
}
