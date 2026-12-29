#include "teachwidget.h"
#include "changenum.h"
#include "changet0.h"

#include <QHeaderView>
#include <QTableWidget>
#include <QVBoxLayout>

teachWidget::teachWidget(QWidget *parent, robot &arm, Panel panel) : QWidget(parent)
{
    const bool joints = panel == Panel::Joints;
    auto *table = new QTableWidget(joints ? 7 : 6, 2, this);
    auto *layout = new QVBoxLayout(this);
    layout->setContentsMargins(0,0,0,0);
    layout->addWidget(table);
    table->verticalHeader()->hide();
    table->horizontalHeader()->hide();
    table->verticalHeader()->setDefaultSectionSize(48);
    table->horizontalHeader()->resizeSection(0,70);
    table->horizontalHeader()->setStretchLastSection(true);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    const auto addRow = [table](int row, const QString &label, QWidget *editor) {
        auto *item = new QTableWidgetItem(label);
        item->setTextAlignment(Qt::AlignCenter);
        table->setItem(row,0,item);
        table->setCellWidget(row,1,editor);
    };
    if (joints) {
        auto *base = new changeT0(this, arm);
        connect(base, &changeT0::baseMoved, this, &teachWidget::baseMoved);
        addRow(0,tr("基座"),base);
    }
    const QStringList labels = {"X","Y","Z","EX","EY","EZ"};
    for (int i=0; i<6; ++i) {
        using Mode = ChangeNum::Mode;
        const Mode mode = joints ? Mode::Joint : (i<3 ? Mode::Translation : Mode::Rotation);
        editors[i] = new ChangeNum(this,arm,mode,joints ? i : i%3);
        addRow(joints ? i+1 : i, joints ? tr("关节%1").arg(i+1) : labels[i], editors[i]);
    }
}

void teachWidget::setValue(int index, double value)
{
    editors.at(index)->setNum(value);
}
