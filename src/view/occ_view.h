// Copyright (c) 2018 Shing Liu (eryar@163.com)
#pragma once

#include <AIS_InteractiveContext.hxx>
#include <QWidget>

class QRubberBand;

class OccView : public QWidget
{
    Q_OBJECT
public:
    explicit OccView(QWidget *parent);
    const Handle(AIS_InteractiveContext) & getContext() const
    {
        return context;
    }

signals:
    void selectionChanged();

public slots:
    void pan();
    void fitAll();
    void redraw();
    void reset();
    void zoom();
    void rotate();

protected:
    QPaintEngine *paintEngine() const override
    {
        return nullptr;
    }
    void paintEvent(QPaintEvent *) override;
    void resizeEvent(QResizeEvent *) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;

private:
    enum class Mode
    {
        Rotate,
        Zoom,
        Pan
    };
    Handle(V3d_View) view;
    Handle(AIS_InteractiveContext) context;
    Mode mode = Mode::Rotate;
    Mode dragMode = Mode::Rotate;
    QPoint origin;
    QPoint previous;
    QRubberBand *selection;
};
