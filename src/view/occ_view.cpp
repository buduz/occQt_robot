// Copyright (c) 2018 Shing Liu (eryar@163.com)
#include "occ_view.h"
#include <AIS_ViewCube.hxx>
#include <Aspect_DisplayConnection.hxx>
#include <OpenGl_GraphicDriver.hxx>
#include <Prs3d_DatumAspect.hxx>
#include <QMouseEvent>
#include <QRubberBand>
#include <V3d_View.hxx>

#ifdef WNT
#include <WNT_Window.hxx>
#elif defined(__APPLE__) && !defined(MACOSX_USE_GLX)
#include <Cocoa_Window.hxx>
#else
#include <Xw_Window.hxx>
#endif

namespace
{
Handle(Aspect_Window) nativeWindow(WId id, const Handle(Aspect_DisplayConnection) & display)
{
#ifdef WNT
    Q_UNUSED(display);
    return new WNT_Window(reinterpret_cast<Aspect_Handle>(id));
#elif defined(__APPLE__) && !defined(MACOSX_USE_GLX)
    Q_UNUSED(display);
    return new Cocoa_Window(reinterpret_cast<NSView *>(id));
#else
    return new Xw_Window(display, static_cast<Aspect_Drawable>(id));
#endif
}

Handle(AIS_ViewCube) makeViewCube()
{
    Handle(AIS_ViewCube) cube = new AIS_ViewCube;
    cube->SetBoxColor(Quantity_NOC_WHITE);
    cube->SetTransparency(0.5);
    cube->SetTextColor(Quantity_NOC_BLACK);
    cube->SetFontHeight(18);
    const auto &drawer = cube->Attributes();
    drawer->SetupOwnFaceBoundaryAspect();
    drawer->SetFaceBoundaryDraw(true);
    drawer->FaceBoundaryAspect()->SetColor(Quantity_NOC_LIGHTSKYBLUE);
    drawer->FaceBoundaryAspect()->SetWidth(2.0);
    drawer->SetDatumAspect(new Prs3d_DatumAspect);
    const auto &datum = drawer->DatumAspect();
    const auto styleAxis = [&](Prs3d_DatumParts axis, Quantity_NameOfColor color)
    {
        datum->ShadingAspect(axis)->SetColor(color);
        datum->TextAspect(axis)->SetColor(color);
    };
    styleAxis(Prs3d_DP_XAxis, Quantity_NOC_RED);
    styleAxis(Prs3d_DP_YAxis, Quantity_NOC_GREEN);
    styleAxis(Prs3d_DP_ZAxis, Quantity_NOC_BLUE);
    cube->SetTransformPersistence(new Graphic3d_TransformPers(
        Graphic3d_TMF_TriedronPers, Aspect_TOTP_LEFT_LOWER, Graphic3d_Vec2i(100, 100)));
    return cube;
}
} // namespace

OccView::OccView(QWidget *parent)
    : QWidget(parent), selection(new QRubberBand(QRubberBand::Rectangle, this))
{
    // OCCT owns the native OpenGL surface, so Qt must not paint over it.
    setAttribute(Qt::WA_PaintOnScreen);
    setAttribute(Qt::WA_NoSystemBackground);
    setFocusPolicy(Qt::StrongFocus);
    setMouseTracking(true);
    Handle(Aspect_DisplayConnection) display = new Aspect_DisplayConnection;
    Handle(V3d_Viewer) viewer = new V3d_Viewer(new OpenGl_GraphicDriver(display));
    viewer->SetDefaultLights();
    viewer->SetLightOn();
    view = viewer->CreateView();
    const auto window = nativeWindow(winId(), display);
    view->SetWindow(window);
    if (!window->IsMapped())
        window->Map();
    view->SetBgGradientColors(Quantity_Color(0, 0, 180 / 255., Quantity_TOC_RGB),
                              Quantity_Color(200 / 255., 200 / 255., 200 / 255., Quantity_TOC_RGB),
                              Aspect_GradientFillMethod_Vertical);
    view->MustBeResized();
    context = new AIS_InteractiveContext(viewer);
    context->SetDisplayMode(AIS_Shaded, false);
    context->Display(makeViewCube(), true);
}

void OccView::paintEvent(QPaintEvent *)
{
    redraw();
}

void OccView::resizeEvent(QResizeEvent *)
{
    if (!view.IsNull())
        view->MustBeResized();
}

void OccView::fitAll()
{
    view->FitAll();
    view->ZFitAll();
    redraw();
}

void OccView::redraw()
{
    view->Redraw();
}

void OccView::reset()
{
    view->Reset();
}

void OccView::pan()
{
    mode = Mode::Pan;
}

void OccView::zoom()
{
    mode = Mode::Zoom;
}

void OccView::rotate()
{
    mode = Mode::Rotate;
}

void OccView::mousePressEvent(QMouseEvent *event)
{
    origin = previous = event->pos();
    if (event->button() == Qt::MiddleButton)
    {
        dragMode = event->modifiers().testFlag(Qt::ControlModifier) ? Mode::Pan : mode;
        if (dragMode == Mode::Rotate)
            view->StartRotation(origin.x(), origin.y());
    }
}

void OccView::mouseMoveEvent(QMouseEvent *event)
{
    const QPoint pos = event->pos();
    if (event->buttons().testFlag(Qt::LeftButton))
    {
        selection->setGeometry(QRect(origin, pos).normalized());
        selection->show();
    }
    else if (event->buttons().testFlag(Qt::MiddleButton))
    {
        switch (dragMode)
        {
        case Mode::Rotate:
            view->Rotation(pos.x(), pos.y());
            break;
        case Mode::Zoom:
            view->Zoom(previous.x(), previous.y(), pos.x(), pos.y());
            break;
        case Mode::Pan:
            view->Pan(pos.x() - previous.x(), previous.y() - pos.y());
            break;
        }
        previous = pos;
    }
    else
    {
        context->MoveTo(pos.x(), pos.y(), view, true);
    }
}

void OccView::mouseReleaseEvent(QMouseEvent *event)
{
    const auto pos = event->pos();
    if (event->button() == Qt::MiddleButton && pos == origin)
    {
        view->Pan(width() / 2 - pos.x(), pos.y() - height() / 2);
    }
    if (event->button() != Qt::LeftButton)
        return;
    selection->hide();
    const auto scheme = event->modifiers().testFlag(Qt::ControlModifier)
                            ? AIS_SelectionScheme_XOR
                            : AIS_SelectionScheme_Replace;
    if (pos == origin)
    {
        context->MoveTo(pos.x(), pos.y(), view, false);
        context->SelectDetected(scheme);
    }
    else
    {
        context->SelectRectangle(Graphic3d_Vec2i(origin.x(), origin.y()),
                                 Graphic3d_Vec2i(pos.x(), pos.y()), view, scheme);
    }
    context->UpdateCurrentViewer();
    emit selectionChanged();
}

void OccView::wheelEvent(QWheelEvent *event)
{
#if QT_VERSION >= QT_VERSION_CHECK(5, 14, 0)
    const auto pos = event->position().toPoint();
#else
    const auto pos = event->pos();
#endif
    const int delta = event->angleDelta().y();
    if (delta == 0)
        return;
    const int offset = delta > 0 ? 16 : -16;
    view->Zoom(pos.x(), pos.y(), pos.x() + offset, pos.y() + offset);
}
