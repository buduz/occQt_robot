/*
由于在Qt IDE中添加注释会报不知名的错误，故在此进行代码解释
*/

#include <OpenGl_GraphicDriver.hxx>

#include "occView.h"

#include <QMenu>
#include <QMouseEvent> //橡皮筋类
#include <QRubberBand>
#include <QStyleFactory>

#include <V3d_View.hxx> //OpenCASCADE中的3D视图类

#include <Aspect_Handle.hxx> //OpenCASCADE中的窗口句柄类
#include <Aspect_DisplayConnection.hxx> //OpenCASCADE中的显示连接类

#include <AIS_ViewCube.hxx>
#include <Prs3d_DatumAspect.hxx>

#include <AIS_TextLabel.hxx>
#include <Resource_Unicode.hxx>


#ifdef WNT
    #include <WNT_Window.hxx>
#elif defined(__APPLE__) && !defined(MACOSX_USE_GLX)
    #include <Cocoa_Window.hxx>
#else
    #undef Bool
    #undef CursorShape
    #undef None
    #undef KeyPress
    #undef KeyRelease
    #undef FocusIn
    #undef FocusOut
    #undef FontChange
    #undef Expose
    #include <Xw_Window.hxx>
#endif


static Handle(Graphic3d_GraphicDriver)& GetGraphicDriver()
{
  static Handle(Graphic3d_GraphicDriver) aGraphicDriver;
  return aGraphicDriver; //获取图像驱动句柄
}

OccView::OccView(QWidget* parent )
    : QWidget(parent),
    myXmin(0),
    myYmin(0),
    myXmax(0),
    myYmax(0),
    myCurrentMode(CurAction3d_DynamicRotation),
    myDegenerateModeIsOn(Standard_True),
    myRectBand(NULL)
{
    // No Background
    setBackgroundRole( QPalette::NoRole );

    // set focus policy to threat QContextMenuEvent from keyboard
    setFocusPolicy(Qt::StrongFocus);
    setAttribute(Qt::WA_PaintOnScreen);
    setAttribute(Qt::WA_NoSystemBackground);

    resize(800,600);

    // Enable the mouse tracking, by default the mouse tracking is disabled.
    setMouseTracking( true );

    init();
}

void OccView::init()
{
    // 创建Aspect_DisplayConnection对象，用于处理与显示系统的连接。
    Handle(Aspect_DisplayConnection) aDisplayConnection =
            new Aspect_DisplayConnection();

    // 检查图形驱动是否已存在，如果不存在则创建一个新的OpenGl_GraphicDriver对象，并将其与Aspect_DisplayConnection关联。
    if (GetGraphicDriver().IsNull())
    {
        GetGraphicDriver() = new OpenGl_GraphicDriver(aDisplayConnection);
    }

    // 获取窗口的句柄. This returns something suitable for all platforms.
    WId window_handle = (WId) winId();

    // 根据平台选择性的创建相应类型的窗口对象
    #ifdef WNT
        Handle(WNT_Window) wind = new WNT_Window((Aspect_Handle) window_handle);
    #elif defined(__APPLE__) && !defined(MACOSX_USE_GLX)
        Handle(Cocoa_Window) wind = new Cocoa_Window((NSView *) window_handle);
    #else
        Handle(Xw_Window) wind = new Xw_Window(aDisplayConnection, (Window) window_handle);
    #endif

    // 创建 V3dViewer and V3d_View对象，设置视图窗口，并检查窗口是否以及映射
    //myViewer = new V3d_Viewer(GetGraphicDriver(), Standard_ExtString("viewer3d")); 这一行会报错，应该改成下一行
    myViewer = new V3d_Viewer(GetGraphicDriver());


    myView = myViewer->CreateView();

    myView->SetWindow(wind);
    if (!wind->IsMapped()) wind->Map();

    // 创建AIS_InteractiveContext对象，用于处理交互式上下文。
    myContext = new AIS_InteractiveContext(myViewer);

    // 设置默认光源，打开光照
    myViewer->SetDefaultLights();
    myViewer->SetLightOn();
    // 设置视图背景颜色为黑色，调整视图大小
    //myView->SetBackgroundColor(Quantity_NOC_BLACK);

    // 背景设置为渐变色
    Standard_Real R1 = 0;
    Standard_Real G1 = 0;
    Standard_Real B1 = 180 / 255.;
    Quantity_Color aColor1(R1, G1, B1, Quantity_TOC_RGB);

    Standard_Real R2 = 200 / 255.;
    Standard_Real G2 = 200 / 255.;
    Standard_Real B2 = 200 / 255.;
    Quantity_Color aColor2(R2, G2, B2, Quantity_TOC_RGB);

    Aspect_GradientFillMethod aMethod = Aspect_GradientFillMethod(2);
    myView->SetBgGradientColors(aColor1, aColor2, aMethod, 1);
    myView->Redraw();



    myView->MustBeResized();//窗口大小发生变化时，视图会被要求重新调整大小以适应新的窗口尺寸
   //myView->TriedronDisplay(Aspect_TOTP_LEFT_LOWER, Quantity_NOC_GOLD, 0.08, V3d_ZBUFFER);//显示一个三位坐标轴（左下角，金色，相对视图尺寸的比例，渲染方式）
    //设置视方体
    Handle(AIS_ViewCube) H_AisViewCube = new AIS_ViewCube();
    //下面是自定义每个面的文本
    /*H_AisViewCube->SetBoxSideLabel(V3d_Xpos, "Right");
        H_AisViewCube->SetBoxSideLabel(V3d_Ypos, "Back");
        H_AisViewCube->SetBoxSideLabel(V3d_Zpos, "Top");
        H_AisViewCube->SetBoxSideLabel(V3d_Xneg, "Left");
        H_AisViewCube->SetBoxSideLabel(V3d_Yneg, "Front");
        H_AisViewCube->SetBoxSideLabel(V3d_Zneg, "Bottoom");*/

    H_AisViewCube->SetBoxColor(Quantity_NOC_WHITE); //设置视方体为白色
    H_AisViewCube->SetTransparency(0.5);   //设置透明度
    //设置视方体每个面的字体为黑色
    H_AisViewCube->SetTextColor(Quantity_Color(Quantity_NOC_BLACK));
    H_AisViewCube->SetFontHeight(18); //设置视方体每个面字体的高度

    //设置视方体每个面的边界线
    //首先创建一个Prs3d_Drawer 对象，一切属性的修改在myDraw 下进行
    const Handle(Prs3d_Drawer)& myDrawer = H_AisViewCube->Attributes();
    myDrawer->SetupOwnFaceBoundaryAspect(); //设置的预前工作（十分重要）
    myDrawer->SetFaceBoundaryDraw(true);
    //设置边界线的颜色为蓝色
    myDrawer->FaceBoundaryAspect()->SetColor(Quantity_NameOfColor::Quantity_NOC_LIGHTSKYBLUE);
    myDrawer->FaceBoundaryAspect()->SetWidth(2.0);//设置边界线的宽度
    //H_AisViewCube->SetMaterial(Graphic3d_MaterialAspect(Graphic3d_NOM_DEFAULT));//设置材质

    //设置视方体基准线
    myDrawer->SetDatumAspect(new Prs3d_DatumAspect()); //设置的预前工作（十分重要）
    const Handle_Prs3d_DatumAspect& datumAspect = H_AisViewCube->Attributes()->DatumAspect();
    //设置轴颜色
    datumAspect->ShadingAspect(Prs3d_DP_XAxis)->SetColor(Quantity_NOC_RED);
    datumAspect->ShadingAspect(Prs3d_DP_YAxis)->SetColor(Quantity_NOC_GREEN);
    datumAspect->ShadingAspect(Prs3d_DP_ZAxis)->SetColor(Quantity_NOC_BLUE);
    //设置X,Y,Z文本颜色
    datumAspect->TextAspect(Prs3d_DP_XAxis)->SetColor(Quantity_NOC_RED);
    datumAspect->TextAspect(Prs3d_DP_YAxis)->SetColor(Quantity_NOC_GREEN);
    datumAspect->TextAspect(Prs3d_DP_ZAxis)->SetColor(Quantity_NOC_BLUE);

    H_AisViewCube->SetTransformPersistence(
                new Graphic3d_TransformPers(
                    Graphic3d_TMF_TriedronPers,
                    Aspect_TOTP_LEFT_LOWER/*设置在左下角*/,
                    Graphic3d_Vec2i(100, 100)));
    myContext->Display(H_AisViewCube, Standard_True);


    //设置对象的显示模式（显示模式为实体）
    //myContext->SetDisplayMode(AIS_WireFrame,true);  //显示模式为网状体
    myContext->SetDisplayMode(AIS_Shaded, Standard_True);
}


//允许外部代码获取 OccView 中的 AIS_InteractiveContext 对象，以便在应用程序的其他部分中可以与场景进行交互。通过返回常量引用，函数表明它不会修改 myContext，而只是提供对其内容的只读访问。
const Handle(AIS_InteractiveContext)& OccView::getContext() const
{
    return myContext;
}

/*!
Get paint engine for the OpenGL viewer. [ virtual public ]
*/
//OccView 小部件不使用 Qt 的默认绘图引擎。这可能是因为在使用 OpenGL 进行绘图的情况下，直接与 OpenGL 交互更为有效，而不需要使用 Qt 的绘图引擎。
QPaintEngine* OccView::paintEngine() const
{
    return 0;
}

// 覆盖了 Qt 的虚函数 paintEvent。这个函数在小部件需要重绘时被调用。
void OccView::paintEvent( QPaintEvent* /*theEvent*/ )
{
    // myView表示OPENCASCADE中的三维视图
    myView->Redraw(); //三维视图进行重新绘制。这通常是为了在视图中显示更新后的图形内容。
}

// 覆盖了 Qt 的虚函数 resizeEvent。这个函数在小部件的大小调整时被调用。
void OccView::resizeEvent( QResizeEvent* /*theEvent*/ )
{
    if( !myView.IsNull() )
    {
        myView->MustBeResized(); //要求三维视图进行必要的调整，以适应新的窗口大小
    }
}

//调整三维视图以适应所有显示的对象，并在调整后重新绘制
void OccView::fitAll( void )
{
    myView->FitAll();  //调整视图以适应所有显示的对象，使它们都可见
    myView->ZFitAll(); //调整视图的深度范围以确保所有对象都在深度范围内
    myView->Redraw();  //重新绘制视图，以反映上述调整
}

void OccView::Redraw( void )
{
    myView->Redraw();
}

//重置三维视图的状态，将其恢复至初始状态
void OccView::reset( void )
{
    myView->Reset(); //重置视图的状态
}

//平移
void OccView::pan( void )
{
    //更改当前操作模式为动态平移
    myCurrentMode = CurAction3d_DynamicPanning;
}

//缩放
void OccView::zoom( void )
{
    //更改当前操作模式为动态缩放
    myCurrentMode = CurAction3d_DynamicZooming;
}

//旋转
void OccView::rotate( void )
{
    //更改当前操作为动态旋转
    myCurrentMode = CurAction3d_DynamicRotation;
}

//鼠标按下事件回调函数
void OccView::mousePressEvent( QMouseEvent* theEvent )
{
    if (theEvent->button() == Qt::LeftButton) //左键操作
    {
        onLButtonDown((theEvent->buttons() | theEvent->modifiers()), theEvent->pos());
    }
    else if (theEvent->button() == Qt::MidButton) //中键操作
    {
        onMButtonDown((theEvent->buttons() | theEvent->modifiers()), theEvent->pos());
    }
    else if (theEvent->button() == Qt::RightButton) //右键操作
    {
        onRButtonDown((theEvent->buttons() | theEvent->modifiers()), theEvent->pos());
    }
}

//鼠标释放事件回调函数
void OccView::mouseReleaseEvent( QMouseEvent* theEvent )
{
    if (theEvent->button() == Qt::LeftButton) //左键释放
    {
        onLButtonUp(theEvent->buttons() | theEvent->modifiers(), theEvent->pos());
    }
    else if (theEvent->button() == Qt::MidButton) //中键释放
    {
        onMButtonUp(theEvent->buttons() | theEvent->modifiers(), theEvent->pos());
    }
    else if (theEvent->button() == Qt::RightButton) //右键释放
    {
        onRButtonUp(theEvent->buttons() | theEvent->modifiers(), theEvent->pos());
    }
}

//鼠标移动回调函数
void OccView::mouseMoveEvent( QMouseEvent * theEvent )
{
    onMouseMove(theEvent->buttons(), theEvent->pos());
}

//鼠标滚轮回调函数
void OccView::wheelEvent( QWheelEvent * theEvent )
{
    onMouseWheel(theEvent->buttons(), theEvent->delta(), theEvent->pos());
}


//处理左键按下事件
void OccView::onLButtonDown( const int /*theFlags*/, const QPoint thePoint )
{
    // 在min中保存当前的鼠标坐标.
    myXmin = thePoint.x();
    myYmin = thePoint.y();
    myXmax = thePoint.x();
    myYmax = thePoint.y();
//    // 获取当前选中的对象
//    AIS_InteractiveObject selectedObj = myContext->Current();

//    // 检查选中的对象是否有效
//    if (!selectedObj.IsNull())
//    {
//        // 将选中的对象颜色修改为黑色
//        selectedObj->SetColor(Quantity_Color(0.0, 0.0, 0.0, Quantity_TOC_RGB));
//        // 更新视图
//        myView->Redraw();
//    }

}

//处理中键按下事件
void OccView::onMButtonDown( const int theFlags, const QPoint thePoint )
{
    // Save the current mouse coordinate in min.
    myXmin = thePoint.x();
    myYmin = thePoint.y();
    myXmax = thePoint.x();
    myYmax = thePoint.y();

    if(theFlags & Qt::ControlModifier)
    {
        pan();
    }
    else
    {
        rotate();
    }
    if (myCurrentMode == CurAction3d_DynamicRotation) //当前模式为动态旋转
    {
        myView->StartRotation(thePoint.x(), thePoint.y()); //启动动态旋转
    }
}

//处理右键按下事件
void OccView::onRButtonDown( const int /*theFlags*/, const QPoint /*thePoint*/ )
{

}

//处理鼠标滚轮滚动事件（根据鼠标滚轮的滚动方向，调整缩放中心点的坐标，并对场景进行缩放操作）
void OccView::onMouseWheel( const int /*theFlags*/, const int theDelta, const QPoint thePoint )
{
    //使用Standard_Integer是为了确保 OpenCASCADE 在不同的计算机体系结构和操作系统上都能够以一致的方式表示整数
    Standard_Integer aFactor = 16; //缩放因子

    Standard_Integer aX = thePoint.x();
    Standard_Integer aY = thePoint.y();

    if (theDelta > 0)
    {
        aX += aFactor;
        aY += aFactor;
    }
    else
    {
        aX -= aFactor;
        aY -= aFactor;
    }
    //以 (thePoint.x(), thePoint.y()) 为中心进行缩放，并根据 aX 和 aY 的值来调整缩放的中心点坐标
    myView->Zoom(thePoint.x(), thePoint.y(), aX, aY);
}

//占位符函数，用于在弹出菜单中添加项
void OccView::addItemInPopup( QMenu* /*theMenu*/ )
{
}

//用于处理在指定坐标 (x, y) 处触发的弹出菜单
void OccView::popup( const int /*x*/, const int /*y*/ )
{
}

//处理鼠标左键释放事件
void OccView::onLButtonUp( const int theFlags, const QPoint thePoint )
{
    // 如果 myRectBand 存在（非空），则隐藏橡皮筋（QRubberBand 对象）。
    if (myRectBand)
    {
        myRectBand->hide();
    }

    // 如果鼠标释放的位置与按下时的位置相同，且同时按下了 Ctrl 键，那么触发多重选择（multi selection）
    if (thePoint.x() == myXmin && thePoint.y() == myYmin)
    {
    //如果按下了 Ctrl 键，处理多选事件
        if (theFlags & Qt::ControlModifier)
        {
            multiInputEvent(thePoint.x(), thePoint.y());
        }
        else
        {
            inputEvent(thePoint.x(), thePoint.y());
        }
    }

}

//处理鼠标中键释放事件
void OccView::onMButtonUp( const int /*theFlags*/, const QPoint thePoint )
{
    //鼠标释放的位置是否与按下时的位置相同
    if (thePoint.x() == myXmin && thePoint.y() == myYmin)
    {
        panByMiddleButton(thePoint);
    }
}

//处理鼠标右键释放事件
void OccView::onRButtonUp( const int /*theFlags*/, const QPoint thePoint )
{
    popup(thePoint.x(), thePoint.y()); //显示弹出菜单
}

//处理鼠标移动事件
void OccView::onMouseMove( const int theFlags, const QPoint thePoint )
{
    // 如果鼠标左键被按下，则绘制橡皮筋
    if (theFlags & Qt::LeftButton)
    {
        drawRubberBand(myXmin, myYmin, thePoint.x(), thePoint.y());

        dragEvent(thePoint.x(), thePoint.y());
    }

    // 如果按下了 Ctrl 键，执行多重选择的移动事件
    if (theFlags & Qt::ControlModifier)
    {
        multiMoveEvent(thePoint.x(), thePoint.y());
    }
    else
    {
        moveEvent(thePoint.x(), thePoint.y());
    }

    // 如果鼠标中键被按下
    if (theFlags & Qt::MidButton)
    {
        //根据当前的操作模式，实行相应的操作
        switch (myCurrentMode)
        {
        //旋转
        case CurAction3d_DynamicRotation:
            myView->Rotation(thePoint.x(), thePoint.y());
            break;
        //动态缩放
        case CurAction3d_DynamicZooming:
            myView->Zoom(myXmin, myYmin, thePoint.x(), thePoint.y());
            break;
        //动态平移
        case CurAction3d_DynamicPanning:
            myView->Pan(thePoint.x() - myXmax, myYmax - thePoint.y());
            myXmax = thePoint.x();
            myYmax = thePoint.y();
            break;

         default:
            break;
        }
    }

}

//处理拖拽事件
void OccView::dragEvent( const int x, const int y )
{
    //在指定的矩形区域内进行选择操作，并返回选择操作的状态
    //myContext->Select(myXmin, myYmin, x, y, myView, Standard_True);
    myContext->SelectRectangle(Graphic3d_Vec2i(myXmin,myYmin),Graphic3d_Vec2i(x,y),myView,AIS_SelectionScheme_Replace);
    emit selectionChanged();
}

//处理鼠标拖动事件
void OccView::multiDragEvent( const int x, const int y )
{
    //使用交互上下文中的 ShiftSelect 方法进行多选（框选）操作
    //myContext->ShiftSelect(myXmin, myYmin, x, y, myView, Standard_True);
    myContext->SelectRectangle(Graphic3d_Vec2i(myXmin,myYmin),Graphic3d_Vec2i(x,y),myView,AIS_SelectionScheme_XOR);
    emit selectionChanged();

}

//处理单个对象选择的事件
void OccView::inputEvent( const int x, const int y )
{
    Q_UNUSED(x);
    Q_UNUSED(y);

    //清除之前的选择，执行全新的选择操作
    myContext->Select(Standard_True);

    emit selectionChanged();
}

//处理多个对象选择的事件
void OccView::multiInputEvent( const int x, const int y )
{
    Q_UNUSED(x);
    Q_UNUSED(y);
    //在现有选择集的基础上进行多选，即向已选择的对象集合中添加或移除对象
    myContext->ShiftSelect(Standard_True);

    emit selectionChanged();
}

void OccView::moveEvent( const int x, const int y )
{
    myContext->MoveTo(x, y, myView, Standard_True);
}

void OccView::multiMoveEvent( const int x, const int y )
{
    myContext->MoveTo(x, y, myView, Standard_True);
}

//在视图中绘制一个橡皮筋
void OccView::drawRubberBand( const int minX, const int minY, const int maxX, const int maxY )
{
    QRect aRect;

    // Set the rectangle correctly.
    (minX < maxX) ? (aRect.setX(minX)) : (aRect.setX(maxX));
    (minY < maxY) ? (aRect.setY(minY)) : (aRect.setY(maxY));

    aRect.setWidth(abs(maxX - minX));
    aRect.setHeight(abs(maxY - minY));

    if (!myRectBand)
    {
        myRectBand = new QRubberBand(QRubberBand::Rectangle, this);

        // setStyle is important, set to windows style will just draw
        // rectangle frame, otherwise will draw a solid rectangle.
        myRectBand->setStyle(QStyleFactory::create("windows"));
    }

    myRectBand->setGeometry(aRect);
    myRectBand->show();
}

void OccView::panByMiddleButton( const QPoint& thePoint )
{
    Standard_Integer aCenterX = 0;
    Standard_Integer aCenterY = 0;

    QSize aSize = size();
    //计算视图中心坐标
    aCenterX = aSize.width() / 2;
    aCenterY = aSize.height() / 2;
    //实现平移操作，其中平移的距离是当前鼠标位置与视图中心的偏移
    myView->Pan(aCenterX - thePoint.x(), thePoint.y() - aCenterY);
}


