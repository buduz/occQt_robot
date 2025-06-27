#-------------------------------------------------
#
# Project created by QtCreator 2024-1-1
#
#-------------------------------------------------
win32:msvc{
    QMAKE_CXXFLAGS += /source-charset:utf-8 /execution-charset:utf-8
}

QT       += core gui
QT       += opengl
QT       += network
greaterThan(QT_MAJOR_VERSION, 4): QT += widgets

TARGET = occQt
TEMPLATE = app

SOURCES += main.cpp \
    changenum.cpp \
    changet0.cpp \
    configurationreader.cpp \
    modeling.cpp \
    occQt.cpp       \
    occView.cpp \
    pathplanning.cpp \
    ptextract.cpp \
    readmodel.cpp \
    relatedmath.cpp \
    robot.cpp \
    tcpserver.cpp \
    teachwidget.cpp \
    weldinformation.cpp

CONFIG += c++11
CONFIG += console

HEADERS  += \
    changenum.h \
    changet0.h \
    configurationreader.h \
    modeling.h \
    occQt.h \
    occView.h \
    pathplanning.h \
    ptextract.h \
    readmodel.h \
    relatedmath.h \
    robot.h \
    tcpserver.h \
    teachwidget.h \
    weldinformation.h

FORMS    += \
    changenum.ui \
    changet0.ui \
    occQt.ui \
    tcpserver.ui \
    weldinformation.ui

RESOURCES += \
    occqt.qrc \
    robot.qrc

CASROOT = D:\OpenCASCADE-7.7.0-vc14-64\opencascade-7.7.0

win32 {
    DEFINES +=  \
        WNT
    INCLUDEPATH +=  \
        $$CASROOT/inc

    win32-msvc2010 {
        compiler=vc10
    }

    win32-msvc2012 {
        compiler=vc11
    }

    win32-msvc2013 {
        compiler=vc12
    }

    win32-msvc2015 {
        compiler=vc14
    }

    LIBS += -LD:\OpenCASCADE-7.7.0-vc14-64\opencascade-7.7.0\win64\vc14\lib
}

INCLUDEPATH += D:\occQt-master\eigen-3.4.0\Eigen

linux-g++ {
    INCLUDEPATH +=  \
        $$CASROOT/include/opencascade

    LIBS +=         \
        -L$$CASROOT/lib
}


LIBS +=         \
    -lTKernel   \
    -lTKMath    \
    -lTKG3d     \
    -lTKBRep    \
    -lTKGeomBase\
    -lTKGeomAlgo\
    -lTKTopAlgo \
    -lTKPrim    \
    -lTKBO      \
    -lTKBool    \
    -lTKOffset  \
    -lTKService \
    -lTKV3d     \
    -lTKOpenGl  \
    -lTKFillet  \
    -lTKSTEP    \
    -lTKXSBase   \
    -lTKLCAF    \
    -lTKVCAF    \
    -lTKCAF     \
    -lTKService \
    -lTKSTL


