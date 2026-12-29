QT += widgets network opengl
TARGET = occQt
TEMPLATE = app
CONFIG += c++11

for(module, $$list(app io modeling network planning robot ui view welding)) {
    dir = $$PWD/src/$$module
    INCLUDEPATH += $$dir
    SOURCES += $$files($$dir/*.cpp)
    HEADERS += $$files($$dir/*.h)
    FORMS += $$files($$dir/*.ui)
}
RESOURCES += occqt.qrc
INCLUDEPATH += $$PWD/eigen-3.4.0 $$PWD/eigen-3.4.0/Eigen
DEFINES += OCCQT_SOURCE_DIR=\\\"$$PWD\\\"

# Override either path on the qmake command line for nonstandard SDK layouts.
isEmpty(CASROOT): CASROOT = $$(CASROOT)
win32 {
    DEFINES += WNT _USE_MATH_DEFINES NOMINMAX
    msvc: QMAKE_CXXFLAGS += /utf-8
    isEmpty(OCCT_INCLUDE_DIR): OCCT_INCLUDE_DIR = $$CASROOT/inc
    isEmpty(OCCT_LIB_DIR): OCCT_LIB_DIR = $$CASROOT/win64/vc14/lib
} else {
    isEmpty(CASROOT): CASROOT = /usr
    isEmpty(OCCT_INCLUDE_DIR): OCCT_INCLUDE_DIR = $$CASROOT/include/opencascade
    isEmpty(OCCT_LIB_DIR): OCCT_LIB_DIR = $$CASROOT/lib
}
!exists($$OCCT_INCLUDE_DIR/Standard.hxx): error("Set CASROOT or OCCT_INCLUDE_DIR to your OCCT SDK")
INCLUDEPATH += $$OCCT_INCLUDE_DIR
LIBS += -L$$OCCT_LIB_DIR \
    -lTKOpenGl -lTKV3d -lTKService -lTKSTEP -lTKXSBase -lTKSTL \
    -lTKOffset -lTKFillet -lTKBool -lTKBO -lTKPrim -lTKTopAlgo \
    -lTKGeomAlgo -lTKBRep -lTKGeomBase -lTKG3d -lTKG2d -lTKMath -lTKernel
