#include <QApplication>
#include <QFile>
#include <QMetaType>
#include <QSurfaceFormat>
#include "main_window.h"
#include "detection_snapshot.h"
#include "qt_meta_types.h"
#include "theme.h"

int main(int argc, char* argv[])
{
#ifdef _WIN32
    // OpenCV MSMF 的硬件变换初始化在部分 UVC/图传设备上会非常慢。
    // 保留显式环境设置，便于需要时恢复 OpenCV 默认行为。
    if (qEnvironmentVariableIsEmpty("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS"))
        qputenv("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0");
#endif
    // Force desktop OpenGL for Pose3DWidget (Qt6 defaults to ANGLE which lacks glBegin/glEnd)
    QApplication::setAttribute(Qt::AA_UseDesktopOpenGL);

    // ── Global OpenGL defaults — MSAA 4× + VSync for the 5070 ─────
    QSurfaceFormat glFmt;
    glFmt.setSamples(4);
    glFmt.setSwapInterval(1);
    glFmt.setSwapBehavior(QSurfaceFormat::DoubleBuffer);
    QSurfaceFormat::setDefaultFormat(glFmt);

    QApplication app(argc, argv);
    app.setApplicationName("AprilTag Visual Pose Detection");
    app.setOrganizationName("BUAA Water Flight Project");

    // Register cross-thread signal/slot argument types
    qRegisterMetaType<DetectionSnapshot>("DetectionSnapshot");
    qRegisterMetaType<DetectionConfig>("DetectionConfig");
    qRegisterMetaType<FilterConfig>("FilterConfig");
    qRegisterMetaType<DetectionStatus>("DetectionStatus");

    // Load theme — dark only (see design-system/MASTER.md)
    QFile styleFile(ThemeManager::activeQssPrefix());
    if (styleFile.open(QFile::ReadOnly | QFile::Text)) {
        app.setStyleSheet(QString::fromUtf8(styleFile.readAll()));
        styleFile.close();
    }

    MainWindow w;

    // Start maximized — fills the work area (title bar + menus retained)
    w.showMaximized();

    return app.exec();
}
