#include "help_guide.h"
#include "theme.h"

#include <QDialog>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QTextBrowser>
#include <QPushButton>
#include <QObject>

static QString helpCSS()
{
    return QString(R"(
body { font-family: "Segoe UI", sans-serif; font-size: 10pt; color: %1; background: %2; }
h1 { font-size: 14pt; color: %3; margin-top: 0; }
h2 { font-size: 11pt; color: %4; margin: 16px 0 4px 0; }
kbd { background: %5; color: %3; padding: 1px 5px; border-radius: 3px; font-family: "Consolas", monospace; font-size: 9pt; }
code { font-family: "Consolas", monospace; font-size: 9pt; color: %6; }
ul { margin: 2px 0 2px 16px; padding: 0; }
li { margin: 2px 0; }
table { border-collapse: collapse; font-size: 9pt; }
td, th { padding: 2px 8px; text-align: left; }
th { color: %4; font-weight: 600; }
)")
    .arg(token::textPrimary().name())
    .arg(token::bgMain().name())
    .arg(token::textPrimary().name())
    .arg(token::textSecondary().name())
    .arg(token::bgInput().name())
    .arg(token::statusOk().name());
}

static const char* kFullHtml = R"(
<h1>AprilTag 视觉制导 · 使用说明</h1>

<h2>首次使用</h2>
<ol>
  <li>连接摄像头或无线图传接收器，点击顶部<b>开始</b>。</li>
  <li>在设备选择器中选择已标定设备。首次使用点<b>新建设备…</b>，选择摄像头并完成标定；也可以导入与该摄像头匹配的标定文件。</li>
  <li>标定时从不同位置和角度拍摄棋盘格。网格变绿后点<b>捕获</b>，或点预览画面后按空格；采集足够图像后点<b>开始标定计算</b>。采集开始后要修改设备或棋盘格参数，请点<b>重新采集</b>。</li>
  <li>选择设备后开始检测。点击<b>停止</b>结束。重新标定前先停止检测。</li>
</ol>
<p>回放录像：选择<b>文件 → 打开视频</b>，再选择视频和对应设备的标定。</p>

<h2>界面与参数</h2>
<p>点击顶部模式按钮切换视图。<b>调试模式</b>提供参数、串口面板和实时小窗；<b>飞行模式</b>显示三维视图、视频画中画及任务概览，顶部保留检测状态、处理 FPS、相机来源和采集帧率、串口状态及 TX。</p>
<p>在<b>调试模式 → 参数</b>中修改设置，完成后点<b>应用</b>。运行中可调整制导参数；摄像头、检测和串口连接设置从下次开始检测时生效。<b>设置 → CSV 日志</b>控制数据记录，文件位于程序旁的 <code>output/csv/</code>。</p>

<h2>连接飞控</h2>
<ol>
  <li>保持遥控器 AUX1 为 <b>MANUAL</b>。在参数页勾选<b>启用飞控下行</b>、选择 COM 口并点<b>应用</b>。</li>
  <li>开始检测，确认顶部串口状态为已连接；按需启用<b>视觉制导</b>并点<b>应用</b>。</li>
  <li>在台架上确认方向、幅度和飞控状态后，再切 AUX1 到 AUTO；异常时切回 MANUAL。</li>
</ol>
<p>飞控下行每次启动默认关闭。链路为 115200 8N1，飞控程序需支持 V3 视觉指令。程序不发送油门或模式指令。</p>

<h2>画面卡顿时</h2>
<table>
<tr><th>读数</th><th>含义</th></tr>
<tr><td>CAM</td><td>实际分辨率、采集后端和采集帧率</td></tr>
<tr><td>FPS</td><td>识别处理帧率，不等于画面刷新率</td></tr>
<tr><td>LAT（调试模式）</td><td>主数值是处理帧间隔，并非端到端延迟；“处理”为单帧计算耗时，悬停可看各阶段耗时</td></tr>
</table>
<p>采集帧率低时检查图传信号、采集卡供电和 USB 接口；采集正常但 FPS 低时检查 LAT；两者正常而画面仍不流畅时，用其他播放器查看同一图传。</p>

<p>标定时焦点在预览区或“捕获”按钮上，按<b>空格键</b>可捕获当前棋盘格画面；在输入框或其他按钮上，空格仍执行该控件的操作。</p>
)";

void showHelpDialog(QWidget* parent)
{
    auto* dlg = new QDialog(parent);
    dlg->setWindowTitle("使用说明");
    dlg->resize(600, 640);
    dlg->setMinimumSize(500, 420);

    auto* root = new QVBoxLayout(dlg);
    root->setContentsMargins(0, 0, 0, 0);
    root->setSpacing(0);

    auto* browser = new QTextBrowser(dlg);
    browser->setOpenExternalLinks(true);
    browser->setStyleSheet(QString("QTextBrowser { border: none; padding: 12px 16px; "
                           "background: %1; color: %2; }")
                           .arg(token::bgMain().name())
                           .arg(token::textPrimary().name()));
    browser->document()->setDefaultStyleSheet(helpCSS());
    browser->setHtml(kFullHtml);
    root->addWidget(browser, 1);

    auto* bottom = new QHBoxLayout;
    bottom->setContentsMargins(16, 8, 16, 12);
    bottom->addStretch();
    auto* closeBtn = new QPushButton("关闭");
    closeBtn->setFixedWidth(80);
    QObject::connect(closeBtn, &QPushButton::clicked, dlg, &QDialog::accept);
    bottom->addWidget(closeBtn);

    root->addLayout(bottom);
    dlg->exec();
    delete dlg;
}
