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
  <li>已有匹配标定时，选择设备并点<b>使用此设备</b>。首次使用可点<b>新建设备…</b>，选择摄像头并标定；也可以点<b>导入已有标定文件…</b>。</li>
  <li>标定时从不同位置和角度拍摄棋盘格。出现绿色“棋盘格已检测”提示后点<b>捕获</b>，或点预览画面后按空格；采集足够图像后点<b>开始标定计算</b>，完成后点<b>使用此标定</b>，程序随即开始检测。采集过程中要修改参数，请先点<b>重新采集</b>。</li>
  <li>点击顶部<b>停止</b>结束检测。重新标定前先停止检测。</li>
</ol>
<p>回放录像：选择<b>文件 → 打开视频</b>，再选择视频和对应设备的标定。</p>

<h2>界面与参数</h2>
<p>点击顶部模式按钮切换视图。<b>调试模式</b>提供参数、串口面板和实时小窗；<b>飞行模式</b>显示三维视图、视频画中画及任务概览，顶部保留检测状态、处理 FPS、相机来源和采集帧率、串口状态及 TX。</p>
<p>在<b>调试模式 → 参数</b>中修改设置，完成后点<b>应用</b>。运行中可调整制导参数和速度平滑；检测算法和串口连接设置在检测期间锁定，从下次开始检测时生效。将鼠标停在参数名称、输入框或顶部指标上，可查看用途、单位和调整影响。</p>
<p>点击<b>应用</b>即保存参数，下次启动恢复；未应用的改动不会保存。飞控下行每次启动默认关闭，需手动启用并应用。</p>
<p>横滚和俯仰限幅分别限制每个轴的目标角，范围 0.5～30°；偏航限幅是目标角速度，范围 1～45°/秒。距离表示板中心沿相机前方方向的距离；置信度不代表识别正确率。LAT 是检测帧间隔，不是拍摄到显示的总延迟。</p>
<p>FPS 包括未识别到标签的图像；标签数是参与融合的数量。“已锁定”表示当前有非外推位姿且面积置信度达到 80%，不等于满足制导条件或飞控已接管。面积不足时，即使有位姿，也可能显示“搜索标签”。</p>

<h2>记录与升级</h2>
<p>CSV 默认开启，可通过<b>设置 → CSV 日志（下次开始生效）</b>关闭。每次检测在程序旁的 <code>output/csv/</code> 生成逐帧和逐标签记录。下次开始检测时会清理超过 30 天的旧 CSV，长期记录请及时复制。CSV 不保存原始视频，也不确认飞控实际执行结果。</p>
<p>统计真实有效位姿帧时，在逐帧 CSV 中筛选 <code>pose_ok=1</code> 且 <code>predicted=0</code>；再加 <code>guidance_tag_ok=1</code> 可统计通过标签数、重捕与源时间检查的真实位姿帧。完整复盘还需保存视频、参数和飞控日志。</p>
<p>升级便携版前先关闭程序。将新版解压到新目录，复制旧版的 <code>calibration/</code>，并备份需要保留的日志；同一 Windows 用户下已应用的参数会保留。</p>

<h2>连接飞控</h2>
<ol>
  <li>接收端先按配套协议实现解析、有效性和超时检查，并保持手动控制。在参数页勾选<b>启用飞控下行</b>、选择 COM 口并点<b>应用</b>。</li>
  <li>开始检测，确认顶部串口状态为已连接；按需启用<b>视觉制导</b>并点<b>应用</b>。</li>
  <li>在台架上确认方向、幅度和飞控状态后，再通过接收端配置的方式授权视觉控制；异常时恢复手动控制。</li>
</ol>
<p><b>启用飞控下行</b>负责连接串口并随新图像发送完整视觉报文。无标签或关闭视觉制导时仍发送测量/失效状态；没有新图像时不重复发送。<b>启用视觉制导</b>仅决定报文中的目标是否可用：首次获得满足制导条件的位姿后介入，短时丢失可预测，之后按设置速率回中。</p>
<p>每个报文包含<b>位置、实际姿态四元数、速度估计、制导目标、时间及质量状态</b>。实际测量与控制目标用途不同，各自有有效位；预测不作为真实测量。位置以相机光心为原点，默认相机前视正立，尚未补偿到质心。时间不是曝光时间，不包含未知图传延迟。</p>
<p>串口固定 115200 8N1，仅使用一种 80 字节视觉数据报文。面积、拒绝原因和详细跟踪状态保存在 CSV。飞控下行每次启动默认关闭；程序不发送油门或模式指令。</p>
<p>“串口已连接”和 TX 只反映电脑端打开串口及成功写入，不能确认飞控接收或 AUTO 状态。关闭视觉制导后点<b>应用</b>，程序会撤销待发目标并发送“指令不可用”通知；实际控制权以飞控状态为准。</p>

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
