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
body { font-family: "Segoe UI", sans-serif; font-size: 10pt;
       color: %1; background: %2; }
h1 { font-size: 14pt; color: %3; margin-top: 0; }
h2 { font-size: 11pt; color: %4; margin: 16px 0 4px 0; }
kbd { background: %5; color: %3; padding: 1px 5px; border-radius: 3px;
      font-family: "Consolas", monospace; font-size: 9pt; }
code { font-family: "Consolas", monospace; font-size: 9pt; color: %6; }
.param { color: %7; font-weight: 600; }
ul { margin: 2px 0 2px 16px; padding: 0; }
li { margin: 2px 0; }
table { border-collapse: collapse; font-size: 9pt; }
td, th { padding: 2px 8px; text-align: left; }
th { color: %4; font-weight: 600; }
a { color: %8; }
)")
    .arg(token::textPrimary().name())       // %1  body color
    .arg(token::bgMain().name())            // %2  background
    .arg(token::textPrimary().name())       // %3  h1, kbd color
    .arg(token::textSecondary().name())     // %4  h2, th color
    .arg(token::bgInput().name())           // %5  kbd background
    .arg(token::statusOk().name())          // %6  code
    .arg(token::statusWarn().name())        // %7  .param
    .arg(token::accentBlue().name());       // %8  links
}

static const char* kFullHtml = R"(
<h1>AprilTag 视觉位姿检测 v2.0</h1>
<p>北航水面飞行器项目 &mdash; 双喷口 VTOL 自主着陆引导。</p>

<h2>快速开始</h2>
<ol>
  <li>菜单 <b>文件 &rarr; 打开摄像头</b>：在<b>设备选择器</b>里选一台已登记设备（名字/索引/分辨率/标定文件），或「新建设备…」给在线摄像头起名并棋盘标定、「导入已有标定文件…」绑定旧标定。</li>
  <li>或 <b>文件 &rarr; 打开视频</b>：先选视频文件，再选要用的设备标定回放。</li>
  <li>点顶部系统栏 <b>开始</b>（或 <kbd>Ctrl+R</kbd>）开始检测；<b>停止</b>（<kbd>Ctrl+.</kbd>）结束。
      检测开始/停止不切换页面——实拍与 3D 小窗常驻底部。</li>
  <li><b>标定</b>只在上面这条链里做（调试页没有常驻标定页）：<b>设备选择器</b>里点「新建设备…」给摄像头起名并立即棋盘标定，
      或对某台设备点「重新标定…」。弹窗里把棋盘格对准摄像头，网格变绿时点「捕获」或按 <kbd>空格</kbd>，
      采集够张数后点「开始标定计算」，结果写入 <code>calibration/&lt;设备key&gt;.yml</code>。
      <b>重新标定前请先按「停止」</b>：检测正在占用摄像头时标定预览打不开。</li>
</ol>

<h2>飞行 / 调试 两种视图</h2>
<p>顶部系统栏的<b>模式按钮</b>（或 <kbd>Ctrl+1</kbd>；命令行加 <code>--flight</code> 可启动即进入飞行视图）在两种视图间切换。按钮文字显示<b>当前所处模式</b>：现在在飞行就显示「飞行模式」，在调试就显示「调试模式」，点击切到另一种：</p>
<table>
<tr><th>视图</th><th>内容</th></tr>
<tr><td>调试视图</td><td>左侧栏：<b>参数 / 串口</b>（两个内嵌页）。主区显示所选工具页，底部常驻<b>实拍 + 3D</b> 双小窗。适合调参与回放（标定走「开始 / 打开摄像头」的设备选择器，见上）。</td></tr>
<tr><td>飞行视图</td><td>左侧栏：<b>实时监控</b>（大 3D 姿态 + 右下实拍画中画）/ <b>数据显示</b>（左：状态徽标 + 主通道卡片，由 config/flight_channels.txt 决定；右：串口收发）。飞行视图<b>不设参数入口</b>（只读监视）：改参数请回调试模式（<kbd>Ctrl+1</kbd> → 左侧栏「参数」）。</td></tr>
</table>

<h2>界面布局（调试视图）</h2>
<table>
<tr><th>区域</th><th>内容</th></tr>
<tr><td>顶部系统栏</td><td>LIVE / IDLE &bull; FPS（检测帧率）&bull; CAM（源 &bull; 实际分辨率 &bull; 协商到的采集后端 &bull; 实测采集帧率）&bull; LAT（检测整周期；附 <b>处理 n ms</b> = 单帧计算耗时（不含等帧），显示侧吃紧时再附 <b>UI n ms</b> = GUI 线程每帧刷新耗时。与 CAM 的采集帧率对照：处理 + 唤醒间隔超过相机周期就会掉一半帧） &bull; TX（实测下行帧率：每秒真写到串口线上的协议帧数；两帧都开时约 2× 视觉帧率，未测出前显示 --）&bull; 串口三态（绿=已连 / 黄=重连 / 红=失败原因；未启用时附「检测到 COMx」提示，起飞前可据此发现漏开串口启用）&bull; 开始 / 停止 &bull; 模式切换（显示当前模式）</td></tr>
<tr><td>左侧栏</td><td>参数 / 串口（两页切换）</td></tr>
<tr><td>主区</td><td>当前工具页：参数编辑 / 串口监视</td></tr>
<tr><td>底部小窗条</td><td>实时标注视频 + 3D 姿态（常驻，检测运行时更新）</td></tr>
<tr><td>底部状态栏</td><td>距离 &bull; 置信度 &bull; 标签 &bull; 参数生效提示（仅调试视图显示）</td></tr>
</table>

<h2>参数与串口</h2>
<ul>
  <li><b>调试视图「参数」页</b>（唯一的参数入口；飞行视图无参数入口，改参数请先切回调试模式）：滤波参数（alpha_min/alpha_max/ref_area/reset_n/warmup_n/max_rpe/roi_margin/roi_ff_interval）＋
      检测参数（quad_decimate/nthreads/refine_edges）。改动须点<b>应用</b>生效：
      PID 与 <b>vel_alpha</b> 运行中即可热更；其余滤波/检测参数运行中只读，停止后修改、开始检测时生效。
      按钮：应用 / 恢复默认（恢复默认只填回出厂值，仍须点应用）。</li>
  <li><b>PID · 目标姿态角（视觉制导）</b>：把平台相对位置（竖直板）映射为目标姿态角下行给飞控——
      俯仰 ← (px−D) 保持距离、横滚 ← py 对中、偏航默认停用(Kp=0)。每通道 Kp/Ki/Kd/限幅。
      <b>Kd 吃实测相对速度</b>（pitch 吃 vx、roll 吃 vy，yaw 无速度源故 Kd 无效），是让环路收敛的阻尼项；
      位置→姿态→横向加速度→位置 是双积分器，纯 P 会等幅振荡。方向反须 <b>Kp 与 Kd 同时翻负号</b>。
      「启用 PID 下行」勾选后开始发帧；视觉丢失时目标角按回中速率滑回 0，而非冻结。
      PID 走主「应用」，运行中亦可热更。</li>
  <li><b>定点量测下行（MSG_POSE_FEEDBACK）</b>：与 PID <b>相互独立</b>的另一个开关。勾选后 PC 当<b>传感器</b>——
      把板心在机体坐标系的位置与真航向当<b>量测</b>下发，由飞控自己的估计器消费（补 IMU/GPS 的长期漂移），
      而不是让 PC 当控制器。外推帧照发但 valid=0；视觉丢失时以最后一帧可信数值重发、时间戳<b>不刷新</b>，
      飞控据此区分「链路活着但视觉瞎了」与「链路断了」。两个开关各自管自己的帧，可同时开。
      与 PID 一起走主「应用」，运行中可热更。</li>
  <li><b>调试「串口」页</b>与<b>飞行「数据显示」右侧</b>串口面板（跟随检测）：
      实时显示检测链路发出的目标姿态帧（MSG_GUIDANCE_TARGET，TX hex）与收到的数据（RX）；状态行随系统栏变色，
      失败时提示原因并在自动重试时显示重试次数。面板只做跟随显示，连接参数在「参数」页的「串口」组里设置。
</ul>

<h2>串口 / 记录开关</h2>
<table>
<tr><th>位置</th><th>作用</th></tr>
<tr><td>参数 &rarr; 串口</td><td><b>串口总开关就在这一处</b>（菜单里原先那个「串口发送」快捷项已取消）：<b>启用串口</b>勾选 + <b>端口</b>（USB-RF / 串口设备所在的 COM 口）+ <b>波特率</b>。刚插上设备点「刷新」重新枚举；「自动」＝按编号取第一个能打开的口，多串口机器上可能挑错，建议明确选中自己的设备。<b>不记忆</b>：每次启动都回到关闭（地面安全默认）。改完点「应用」，<b>下次开始检测生效</b>（运行中该组锁定）—— 运行中要立刻停发帧，请用「启用 PID 下行」/「定点量测下行」（即时热更）。两端波特率必须一致，模块自己的串口速率也要设成同一个值。</td></tr>
<tr><td>设置 &rarr; CSV 日志</td><td>每帧位姿记录到 <code>output/csv/pose_log_*.csv</code>，旧文件自动清理。<b>下次开始检测生效</b>；默认每次启动开启。</td></tr>
</table>

<h2>快捷键</h2>
<table>
<tr><th>按键</th><th>作用</th></tr>
<tr><td>Ctrl+R</td><td>开始检测</td></tr>
<tr><td>Ctrl+.</td><td>停止检测</td></tr>
<tr><td>Ctrl+1</td><td>飞行 / 调试视图切换</td></tr>
<tr><td>空格</td><td>标定弹窗内：捕获当前棋盘格图像（仅在标定对话框打开时生效）。参数框里按回车提交后焦点会自动交出，空格不会再被输入框吃掉。</td></tr>
</table>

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
    auto* closeBtn = new QPushButton("OK");
    closeBtn->setFixedWidth(80);
    QObject::connect(closeBtn, &QPushButton::clicked, dlg, &QDialog::accept);
    bottom->addWidget(closeBtn);

    root->addLayout(bottom);
    dlg->exec();
    delete dlg;
}
