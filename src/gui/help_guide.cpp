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
<tr><td>飞行视图</td><td>全屏<b>实时监控</b>：大 3D 姿态、右下实拍画中画和右侧任务概览。飞行视图<b>不设参数入口</b>（只读监视）：改参数请回调试模式（<kbd>Ctrl+1</kbd> → 左侧栏「参数」）。</td></tr>
</table>

<h2>界面布局（调试视图）</h2>
<table>
<tr><th>区域</th><th>内容</th></tr>
<tr><td>顶部系统栏</td><td>LIVE / IDLE &bull; FPS（检测帧率，<b>不是预览帧率</b>）&bull; CAM（源 &bull; 实际分辨率 &bull; 协商到的采集后端 &bull; 实测采集帧率）&bull; LAT（检测整周期；附 <b>处理 n ms</b> = 单帧计算耗时，不含等帧；显示侧吃紧时附 <b>UI n ms</b> = GUI 刷新耗时。悬停 LAT 可看处理分项）&bull; TX（每秒实际写到串口的协议帧数，未测出前显示 --）&bull; 串口三态（绿=已连 / 黄=重连 / 红=失败原因；未启用时提示检测到的 COM 口）&bull; 开始 / 停止 &bull; 模式切换（显示当前模式）</td></tr>
<tr><td>左侧栏</td><td>参数 / 串口（两页切换）</td></tr>
<tr><td>主区</td><td>当前工具页：参数编辑 / 串口监视</td></tr>
<tr><td>底部小窗条</td><td>实时标注视频 + 3D 姿态（常驻，检测运行时更新）</td></tr>
<tr><td>底部状态栏</td><td>距离 &bull; 置信度 &bull; 标签 &bull; 参数生效提示（仅调试视图显示）</td></tr>
</table>

<h2>无线图传画面卡顿</h2>
<p>30 FPS 检测读数不代表预览也有 30 FPS。程序已修正旧版 40 ms 显示间隔导致的“30 FPS 输入约 15 FPS 预览”；显示帧忙时仍会丢弃旧帧，检测、CSV 和飞控下行照常运行。</p>
<ul>
  <li>先比较 CAM 的<b>采集帧率</b>和顶部<b>检测 FPS</b>。采集低：检查图传信号、采集卡供电/USB 接口和实际分辨率；检测低：悬停 LAT 看哪一段耗时高。</li>
  <li>两者都约 30 FPS 但画面仍不匀：在其他播放器看同一图传是否也卡；若只在本程序卡，再观察 LAT 是否显示较高的 UI 耗时。</li>
  <li>LAT 的“处理”不含无线传输、相机等待和视频解码；不同摄像头需要各自标定，不能仅靠分辨率缩放复用内参。</li>
</ul>

<h2>参数与串口</h2>
<ul>
  <li><b>调试视图「参数」页</b>（唯一的参数入口；飞行视图无参数入口）：日常只显示飞控链路、制导开关、目标距离和最低可靠标签数。
      「控制整定」与「视觉算法维护」默认折叠，防止飞行前误碰研究参数。视觉维护包含融合/质量门、ROI、联合 PnP 和检测性能；检测运行时锁定。
      创新门或联合 PnP 关闭时，其子参数同步禁用；弱/强观测平滑自动保持下限不大于上限。改动须点<b>应用</b>生效：
      控制整定与速度平滑运行中可热更；视觉维护参数停止后修改、下次开始检测时生效。
      按钮：应用 / 恢复默认（恢复默认只填回出厂值，仍须点应用）。</li>
  <li><b>PID · 横滚/俯仰目标角 + 偏航角速度（视觉制导）</b>：把平台相对位置（竖直板）映射为制导指令——
      俯仰 ← (px−D) 保持距离、横滚 ← py 对中；偏航角误差映射成目标角速度，默认停用(Kp=0)。每通道 Kp/Ki/Kd/限幅。
      <b>Kd 吃实测相对平动速度</b>（板系差分→机体，pitch 吃 vx、roll 吃 vy，yaw 无速度源故 Kd 无效），是让环路收敛的阻尼项；
      位置→姿态→横向加速度→位置 是双积分器，纯 P 会等幅振荡。方向反须 <b>Kp 与 Kd 同时翻负号</b>。
      「启用视觉制导」勾选后开始发帧；视觉丢失时指令按回中速率滑回 0，而非冻结。
      横滚/俯仰共用最大倾角（出厂 ±2°，界面最大 ±10°）；偏航只开放 Kp 与角速度限幅，Kp=0 表示停用，Ki/Kd 固定为 0。
      PID 走主「应用」，运行中亦可热更。</li>
  <li><b>固定链路契约</b>：PC 固定发送 <b>V3</b>（<code>0x05</code>，持久会话 <code>session_id</code> + 序号/时间戳/有效时长），串口固定 <b>115200 8N1</b>。V1/V2 仅保留底层兼容测试，不作为现场选项。</li>
  <li><b>飞控授权与油门</b>：PC 帧不含油门或模式。遥控 AUX1（物理第 5 通道）低位为 MANUAL；高位且指令新鲜才是 AUTO；高位但链路/TTL 失效会回到 SBUS。油门在全部状态下始终来自 SBUS。起飞前保持 MANUAL，确认方向、限幅与 <code>GETVIS</code> 状态后再授权；异常时第一动作是切回 MANUAL。</li>
  <li><b>频率契约</b>：视觉通常 20–30 Hz；发送线程 50 Hz 轮询但只发送新帧；v3 TTL 默认 200 ms；飞控 1 kHz 控制环在帧间保持目标，舵机 PWM 50 Hz，另有 500 ms 硬超时。任何 PID 的 dt 都用真实帧间隔。</li>
  <li><b>定点量测帧（MSG_POSE_FEEDBACK / 0x03）</b>：飞控 v5 没有位置估计器或消费方，PC 固定关闭且不在界面显示，避免“可勾选但无效果”。</li>
  <li><b>调试「串口」页</b>的串口面板（跟随检测）：
      实时显示检测链路发出的目标姿态帧（MSG_GUIDANCE_TARGET，TX hex）与收到的数据（RX）；状态行随系统栏变色，
      失败时提示原因并在自动重试时显示重试次数。面板只做跟随显示，连接参数在「参数」页的「串口」组里设置。
</ul>

<h2>串口 / 记录开关</h2>
<table>
<tr><th>位置</th><th>作用</th></tr>
<tr><td>参数 &rarr; 飞控链路</td><td><b>启用飞控下行</b> + <b>端口</b>（USB-RF / 串口设备所在的 COM 口）。刚插上设备点「刷新」；「自动」可能在多串口机器上选错，建议明确选择。开关<b>不记忆</b>，每次启动回到关闭。链路固定 115200 8N1；修改后点「应用」，下次开始检测生效。运行中需立即停止制导时，取消「启用视觉制导」并应用，或切 AUX1 回 MANUAL。</td></tr>
<tr><td>设置 &rarr; CSV 日志</td><td>每帧记录到 <code>output/csv/frames_*.csv</code>（含无标签/外推/回中帧）与 <code>tags_*.csv</code>（每检测到的标签一行，含被拒原因与角点）；旧文件自动清理。<b>下次开始检测生效</b>；默认每次启动开启。</td></tr>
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
