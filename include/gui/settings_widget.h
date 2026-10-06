#pragma once

#include <QWidget>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QComboBox>
#include <QPushButton>
#include <QLabel>
#include <QCheckBox>
#include <QToolButton>

#include "types.h"

// ─── Filter + PID + detection parameter editor (embeddable page) ───────────
// 参数编辑的唯一入口：调试页 rail「参数」内嵌页（2026-09-20 起飞行 rail 的
// 「参数」弹窗已删，模态 SettingsDialog 随之删除 —— 要改参数回调试模式）。
// Three-level storage:
//   Factory defaults  — config-file values, never modified
//   Working copy      — last "Apply"-ed values, used by the detection engine
//   UI controls        — shown here; Apply → Working; Restore → UI(defaults)
// 参数页单一「应用」按钮：空闲全量生效；运行中滤波/检测编辑框只读，仅 PID 组
// 可改并可热更（MainWindow 收到 applied() 后推送 worker::updateFilterConfig）。
// 未点「应用」的改动在点「开始」时会被 MainWindow 回刷丢弃（显示与使用都回到
// 上次应用值）。恢复默认只把输入框置为出厂值，仍须点「应用」生效。

class SettingsWidget : public QWidget
{
    Q_OBJECT
public:
    SettingsWidget(const FilterConfig& factoryFilter,
                   double  factoryDecimate, int factoryThreads, int factoryEdges,
                   QWidget* parent = nullptr);

    // ── Read-back after Apply ──────────────────────────────────────────
    FilterConfig filterConfig() const { return workFilter_; }
    double  quadDecimate() const { return workDecimate_; }
    int     nThreads()     const { return workThreads_;  }
    int     refineEdges()  const { return workEdges_;    }
    QString serialPort() const;          // "auto" 或 "COMx"
    int     serialBaud() const;
    bool    serialEnabled() const;

    // Resync UI + working copy from outside (e.g. after modal dialog Apply).
    void setValues(const FilterConfig& filter, double decimate,
                   int threads, int edges);
    // 串口连接参数（同属"下次开始检测生效"）：端口可能刚插/刚拔，这里会重新枚举。
    void setSerialConfig(bool enabled, const QString& port, int baud);
    void setDetecting(bool detecting);

signals:
    void applied();                 // Apply button clicked (work copy updated)

private slots:
    void onApply();
    void onRestoreDefaults();
    void onRefreshPorts();          // 重新枚举系统串口

private:
    void buildUi();
    void applyLock();               // lock editors/buttons while detecting
    void rebuildPortList();         // 端口下拉 ← list_serial_ports()，保留当前选择
    void wireToDefaults();          // UI ← factory
    void wireUiFromWork();          // UI ← work
    void wireUiToWork();            // work ← UI
    void pidToUi(const PidConfig& p);    // PID 控件 ← 配置
    void pidFromUi(PidConfig& p);        // PID 控件 → 配置
    void updatePidEnabledState();   // 勾选状态 ↔ PID 参数灰化/提示语
    void updateDependencyState();   // 门控/PnP 子参数与主开关保持一致

    // ── Factory defaults (immutable after construction) ───────────────
    FilterConfig factoryFilter_;
    double  factoryDecimate_;
    int     factoryThreads_;
    int     factoryEdges_;

    // ── Working copy (persisted across dialog open/close) ─────────────
    FilterConfig workFilter_;
    double  workDecimate_;
    int     workThreads_;
    int     workEdges_;

    // ── UI controls ───────────────────────────────────────────────────
    QDoubleSpinBox *alphaMin_ = nullptr, *alphaMax_ = nullptr, *refArea_ = nullptr;
    QDoubleSpinBox *velAlpha_ = nullptr;   // 速度平滑系数（制导 D 项的噪声旋钮）
    QDoubleSpinBox *maxRpe_ = nullptr, *roiMargin_ = nullptr;
    QSpinBox       *resetN_ = nullptr, *warmupN_ = nullptr, *roiFF_ = nullptr;
    QCheckBox      *gateEnable_ = nullptr;   // 跨帧位置创新门开关（第一批 C）
    QDoubleSpinBox *gateSlack_ = nullptr, *gateK_ = nullptr;
    QSpinBox       *reacquireN_ = nullptr;
    QCheckBox      *jointPnpEnable_ = nullptr;   // 联合角点 PnP 开关（第二批）
    QDoubleSpinBox *jointEpsPx_ = nullptr, *rJumpMaxDeg_ = nullptr;
    QDoubleSpinBox *quadDec_ = nullptr;
    QSpinBox       *nThreads_ = nullptr;
    QComboBox      *refineEdges_ = nullptr;

    // ── 串口连接参数（下次开始检测生效）──
    QCheckBox   *serialEnable_  = nullptr;   // 串口总开关的唯一入口（不持久化）
    QComboBox   *serialPort_    = nullptr;   // data = "auto" 或 "COMx"
    QPushButton *refreshPortsBtn_ = nullptr;

    // ── PID（视觉制导，可运行中热更）──
    QCheckBox      *pidEnable_ = nullptr;    QWidget        *pidBody_ = nullptr;   // 参数容器：未勾选时整体灰化
    QLabel         *pidHint_ = nullptr;   // 映射/未启用 说明，随勾选切换
    QDoubleSpinBox *pidStandoff_ = nullptr, *pidFade_ = nullptr, *pidVelLimit_ = nullptr;
    QSpinBox       *pidMinTags_ = nullptr;   // 制导闸门：内点标签数下限
    QDoubleSpinBox *rollKp_=nullptr,*rollKi_=nullptr,*rollKd_=nullptr,*rollLim_=nullptr;
    QDoubleSpinBox *pitchKp_=nullptr,*pitchKi_=nullptr,*pitchKd_=nullptr,*pitchLim_=nullptr;
    QDoubleSpinBox *yawKp_=nullptr,*yawKi_=nullptr,*yawKd_=nullptr,*yawLim_=nullptr;

    // 高级区默认折叠：控制整定与视觉算法维护不占用日常操作界面。
    QToolButton *controlAdvancedBtn_ = nullptr, *visionAdvancedBtn_ = nullptr;
    QWidget *controlAdvancedBody_ = nullptr, *visionAdvancedBody_ = nullptr;

    QPushButton *applyBtn_ = nullptr;
    QPushButton *restoreBtn_ = nullptr;
    QLabel      *warningLabel_ = nullptr;

    bool detecting_ = false;
};
