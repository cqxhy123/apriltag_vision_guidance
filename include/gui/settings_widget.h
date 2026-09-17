#pragma once

#include <QWidget>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QComboBox>
#include <QPushButton>
#include <QLabel>
#include <QCheckBox>

#include "types.h"

// ─── Filter + PID + detection parameter editor (embeddable page) ───────────
// Body extracted from the old SettingsDialog so the same editor can run both
// as an in-page widget (调试页「参数」) and inside the modal SettingsDialog
// (飞行模式「参数」/ 菜单). Three-level storage:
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
    const PidConfig& pidConfig() const { return workFilter_.pid; }
    double  quadDecimate() const { return workDecimate_; }
    int     nThreads()     const { return workThreads_;  }
    int     refineEdges()  const { return workEdges_;    }

    // Resync UI + working copy from outside (e.g. after modal dialog Apply).
    void setValues(const FilterConfig& filter, double decimate,
                   int threads, int edges);
    void setDetecting(bool detecting);
    bool detecting() const { return detecting_; }

signals:
    void applied();                 // Apply button clicked (work copy updated)

private slots:
    void onApply();
    void onRestoreDefaults();

private:
    void buildUi();
    void applyLock();               // lock editors/buttons while detecting
    void wireToDefaults();          // UI ← factory
    void wireUiFromWork();          // UI ← work
    void wireUiToWork();            // work ← UI
    void pidToUi(const PidConfig& p);    // PID 控件 ← 配置
    void pidFromUi(PidConfig& p);        // PID 控件 → 配置
    void updatePidEnabledState();   // 勾选状态 ↔ PID 参数灰化/提示语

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
    QDoubleSpinBox *quadDec_ = nullptr;
    QSpinBox       *nThreads_ = nullptr;
    QComboBox      *refineEdges_ = nullptr;

    // ── 定点量测下行（MSG_POSE_FEEDBACK，可运行中热更）──
    QCheckBox      *poseEnable_ = nullptr;

    // ── PID（视觉制导，可运行中热更）──
    QCheckBox      *pidEnable_ = nullptr;    QWidget        *pidBody_ = nullptr;   // 参数容器：未勾选时整体灰化
    QLabel         *pidHint_ = nullptr;   // 映射/未启用 说明，随勾选切换
    QDoubleSpinBox *pidStandoff_ = nullptr, *pidFade_ = nullptr, *pidVelLimit_ = nullptr;
    QDoubleSpinBox *rollKp_=nullptr,*rollKi_=nullptr,*rollKd_=nullptr,*rollLim_=nullptr;
    QDoubleSpinBox *pitchKp_=nullptr,*pitchKi_=nullptr,*pitchKd_=nullptr,*pitchLim_=nullptr;
    QDoubleSpinBox *yawKp_=nullptr,*yawKi_=nullptr,*yawKd_=nullptr,*yawLim_=nullptr;

    QPushButton *applyBtn_ = nullptr;
    QPushButton *restoreBtn_ = nullptr;
    QLabel      *warningLabel_ = nullptr;

    bool detecting_ = false;
};
