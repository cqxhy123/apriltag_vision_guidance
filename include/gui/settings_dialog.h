#pragma once

#include <QDialog>

#include "types.h"

class SettingsWidget;

// ─── Filter + detection parameter dialog (modal wrapper) ───────────────
// Thin QDialog around SettingsWidget so MainWindow::onOpenSettings and the
// 飞行模式「参数」 rail button keep their modal flow unchanged. The editor
// body itself is reusable as an in-page widget (调试模式「参数」页).
// See settings_widget.h for the storage model / hot-update semantics.

class SettingsDialog : public QDialog
{
    Q_OBJECT
public:
    SettingsDialog(const FilterConfig& workFilter,
                   double  workDecimate, int workThreads, int workEdges,
                   bool detecting,
                   QWidget* parent = nullptr);

    // ── Read-back after Apply ──────────────────────────────────────────
    FilterConfig filterConfig() const { return workFilter_; }
    double  quadDecimate() const { return workDecimate_; }
    int     nThreads()     const { return workThreads_;  }
    int     refineEdges()  const { return workEdges_;    }

private:
    SettingsWidget* wiz_ = nullptr;

    FilterConfig workFilter_;
    double  workDecimate_;
    int     workThreads_;
    int     workEdges_;
};
