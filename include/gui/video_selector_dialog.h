#pragma once

#include <QDialog>
#include <QComboBox>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QString>

#include <opencv2/core.hpp>

struct VideoSelectorDialog : QDialog
{
    Q_OBJECT
public:
    explicit VideoSelectorDialog(QWidget* parent = nullptr);

    QString selectedVideoPath() const;
    QString selectedCalibrationFile() const;

private slots:
    void onBrowse();
    void onPathChanged();

private:
    void populateCalibrations();

    QLineEdit*  pathEdit_ = nullptr;
    QPushButton* browseBtn_ = nullptr;
    QComboBox*  calibCombo_ = nullptr;
    QLabel*     infoLabel_  = nullptr;

    QString selectedPath_;
};
