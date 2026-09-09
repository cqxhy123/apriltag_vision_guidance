#pragma once

#include <QDialog>
#include <QString>

#include <string>
#include <vector>

#include "device_registry.h"

class QListWidget;
class QListWidgetItem;
class QLabel;
class QLineEdit;
class QComboBox;
class QPushButton;
class QSpinBox;
class QCheckBox;

// ─── 设备选择/管理对话框 ────────────────────────────────────────────────
// 摄像头↔标定文件对应关系的单一管理点：列出登记设备（note/key、绑定的
// 摄像头索引、工作分辨率、是否已有标定），并原地完成 新建设备/重新标定/
// 导入已有标定文件/移除设备。Camera 模式返回选中的设备供直接开检测；
// Video 模式额外带一个视频文件路径输入（选哪个设备的标定做离线回放）。
// 使用按钮仅在选中设备已有标定文件时可用。

class DevicePickerDialog : public QDialog
{
    Q_OBJECT
public:
    enum class Mode { Camera, Video };
    explicit DevicePickerDialog(Mode mode = Mode::Camera, QWidget* parent = nullptr);

    // After exec() == Accepted:
    const CalibDevice& chosenDevice() const { return chosen_; }
    QString chosenCalibrationFile() const;   // calibration/<key>.yml（可能不存在则空）
    QString videoPath() const { return videoPath_; }

private slots:
    void onSelectionChanged(int row);
    void onUse();
    void onNewDevice();
    void onRecalibrate();
    void onImport();
    void onRemove();
    void onBrowseVideo();

private:
    void reloadAndRebuild();
    void rebuildList();
    void updateInfo();
    bool deviceHasCalib(const std::string& key) const;
    std::string calFileFor(const std::string& key) const;
    int  selectedRow() const;

    Mode mode_;
    std::vector<CalibDevice> devs_;
    CalibDevice chosen_;
    QString videoPath_;

    // UI
    QLineEdit* videoEdit_ = nullptr;
    QListWidget* list_ = nullptr;
    QLabel* infoLabel_ = nullptr;
    QPushButton* useBtn_ = nullptr;
    QPushButton* recalBtn_ = nullptr;
    QPushButton* removeBtn_ = nullptr;
};
