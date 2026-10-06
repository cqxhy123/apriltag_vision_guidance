#include "device_picker_dialog.h"

#include "calibration.h"
#include "calibration_dialog.h"
#include "device_store.h"

#include <QAbstractItemView>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QSaveFile>
#include <QSpinBox>
#include <QVariant>
#include <QVBoxLayout>

#include <opencv2/opencv.hpp>
#include <filesystem>
#include <utility>

namespace fs = std::filesystem;

namespace {

// 探测 0..10 中当前可打开的摄像头索引及原生分辨率。
struct CamInfo { int index; int w; int h; };
std::vector<CamInfo> probeCameras()
{
    std::vector<CamInfo> cams;
    for (int i = 0; i <= 10; i++) {
        cv::VideoCapture cap(i);
        if (!cap.isOpened()) continue;
        int w = (int)cap.get(cv::CAP_PROP_FRAME_WIDTH);
        int h = (int)cap.get(cv::CAP_PROP_FRAME_HEIGHT);
        cap.release();
        cams.push_back({i, w > 0 ? w : 640, h > 0 ? h : 480});
    }
    return cams;
}

void fillCameraCombo(QComboBox* cb, const std::vector<CamInfo>& cams)
{
    cb->clear();
    for (const auto& c : cams)
        cb->addItem(QString("摄像头 %1 (%2×%3)").arg(c.index).arg(c.w).arg(c.h), c.index);
    if (cams.empty())
        cb->addItem("(未找到摄像头)", -1);
}

} // namespace

// ─── 构造 ──────────────────────────────────────────────────────────────

DevicePickerDialog::DevicePickerDialog(Mode mode, QWidget* parent)
    : QDialog(parent), mode_(mode)
{
    setWindowTitle(mode_ == Mode::Camera ? "选择设备" : "选择设备标定 · 视频回放");
    setMinimumSize(620, 460);
    resize(700, 520);

    auto* root = new QVBoxLayout(this);
    root->setSpacing(10);
    root->setContentsMargins(16, 16, 16, 16);

    auto* header = new QLabel(mode_ == Mode::Camera
        ? "选择摄像头设备（名字 / 摄像头索引 / 工作分辨率 / 标定文件）"
        : "为视频回放选择要用的设备标定（内参按所选设备处理视频帧）");
    header->setObjectName("dialogHint");
    header->setWordWrap(true);
    root->addWidget(header);

    if (mode_ == Mode::Video) {
        auto* row = new QHBoxLayout;
        videoEdit_ = new QLineEdit;
        videoEdit_->setPlaceholderText("选择视频文件...");
        videoEdit_->setMinimumHeight(28);
        row->addWidget(videoEdit_, 1);
        auto* browse = new QPushButton("浏览…");
        connect(browse, &QPushButton::clicked, this, &DevicePickerDialog::onBrowseVideo);
        row->addWidget(browse);
        root->addLayout(row);
    }

    list_ = new QListWidget;
    list_->setSelectionMode(QAbstractItemView::SingleSelection);
    connect(list_, &QListWidget::currentRowChanged,
            this, &DevicePickerDialog::onSelectionChanged);
    root->addWidget(list_, 1);

    infoLabel_ = new QLabel;
    infoLabel_->setObjectName("hintText");
    infoLabel_->setWordWrap(true);
    root->addWidget(infoLabel_);

    auto* actions = new QHBoxLayout;
    auto* newBtn = new QPushButton("新建设备…");
    connect(newBtn, &QPushButton::clicked, this, &DevicePickerDialog::onNewDevice);
    auto* importBtn = new QPushButton("导入已有标定文件…");
    connect(importBtn, &QPushButton::clicked, this, &DevicePickerDialog::onImport);
    recalBtn_ = new QPushButton("重新标定…");
    connect(recalBtn_, &QPushButton::clicked, this, &DevicePickerDialog::onRecalibrate);
    removeBtn_ = new QPushButton("移除设备");
    connect(removeBtn_, &QPushButton::clicked, this, &DevicePickerDialog::onRemove);
    actions->addWidget(newBtn);
    actions->addWidget(importBtn);
    actions->addWidget(recalBtn_);
    actions->addWidget(removeBtn_);
    actions->addStretch(1);
    root->addLayout(actions);

    auto* buttons = new QDialogButtonBox;
    useBtn_ = buttons->addButton("使用此设备", QDialogButtonBox::AcceptRole);
    useBtn_->setObjectName("applyButton");
    connect(useBtn_, &QPushButton::clicked, this, &DevicePickerDialog::onUse);
    auto* cancelBtn = buttons->addButton("取消", QDialogButtonBox::RejectRole);
    connect(cancelBtn, &QPushButton::clicked, this, &QDialog::reject);
    root->addWidget(buttons);

    reloadAndRebuild();
}

// ─── 列表构建 ─────────────────────────────────────────────────────────

void DevicePickerDialog::reloadAndRebuild()
{
    devs_ = device_store::load();
    rebuildList();
}

void DevicePickerDialog::rebuildList()
{
    list_->blockSignals(true);
    list_->clear();
    const auto cams = probeCameras();
    auto isOnline = [&](int idx) {
        for (const auto& c : cams) if (c.index == idx) return true;
        return false;
    };

    for (size_t i = 0; i < devs_.size(); i++) {
        const CalibDevice& d = devs_[i];
        const bool calib = deviceHasCalib(d.key);
        const bool online = (d.camera >= 0) && isOnline(d.camera);

        QString name = QString::fromStdString(d.key);
        if (!d.note.empty())
            name = QString::fromStdString(d.note) + " (" + name + ")";

        QString res = (d.width > 0 && d.height > 0)
            ? QString("%1×%2").arg(d.width).arg(d.height) : "原生";
        QString camTxt = d.camera < 0 ? "未绑定" : QString("摄像头%1").arg(d.camera);
        if (d.camera >= 0)
            camTxt += online ? " ●在线" : " ○离线";

        QString text = QString("%1\n   %2 · %3 · 标定%4")
            .arg(name, camTxt, res, calib ? "✓" : "✗");
        auto* item = new QListWidgetItem(text);
        item->setData(Qt::UserRole, (int)i);
        list_->addItem(item);
    }
    if (devs_.empty())
        list_->addItem("(还没有登记设备 — 点「新建设备…」或「导入已有标定文件…」)");
    list_->blockSignals(false);

    if (list_->count() > 0) {
        list_->setCurrentRow(0);
        onSelectionChanged(0);
    } else {
        updateInfo();
    }
}

bool DevicePickerDialog::deviceHasCalib(const std::string& key) const
{
    std::error_code ec;
    return fs::exists(calFileFor(key), ec);
}

std::string DevicePickerDialog::calFileFor(const std::string& key) const
{
    return device_calibration_path(device_store::calDir(), key);
}

int DevicePickerDialog::selectedRow() const
{
    if (list_->count() == 0) return -1;
    int row = list_->currentRow();
    if (row < 0 || row >= (int)devs_.size()) return -1;
    QVariant v = list_->item(row)->data(Qt::UserRole);
    if (!v.isValid()) return -1;
    int idx = v.toInt();
    return (idx >= 0 && idx < (int)devs_.size()) ? idx : -1;
}

void DevicePickerDialog::onSelectionChanged(int) { updateInfo(); }

void DevicePickerDialog::updateInfo()
{
    const int i = selectedRow();
    const bool haveDev = (i >= 0);
    recalBtn_->setEnabled(haveDev);
    removeBtn_->setEnabled(haveDev);

    if (!haveDev) {
        useBtn_->setEnabled(false);
        infoLabel_->setText("选择上方设备，或新建 / 导入。");
        return;
    }
    const CalibDevice& d = devs_[i];
    const bool calib = deviceHasCalib(d.key);
    QString camTxt = d.camera < 0 ? "未绑定" : QString::number(d.camera);
    QString resTxt = (d.width > 0 && d.height > 0)
        ? QString("%1×%2").arg(d.width).arg(d.height) : "相机原生";
    infoLabel_->setText(QString(
        "设备: %1\n摄像头索引: %2 · 工作分辨率: %3\n标定文件: %4\n%5")
        .arg(QString::fromStdString(d.note.empty() ? d.key : d.note))
        .arg(camTxt)
        .arg(resTxt)
        .arg(QString::fromStdString(calFileFor(d.key)))
        .arg(calib ? "✓ 已有标定" : "✗ 缺标定 — 请「重新标定…」或「导入」"));
    useBtn_->setEnabled(calib);
}

void DevicePickerDialog::onUse()
{
    const int i = selectedRow();
    if (i < 0) return;
    const CalibDevice& d = devs_[i];
    if (!deviceHasCalib(d.key)) {
        QMessageBox::information(this, "未标定",
            "该设备还没有标定文件。请先「重新标定…」或「导入已有标定文件…」。");
        return;
    }
    if (mode_ == Mode::Video) {
        videoPath_ = videoEdit_ ? videoEdit_->text().trimmed() : QString();
        if (videoPath_.isEmpty()) {
            QMessageBox::information(this, "缺少视频", "请先选择视频文件。");
            return;
        }
    }
    chosen_ = devs_[i];
    device_store::rememberLastUsed(d.key);
    accept();
}

QString DevicePickerDialog::chosenCalibrationFile() const
{
    if (chosen_.key.empty()) return QString();
    QString p = QString::fromStdString(calFileFor(chosen_.key));
    return QFileInfo::exists(p) ? p : QString();
}

void DevicePickerDialog::onBrowseVideo()
{
    if (!videoEdit_) return;
    QString path = QFileDialog::getOpenFileName(this, "选择视频文件",
        QString(), "视频文件 (*.mp4 *.avi *.mov *.mkv);;所有文件 (*)");
    if (!path.isEmpty()) videoEdit_->setText(path);
}

// ─── 新建设备：子表单 → （可选）立即标定 → 成功后本对话框返回 ────────

void DevicePickerDialog::onNewDevice()
{
    const auto cams = probeCameras();
    if (cams.empty()) {
        QMessageBox::warning(this, "无摄像头", "未检测到可用的摄像头，无法新建设备。");
        return;
    }

    QDialog frm(this);
    frm.setWindowTitle("新建设备");
    auto* lay = new QVBoxLayout(&frm);
    auto* form = new QFormLayout;
    auto* keyEdit = new QLineEdit;
    auto* noteEdit = new QLineEdit;
    auto* camCombo = new QComboBox;
    auto* wSpin = new QSpinBox; wSpin->setRange(160, 7680);
    auto* hSpin = new QSpinBox; hSpin->setRange(120, 4320);
    auto* resRow = new QWidget; auto* resLay = new QHBoxLayout(resRow);
    resLay->setContentsMargins(0, 0, 0, 0);
    resLay->addWidget(wSpin); resLay->addWidget(new QLabel("×")); resLay->addWidget(hSpin);
    form->addRow("标识(key):", keyEdit);
    form->addRow("备注(中文):", noteEdit);
    form->addRow("摄像头:", camCombo);
    form->addRow("工作分辨率:", resRow);
    lay->addLayout(form);
    auto* hint = new QLabel("key 用英文/数字/下划线（如 wireless_rx），将作为标定文件名；备注仅用于显示。");
    hint->setObjectName("hintText"); hint->setWordWrap(true);
    lay->addWidget(hint);

    const auto syncRes = [&](int camIdx) {
        for (const auto& c : cams)
            if (c.index == camIdx) { wSpin->setValue(c.w); hSpin->setValue(c.h); return; }
    };
    fillCameraCombo(camCombo, cams);
    const int defIdx = cams[0].index;
    keyEdit->setText(QString("cam%1").arg(defIdx));
    syncRes(defIdx);
    connect(camCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            &frm, [&](int) {
                if (camCombo->currentData().toInt() >= 0)
                    syncRes(camCombo->currentData().toInt());
            });

    CalibDevice nd;
    bool ready = false;
    auto* btns = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &frm);
    connect(btns, &QDialogButtonBox::accepted, &frm, [&]() {
        const std::string key = keyEdit->text().trimmed().toStdString();
        if (!is_valid_device_key(key)) {
            QMessageBox::warning(&frm, "非法标识",
                "key 仅允许 1–32 位 英文/数字/_/-，且不能为空。");
            return;                       // 不关表单，继续编辑
        }
        if (find_device(devs_, key)) {
            QMessageBox::warning(&frm, "已存在",
                QString("已存在设备 %1。请换 key，或对它「重新标定」。")
                    .arg(QString::fromStdString(key)));
            return;
        }
        const int camIdx = camCombo->currentData().toInt();
        if (camIdx < 0) return;

        nd.key = key;
        nd.note = noteEdit->text().toStdString();
        nd.camera = camIdx;
        nd.width = wSpin->value();
        nd.height = hSpin->value();
        devs_.push_back(nd);
        if (!device_store::save(devs_)) {
            devs_.pop_back();
            QMessageBox::critical(&frm, "保存失败", "无法写入设备登记表，请检查程序目录的写入权限。");
            return;
        }

        // 引导立即标定；取消/失败 → 保留登记、ready=false
        CalibrationDialog cal(QString::fromStdString(key), &frm);
        if (cal.exec() == QDialog::Accepted) {
            device_store::rememberLastUsed(key);
            ready = true;
            frm.accept();
        } else {
            frm.reject();
        }
    });
    connect(btns, &QDialogButtonBox::rejected, &frm, &QDialog::reject);
    lay->addWidget(btns);

    frm.exec();
    if (ready) {
        chosen_ = nd;
        accept();
    } else {
        reloadAndRebuild();
    }
}

// ─── 重新标定 ─────────────────────────────────────────────────────────

void DevicePickerDialog::onRecalibrate()
{
    const int i = selectedRow();
    if (i < 0) return;
    const std::string key = devs_[i].key;
    CalibrationDialog cal(QString::fromStdString(key), this);
    if (cal.exec() == QDialog::Accepted) {
        device_store::rememberLastUsed(key);
        reloadAndRebuild();
    }
}

// ─── 导入已有标定文件：子表单 → 绑定索引/分辨率 → 本对话框返回 ───────

void DevicePickerDialog::onImport()
{
    const std::string dir = device_store::calDir();
    QString path = QFileDialog::getOpenFileName(this, "导入已有标定文件(.yml)",
        QString::fromStdString(dir), "YAML 标定 (*.yml)");
    if (path.isEmpty()) return;

    std::string stem = QFileInfo(path).completeBaseName().toStdString();
    cv::Mat K, D;
    int recW = 0, recH = 0;
    if (!load_calibration(path.toStdString(), K, D, &recW, &recH)) {
        QMessageBox::warning(this, "无法读取", "所选文件不是有效的标定文件。");
        return;
    }
    if (!is_valid_device_key(stem)) {
        bool ok = false;
        QString k = QInputDialog::getText(this, "导入标定", "文件名不适合做设备标识，请输入 key:",
            QLineEdit::Normal, "imported", &ok);
        if (!ok) return;
        k = k.trimmed();
        if (!is_valid_device_key(k.toStdString())) return;
        stem = k.toStdString();
    }

    const auto cams = probeCameras();
    QDialog frm(this);
    frm.setWindowTitle("导入标定文件");
    auto* lay = new QVBoxLayout(&frm);
    auto* form = new QFormLayout;
    auto* keyEdit = new QLineEdit(QString::fromStdString(stem));
    keyEdit->setReadOnly(true);
    auto* noteEdit = new QLineEdit;
    auto* camCombo = new QComboBox;
    auto* wSpin = new QSpinBox; wSpin->setRange(160, 7680);
    auto* hSpin = new QSpinBox; hSpin->setRange(120, 4320);
    auto* resRow = new QWidget; auto* rl = new QHBoxLayout(resRow);
    rl->setContentsMargins(0, 0, 0, 0);
    rl->addWidget(wSpin); rl->addWidget(new QLabel("×")); rl->addWidget(hSpin);
    form->addRow("标识(key):", keyEdit);
    form->addRow("备注(中文):", noteEdit);
    form->addRow("绑定摄像头:", camCombo);
    form->addRow("工作分辨率:", resRow);
    lay->addLayout(form);
    auto* hint = new QLabel("文件内记录的分辨率已读入；旧格式没记录时请填对应分辨率。");
    hint->setObjectName("hintText"); hint->setWordWrap(true);
    lay->addWidget(hint);

    const CalibDevice* existing = find_device(devs_, stem);
    fillCameraCombo(camCombo, cams);
    if (existing && existing->camera >= 0)
        for (int ci = 0; ci < camCombo->count(); ci++)
            if (camCombo->itemData(ci).toInt() == existing->camera) { camCombo->setCurrentIndex(ci); break; }
    if (existing && !existing->note.empty())
        noteEdit->setText(QString::fromStdString(existing->note));
    if (recW > 0 && recH > 0) { wSpin->setValue(recW); hSpin->setValue(recH); }
    else if (existing && existing->width > 0) { wSpin->setValue(existing->width); hSpin->setValue(existing->height); }
    else { wSpin->setValue(640); hSpin->setValue(480); }

    CalibDevice nd;
    bool ready = false;
    auto* btns = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &frm);
    connect(btns, &QDialogButtonBox::accepted, &frm, [&]() {
        const int camIdx = camCombo->currentData().toInt();
        if (camIdx < 0) return;
        nd.key = stem;
        nd.note = noteEdit->text().toStdString();
        nd.camera = camIdx;
        nd.width = wSpin->value();
        nd.height = hSpin->value();
        const QString destination = QString::fromStdString(calFileFor(stem));
        const bool needsCopy = QFileInfo(path).canonicalFilePath()
            != QFileInfo(destination).canonicalFilePath();
        QByteArray previousCalibration;
        const bool hadPrevious = QFileInfo::exists(destination);
        auto writeCalibration = [&](const QByteArray& bytes) {
            QSaveFile out(destination);
            if (!out.open(QIODevice::WriteOnly)) return false;
            return out.write(bytes) == bytes.size() && out.commit();
        };
        if (needsCopy) {
            if (hadPrevious) {
                QFile oldFile(destination);
                if (!oldFile.open(QIODevice::ReadOnly)) {
                    QMessageBox::critical(&frm, "导入失败", "无法备份现有标定文件，导入已取消。");
                    return;
                }
                previousCalibration = oldFile.readAll();
                if (oldFile.error() != QFileDevice::NoError) {
                    QMessageBox::critical(&frm, "导入失败", "读取现有标定文件失败，导入已取消。");
                    return;
                }
            }
            QFile source(path);
            if (!source.open(QIODevice::ReadOnly)) {
                QMessageBox::critical(&frm, "导入失败", "无法读取所选标定文件。");
                return;
            }
            const QByteArray bytes = source.readAll();
            if (source.error() != QFileDevice::NoError || bytes.isEmpty()
                || !writeCalibration(bytes)) {
                QMessageBox::critical(&frm, "导入失败", "无法将标定文件复制到程序的 calibration 目录。");
                return;
            }
        }
        const auto previous = devs_;
        bool found = false;
        for (auto& d : devs_)
            if (d.key == stem) { d = nd; found = true; break; }
        if (!found) devs_.push_back(nd);
        if (!device_store::save(devs_)) {
            devs_ = previous;
            const bool restored = !needsCopy || (hadPrevious
                ? writeCalibration(previousCalibration) : QFile::remove(destination));
            QMessageBox::critical(&frm, "保存失败", restored
                ? "无法写入设备登记表，导入已回退。请检查程序目录的写入权限。"
                : "无法写入设备登记表，且标定文件回退失败；请检查 calibration 目录。"
            );
            return;
        }
        ready = true;
        frm.accept();
    });
    connect(btns, &QDialogButtonBox::rejected, &frm, &QDialog::reject);
    lay->addWidget(btns);

    frm.exec();
    if (ready) {
        device_store::rememberLastUsed(stem);
        chosen_ = nd;
        accept();
    }
}

// ─── 移除设备 ─────────────────────────────────────────────────────────

void DevicePickerDialog::onRemove()
{
    const int i = selectedRow();
    if (i < 0) return;
    const CalibDevice d = devs_[i];
    QString name = QString::fromStdString(d.note.empty() ? d.key : d.note);
    QString file = QString::fromStdString(calFileFor(d.key));

    auto ans = QMessageBox::question(this, "移除设备",
        QString("移除设备「%1」及其登记信息？").arg(name),
        QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
    if (ans != QMessageBox::Yes) return;

    bool deleteCalib = false;
    if (QFileInfo::exists(file)) {
        auto del = QMessageBox::question(this, "删除标定文件",
            QString("是否同时删除标定文件\n%1 ?").arg(file),
            QMessageBox::Yes | QMessageBox::No, QMessageBox::Yes);
        deleteCalib = del == QMessageBox::Yes;
    }
    auto updated = devs_;
    updated.erase(updated.begin() + i);
    if (!device_store::save(updated)) {
        QMessageBox::critical(this, "保存失败", "无法更新设备登记表，设备未移除。");
        return;
    }
    devs_ = std::move(updated);
    if (deleteCalib && !QFile::remove(file))
        QMessageBox::warning(this, "删除失败", QString("设备登记已移除，但标定文件未能删除：\n%1").arg(file));
    reloadAndRebuild();
}
