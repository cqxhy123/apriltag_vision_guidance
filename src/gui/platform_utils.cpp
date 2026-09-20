#include "platform_utils.h"

#include <QCoreApplication>

#include <filesystem>

// ─── Path resolution ──────────────────────────────────────────────────

std::string resolvePath(const std::string& relative)
{
    namespace fs = std::filesystem;

    // 1. Try relative to executable directory
    QString exeDir = QCoreApplication::applicationDirPath();
    fs::path resolved = fs::path(exeDir.toStdString()) / relative;
    if (fs::exists(resolved))
        return resolved.string();

    // 2. Try relative to working directory
    if (fs::exists(relative))
        return relative;

    // 3. Return the exe-relative path anyway (caller can create it)
    return resolved.string();
}

std::string resolveRuntimePath(const std::string& relative)
{
    namespace fs = std::filesystem;

    // 运行期数据只认 exe 旁：不做 CWD 回退（理由见头文件）。目录不存在也照返回，
    // 由调用方 create_directories —— 这里绝不探测、绝不"借用"别处的同名目录。
    return (fs::path(QCoreApplication::applicationDirPath().toStdString()) / relative).string();
}
