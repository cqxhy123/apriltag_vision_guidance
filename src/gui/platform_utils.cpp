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
