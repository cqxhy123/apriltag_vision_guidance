#pragma once

#include <string>

// Resolve a path relative to the executable's directory.
// Example: resolvePath("videos") → "D:/project/build_qt/Debug/videos"
// Falls back to the raw path if the executable path cannot be determined.
std::string resolvePath(const std::string& relative);
