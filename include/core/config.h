#pragma once

#include "types.h"
#include <map>

bool read_tag_config(const std::string& filepath, std::map<int, TagConfig>& configs);
bool read_filter_config(const std::string& filepath, FilterConfig& fc);
