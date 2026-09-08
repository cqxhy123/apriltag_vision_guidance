#pragma once
// Qt metatype declarations for core types used in cross-thread signal/slot.
// Kept separate from types.h so the core vision+guidance library stays Qt-free.

#include <QMetaType>
#include "types.h"

Q_DECLARE_METATYPE(FilterConfig)
