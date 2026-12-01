#pragma once

#include "rs232_auto_detect.h"

// =====================================================
// GLOBALNE STANY LOGICZNE (READ-ONLY DLA UI)
// =====================================================

inline bool isBaudLocked()
{
  return rs232_auto_state() != AUTO_IDLE;
}
