#pragma once
#include <stdint.h>

// Columns in physical degrees: -20, -15, -10, -5, 0, +5, +10, +15, +20.
// Measured 2026-12-04 in helicopter orientation: positive = downwards.
// Left wing = Nano D4 (packet byte 0); right wing = Nano D6 (packet byte 1).
// The Due handles the left-wing reversal in airplane mode.
const uint16_t leftPulseUs[9]  = {1100, 1170, 1300, 1400, 1470, 1550, 1650, 1750, 1900};
const uint16_t rightPulseUs[9] = {1000, 1150, 1250, 1320, 1430, 1550, 1650, 1750, 1850};
const int8_t commands[9] = {-127, -95, -64, -32, 0, 32, 64, 95, 127};

inline bool validCalibration(const uint16_t (&row)[9]) {
  bool ascending = row[8] > row[0];
  for (uint8_t i = 0; i < 9; ++i) {
    if (row[i] < 500 || row[i] > 2500) return false;
    if (i && (ascending ? row[i] <= row[i-1] : row[i] >= row[i-1])) return false;
  }
  return true;
}

inline uint16_t interpolate(int8_t command, const uint16_t (&row)[9]) {
  if (command <= commands[0]) return row[0];
  uint8_t i = 1;
  while (command > commands[i]) ++i;
  int span = commands[i] - commands[i-1];
  int offset = command - commands[i-1];
  // Weighted sum stays positive even for a reversed linkage.
  return ((int32_t)row[i-1] * (span-offset) + (int32_t)row[i] * offset + span/2) / span;
}
