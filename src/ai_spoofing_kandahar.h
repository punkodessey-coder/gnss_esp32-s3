#pragma once
#include <stdint.h>

// Trained from the user's labelled Kandahar-coordinate spoofing simulation.
// 50 valid-FIX rows; no-FIX rows from the second half were excluded.
namespace GnssSpoofingSignature {
static constexpr bool enabled = true;
static constexpr uint8_t featureMask = 39;
static constexpr uint16_t centerQ[6] = {84, 1100, 4667, 1, 1, 1200};
static constexpr uint16_t scaleQ[6] = {25, 100, 61, 100, 100, 100};
static constexpr uint16_t thresholdQ = 400;
static constexpr uint32_t trainingSamples = 50;
}
