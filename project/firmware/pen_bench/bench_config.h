#pragma once
// bench_config.h: pen_config.h plus fallbacks (Claude-written, 2026-11-20).
//
// The guide renamed some settings when the photo interrupter moved onto the
// carriage. This lets the bench firmware build with either version of
// pen_config.h: the new names win; the old ones are used if that is all there is.
#include "pen_config.h"

// The old PEN_HOME_TRIGGERED_LEVEL was a placeholder for a different sensor, so it is
// not used: your KS0487 measured high (1) with the beam blocked.
#ifndef PEN_BEAM_BLOCKED_LEVEL
#define PEN_BEAM_BLOCKED_LEVEL 1
#endif

#ifndef PEN_SPAN_STEPS
#ifdef PEN_DOWN_STEPS
#define PEN_SPAN_STEPS PEN_DOWN_STEPS
#else
#define PEN_SPAN_STEPS 0                // learn it on the first Down
#endif
#endif

#ifndef PEN_MICROSTEPS
#define PEN_MICROSTEPS 8                // smooth; 1 = the old full steps
#endif

#ifndef PEN_PRESS_STEPS
#define PEN_PRESS_STEPS 0
#endif
