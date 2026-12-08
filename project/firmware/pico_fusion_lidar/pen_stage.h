// pen_stage.h: the pen-lift stage on motor driver no. 2 (Claude-written, 2026-11-20,
// ported from the pen_bench firmware's bench_stage.c).
//
// The photo interrupter rides on the carriage; the fixed range limiter blocks its
// beam at both ends of the pen's travel:
//   top edge    = pen up   = position 0 (home)
//   bottom edge = pen down = PEN_SPAN_STEPS, then PEN_PRESS_STEPS further
// Positions are full steps from the top edge; positive is toward the paper.
#ifndef PEN_STAGE_H
#define PEN_STAGE_H
#include <stdint.h>

// /pico/pen/cmd (std_msgs/Int32)
enum { PEN_CMD_UP = 0, PEN_CMD_DOWN = 1, PEN_CMD_HOME = 2 };
// Press depth at run time (Claude, 2026-11-30): PEN_CMD_PRESS_BASE + n sets how many full steps
// past the bottom edge the next pen-down goes (n = 0 .. PEN_PRESS_MAX_STEPS, 0.15 mm each).
// It moves nothing by itself and is forgotten at power-off (the power-on value is
// PEN_PRESS_STEPS in pen_config.h). Used by the press-depth calibration with the camera.
#define PEN_CMD_PRESS_BASE 100
#define PEN_PRESS_MAX_STEPS 30
// Pen-down by depth: PEN_CMD_DEPTH_BASE + n (n = 1 .. PEN_DEPTH_MAX_STEPS) makes the next
// pen-down stop n full steps below the top edge; PEN_CMD_DEPTH_BASE + 0 goes back to the
// bottom-edge way. See PEN_DOWN_DEPTH_STEPS in pen_config.h. Forgotten at power-off.
#define PEN_CMD_DEPTH_BASE 200
#define PEN_DEPTH_MAX_STEPS 75

// data[2] of /pico/drive/status
enum { PEN_STATE_UP = 0, PEN_STATE_DOWN = 1, PEN_STATE_MOVING = 2,
       PEN_STATE_HOMING = 3, PEN_STATE_NOT_HOMED = 4, PEN_STATE_FAULT = 5 };

void    pen_stage_init(void);                            // pins and step timer, then start homing
void    pen_stage_command(int32_t cmd);                  // from the /pico/pen/cmd callback
void    pen_stage_poll(void);                            // main loop: prints pen messages, never steps
int32_t pen_stage_state(void);                           // one of PEN_STATE_*
int32_t pen_stage_sensor(void);                          // raw GP19 level: 1 high, 0 low (diagnostics)
int32_t pen_stage_position(void);                        // steps from the top edge
int32_t pen_stage_press(void);                           // press depth in use, steps past the bottom edge
int32_t pen_stage_depth(void);                           // pen-down depth in use (0 = bottom-edge way)
int32_t pen_stage_last_up_error(void);                   // step-count error at the last pen-up (not homing)
int32_t pen_stage_up_count(void);                        // pen-ups since power-on
#endif
