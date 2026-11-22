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

// data[2] of /pico/drive/status
enum { PEN_STATE_UP = 0, PEN_STATE_DOWN = 1, PEN_STATE_MOVING = 2,
       PEN_STATE_HOMING = 3, PEN_STATE_NOT_HOMED = 4, PEN_STATE_FAULT = 5 };

void    pen_stage_init(void);                            // pins and step timer, then start homing
void    pen_stage_command(int32_t cmd);                  // from the /pico/pen/cmd callback
void    pen_stage_poll(void);                            // main loop: prints pen messages, never steps
int32_t pen_stage_state(void);                           // one of PEN_STATE_*
int32_t pen_stage_sensor(void);                          // raw GP19 level: 1 high, 0 low (diagnostics)
int32_t pen_stage_position(void);                        // steps from the top edge
#endif
