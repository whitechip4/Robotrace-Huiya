#include "line_config.h"

// CH0..15 = S1..16 = CAD L16..01. Metres, forward X / left Y.
// Source: the sensor board layout. Body centers are
// proxies for effective optical spots; actual spot offsets remain unmeasured.
#define LINE_SENSOR_CONFIG                         \
  {.channel = {{.043237021f, -.0416f, 100, 1600},  \
               {.047959954f, -.036053333f, 100, 1600}, \
               {.051665688f, -.030506667f, 100, 1600}, \
               {.054561877f, -.02496f, 100, 1600},     \
               {.05677255f, -.019413333f, 100, 1600},  \
               {.058375642f, -.013866667f, 100, 1600}, \
               {.059420347f, -.00832f, 100, 1600},     \
               {.059935871f, -.002773333f, 100, 1600}, \
               {.059935871f, .002773333f, 100, 1600},  \
               {.059420347f, .00832f, 100, 1600},      \
               {.058375642f, .013866667f, 100, 1600},  \
               {.05677255f, .019413333f, 100, 1600},   \
               {.054561877f, .02496f, 100, 1600},      \
               {.051665688f, .030506667f, 100, 1600},  \
               {.047959954f, .036053333f, 100, 1600},  \
               {.043237021f, .0416f, 100, 1600}},      \
   .threshold = .2f,                               \
   .min_peak = .5f,                                \
   .min_weight = .5f,                              \
   .max_width_m = .035f,                           \
   .saturation_count = 4000,                       \
   .max_age_us = 2000}

const LineProcessConfig kLineSensorConfig = LINE_SENSOR_CONFIG;

// follow.max_yaw 10 rad/s and lead_time 10 ms are the F0b floor
// result; they equal the line.* defaults of tuning.c, and
// tuning_test.c holds them together. The course runs keep the fixed 10 rad/s
// (max_yaw_speed_m_s 0); only T:Line grows it with speed. yaw.max_yaw (20 rad/s) is the final cap
// after the secondary correction; gain 1, limit 10 rad/s and slew
// 100 rad/s^2 shape that secondary correction alone. filter_time 20 ms:
// the floor runs at 8/20/30 ms and their
// replays bulge less at curve exits and pass fewer steps of the line position
// to the yaw command; 30 ms wobbled more at 6-10 Hz.
// lookahead_speed 0.8 m/s is the first run's floor
// speed: there the steering did not oscillate on the robot. Above it the yaw
// per line offset stays at that point's value. It stays a constant of this
// confirmed point, not the first run's speed setting.
const LineSteerConfig kLineSteerConfig = {
    .track = {.process = LINE_SENSOR_CONFIG,
              .search_half_width_m = .012f,
              .max_shift_m_s = 1.5f,
              .tie_margin_m = .002f,
              .edge_margin_m = .006f,
              .recovery_us = 500000,
              .reacquire_frames = 2},
    .follow = {.min_lookahead_m = .02f,
               .max_curvature_per_m = 30,
               .max_yaw_rad_s = 10,
               .max_yaw_speed_m_s = 0,
               .max_grown_yaw_rad_s = 0,
               .lookahead_speed_m_s = .8f},
    .response = {.lead_time_s = .01f,
                 .filter_time_s = .02f,
                 .max_lead_per_m = 20,
                 .max_gap_us = 2000},
    .yaw = {.line_gain = 1,
            .line_limit_rad_s = 10,
            .line_slew_rad_s2 = 100,
            .max_yaw_rad_s = 20,
            .max_step_s = .002f},
    .recovery_speed_m_s = .5f};
