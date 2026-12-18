#ifndef NEUQ_ORBIT_H
#define NEUQ_ORBIT_H
#include <stdint.h>

enum {
    ORBIT_IDLE, ORBIT_APPROACH, ORBIT_HOLD, ORBIT_ALIGN,
    ORBIT_CIRCLE, ORBIT_BRAKE, ORBIT_DONE, ORBIT_ABORT
};

/* 坐标系随车轴移动，x 前、y 左。圈数由车轴对桩心的极角计算，原地转向不计。 */
typedef struct {
    uint8_t enabled, stage, color, hits, searching, docking;
    uint16_t radius_cm, seq;
    uint32_t stage_ms, seen_ms, still_ms, progress_ms;
    float x, y, radius, angle, travel, progress, dock_k;
    float search_odom, search_yaw, initial_yaw, v, w, candidate_odom;
} OrbitState;
#endif
