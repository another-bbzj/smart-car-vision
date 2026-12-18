#ifndef NEUQ_ORBIT_CONTROL_H
#define NEUQ_ORBIT_CONTROL_H
/* 仅由 Track_Fsm.c 引入。距离单位 m，左转为正。 */
#define ORBIT_TAU 6.283185307f
#define ORBIT_FINISH_RAD (ORBIT_TAU + .025f) /* 偏航零偏与里程量化预留约 1.4° */
#define ORBIT_DOCK_M 0.52f

static TrackDrive orbit_wheels(TrackState *r, float v, float w)
{
    TrackDrive out = {{0,0},0,0};
    r->speed_cmd = r->orbit.v = v;
    r->omega_ref = r->omega_cmd = r->orbit.w = w;
    r->turn_pwm = 0;
    out.target_rpm = TRACK_MPS_TO_RPM(v);
    out.rpm[0] = TRACK_MPS_TO_RPM(v - 0.5f * TRACK_WIDTH_M * w);
    out.rpm[1] = TRACK_MPS_TO_RPM(v + 0.5f * TRACK_WIDTH_M * w);
    return out;
}

static TrackDrive orbit_abort(TrackState *r)
{
    r->orbit.stage = ORBIT_ABORT;
    r->phase = TRACK_SEGMENT_FAULT;
    r->fault_reason = TRACK_FAULT_ORBIT;
    reset_gyro_loop(r);
    return orbit_wheels(r, 0, 0);
}

static void orbit_enter(OrbitState *b, uint8_t stage, uint32_t now)
{
    b->stage = stage;
    b->stage_ms = b->progress_ms = now;
    b->still_ms = 0;
    b->progress = 0;
}

/* 仅接收本车道的新鲜实测桩。任务段 TYPE1 黄/绿 + tag_id=7 表示横向字段是
 * 桩相对车轴的左向距离，不是车相对道路偏差，因此不置道路横偏有效位。 */
static int orbit_sample(TrackState *r, const CarVisionObservation *o, uint32_t now)
{
    OrbitState *b = &r->orbit;
    float x, y;
    uint32_t age;
    if (!o || (b->hits && o->sequence == b->seq) ||
        (o->element != VISION_ELEMENT_YELLOW && o->element != VISION_ELEMENT_GREEN) ||
        o->tag_id != 7U || !(o->valid_mask & VISION_DISTANCE_VALID) ||
        (o->valid_mask & VISION_LATERAL_VALID) || !(o->confidence >= TRACK_OBS_MIN_CONF) ||
        !isfinite(o->distance_m) || !isfinite(o->lateral_m) ||
        o->distance_m < 0.10f || o->distance_m > 1.05f || fabsf(o->lateral_m) > 0.145f) return 0;
    age = o->received_ms ? now - o->received_ms : 0U;
    if (age > 100U || o->processing_age_ms > 100U || age + o->processing_age_ms > 120U) return 0;
    x = o->distance_m - fmaxf(0, r->v_meas_mps) *
        (float)(age + o->processing_age_ms + active_nav_params(r)->vision_lag_ms) * .001f;
    y = o->lateral_m;
    if (b->stage == ORBIT_APPROACH) {
        if (b->color != o->element || fabsf(x - b->x) > .12f || fabsf(y - b->y) > .085f) return 0;
        b->x += .35f * (x - b->x);
        b->y += .35f * (y - b->y);
    } else {
        if (b->hits && (now - b->seen_ms > 180U || b->color != o->element ||
            fabsf(x - b->x) > .15f || fabsf(y - b->y) > .09f)) b->hits = 0;
        b->color = o->element;
        b->candidate_odom = r->distance + x;
        b->x = x;
        b->y = y;
        if (++b->hits >= 2U) {
            b->radius = (b->radius_cm >= 21U && b->radius_cm <= 28U) ? .01f * b->radius_cm : .24f;
            b->v = fmaxf(0, r->v_meas_mps);
            orbit_enter(b, ORBIT_APPROACH, now);
            reset_gyro_loop(r);
        }
    }
    b->seq = o->sequence;
    b->seen_ms = now;
    return 1;
}

static TrackDrive orbit_step(TrackState *r, const CarVisionObservation *o, float ds, float dyaw,
                             float dt, float gyro, uint8_t gyro_ok, uint8_t still, uint32_t now)
{
    OrbitState *b = &r->orbit;
    float x, y, d, beta, v, w, err;
    const float c = cosf(dyaw), s = sinf(dyaw);
    const uint32_t elapsed = now - b->stage_ms;
    if (!gyro_ok || !isfinite(gyro) || !isfinite(ds) || !isfinite(dyaw) ||
        fabsf(ds) > .035f || fabsf(dyaw) > .12f || elapsed > 12500U) return orbit_abort(r);
    /* 用车轮中点的平移增量更新桩坐标。转向不能凭空增加公转角。 */
    x = b->x - ds * cosf(.5f * dyaw);
    y = b->y - ds * sinf(.5f * dyaw);
    if (b->stage == ORBIT_CIRCLE || b->stage == ORBIT_BRAKE) {
        b->angle += atan2f(b->x * y - b->y * x, b->x * x + b->y * y);
        b->travel += ds;
    }
    b->x = c*x + s*y;
    b->y = c*y - s*x;
    if (b->stage == ORBIT_APPROACH && !b->docking) {
        r->v_meas_mps += dt / (.025f + dt) * (ds/dt - r->v_meas_mps);
        (void)orbit_sample(r, o, now);
    }
    d = sqrtf(b->x*b->x + b->y*b->y);
    beta = atan2f(b->y,b->x);
    if (!isfinite(d) || d < .175f) return orbit_abort(r);
    /* 实测车宽 20 cm，前后按工程预留各 20 cm。停稳起整个车体必须在桩心 45 cm 内。
     * 下界按矩形到桩心的最近点校验，过近就停车，不继续寻找切点。 */
    {
        float front = b->x >= 0.f ? TRACK_ZEBRA_FRONT_M : TRACK_ZEBRA_REAR_M;
        float rear = b->x >= 0.f ? TRACK_ZEBRA_REAR_M : TRACK_ZEBRA_FRONT_M;
        float dx = fmaxf(0,fabsf(b->x)-front), dy = fmaxf(0,fabsf(b->y)-.10f);
        const float ox = fabsf(b->x)+rear, oy = fabsf(b->y)+.10f;
        if (dx*dx+dy*dy < .06f*.06f ||
            (b->stage >= ORBIT_HOLD && ox*ox+oy*oy > .45f*.45f))
            return orbit_abort(r);
    }
    if (b->stage == ORBIT_APPROACH) {
        if (elapsed > 6200U) return orbit_abort(r);
        if (!b->docking) {
            if (now - b->seen_ms > 250U || fabsf(beta) > .45f || d < .375f)
                return orbit_abort(r);
            if (d > ORBIT_DOCK_M) {
                v = fminf(.43f, .22f + 1.2f*(d-ORBIT_DOCK_M));
                return orbit_wheels(r, fminf(v,b->v+dt), limit(3.4f*beta,1.4f));
            }
            /* 右转圆与目标圆外切。固定末段桩心后，即使桩出画也不切换到邻道。 */
            b->dock_k = -2.f*(b->radius-b->y)/(d*d-b->radius*b->radius);
            if (b->dock_k < -8.f || b->dock_k >= 0) return orbit_abort(r);
            b->docking = 1;
        }
        if (b->x <= .020f) {
            orbit_enter(b, ORBIT_HOLD, now);
            return orbit_wheels(r,0,0);
        }
        /* 反算剩余相切曲率以吸收起转滞后，接近切点后停止更新以免分母过小。 */
        if (d > b->radius + .045f)
            b->dock_k = limit(-2.f*(b->radius-b->y)/(d*d-b->radius*b->radius),8.f);
        v = fminf(.22f, fmaxf(.085f,1.35f*b->x));
        return orbit_wheels(r, v, v*b->dock_k);
    }
    if (b->stage == ORBIT_HOLD || b->stage == ORBIT_BRAKE) {
        if (elapsed > 2300U) return orbit_abort(r);
        if (!still || fabsf(ds) > .0001f || fabsf(gyro) > .07f) b->still_ms = 0;
        else if (!b->still_ms) b->still_ms = now;
        else if (now - b->still_ms >= 350U) {
            if (b->stage == ORBIT_HOLD) {
                if (fabsf(d-b->radius) > .022f || b->y < .18f) return orbit_abort(r);
                orbit_enter(b, ORBIT_ALIGN, now);
            } else {
                /* 回到同一条径向线时仍应落在设定公转半径上。 */
                if (fabsf(b->angle - ORBIT_TAU) > .14f || fabsf(d - b->radius) > .03f)
                    return orbit_abort(r);
                orbit_enter(b, ORBIT_DONE, now);
                r->phase = TRACK_SEGMENT_FINISHED;
            }
        }
        return orbit_wheels(r,0,0);
    }
    /* 右转到切线方向，桩在左侧，再逆时针绕行。 */
    err = beta - .25f * ORBIT_TAU;
    if (b->stage == ORBIT_ALIGN) {
        if (elapsed > 3600U || d < .18f || d > .305f || fabsf(err) > .24f) return orbit_abort(r);
        if (fabsf(err) < .045f) {
            if (fabsf(gyro) < .14f && still) {
                orbit_enter(b, ORBIT_CIRCLE, now);
                b->initial_yaw = r->yaw;
            }
            return orbit_wheels(r,0,0);
        }
        w = limit(4.0f * err,1.45f);
        if (fabsf(w) < .55f) w = copysignf(.55f,w);
        return orbit_wheels(r,0,w);
    }
    if (b->stage != ORBIT_CIRCLE || d > .32f || fabsf(err) > .85f ||
        b->angle < -.05f || b->travel > 2.15f) return orbit_abort(r);
    if (b->angle > b->progress + .045f) { b->progress = b->angle; b->progress_ms = now; }
    if (now - b->progress_ms > 650U) return orbit_abort(r);
    if (b->angle >= ORBIT_FINISH_RAD) {
        if (fabsf(r->yaw - b->initial_yaw - ORBIT_TAU) > .40f ||
            fabsf(b->travel - ORBIT_TAU * b->radius) > .22f) return orbit_abort(r);
        orbit_enter(b, ORBIT_BRAKE, now);
        return orbit_wheels(r,0,0);
    }
    v = fminf(.255f, fmaxf(.10f, (ORBIT_TAU - b->angle) * .60f));
    v = fminf(v,b->v + dt*.85f);
    /* 朝内偏转以缩短过大的半径。角速度前馈按实测半径，避免末段减速时内切。 */
    w = v*cosf(err)/d + 4.2f*(err + limit(4.2f*(d-b->radius),.24f));
    return orbit_wheels(r,v,limit(w,2.1f));
}
#endif
