#ifndef NEUQ_ORBIT_CONTROL_H
#define NEUQ_ORBIT_CONTROL_H
/* 仅由 Track_Fsm.c 引入。距离单位 m，左转为正。 */
#define ORBIT_TAU 6.283185307f
#define ORBIT_FINISH_RAD (ORBIT_TAU + .025f) /* 偏航零偏与里程量化预留约 1.4° */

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
        (o->element != VISION_ELEMENT_YELLOW && o->element != VISION_ELEMENT_GREEN &&
         o->element != VISION_ELEMENT_RED) ||
        o->tag_id != 7U || !(o->valid_mask & VISION_DISTANCE_VALID) ||
        (o->valid_mask & VISION_LATERAL_VALID) || !(o->confidence >= TRACK_OBS_MIN_CONF) ||
        !isfinite(o->distance_m) || !isfinite(o->lateral_m) ||
        o->distance_m < 0.10f || o->distance_m > 1.05f || fabsf(o->lateral_m) > 0.18f) return 0;
    age = o->received_ms ? now - o->received_ms : 0U;
    /* 低速绕桩对单帧延迟不如赛道敏感，给处理抖动留余量；位置仍按总延迟补偿。 */
    if (age > 120U || o->processing_age_ms > 120U || age + o->processing_age_ms > 180U) return 0;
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
            b->radius = (b->radius_cm > 0U) ? .01f * (float)b->radius_cm : .21f;
            b->v = fmaxf(0, r->v_meas_mps);
            orbit_enter(b, ORBIT_APPROACH, now);
            reset_gyro_loop(r);
        }
    }
    b->seq = o->sequence;
    b->seen_ms = now;
    return 1;
}

/* 直线切圆目标方位角：从当前距离 d 原地右转到 sin(beta)=R/d，
 * 随后沿切线直行贴到半径 R 的圆周切点 (x=0, y=R)，彻底消除 d<=R 时 d^2-R^2<=0
 * 导致的 -8.0 猛右打与左右抽搐，且对任意首停距离（15..45 cm）都能精准收紧到设定半径 R。 */
static float orbit_tangent_beta(const OrbitState *b, float d)
{
    if (!(d > b->radius + .005f)) return .25f * ORBIT_TAU;
    return asinf(limit(b->radius / d, 1.0f));
}

/* 盲盒阶段推进：所有环节只做控制与正常阶段切换，不因超时、偏差或边界条件异常停车。 */
static TrackDrive orbit_step(TrackState *r, const CarVisionObservation *o, float ds, float dyaw,
                             float dt, float gyro, uint8_t gyro_ok, uint8_t still, uint32_t now)
{
    OrbitState *b = &r->orbit;
    float x, y, d, beta, v, w, err;
    float c, s;

    (void)gyro_ok;
    if (!isfinite(ds)) ds = 0.0f;
    if (!isfinite(dyaw)) dyaw = 0.0f;
    if (!isfinite(gyro)) gyro = 0.0f;
    c = cosf(dyaw);
    s = sinf(dyaw);
    /* 用车轮中点的平移增量更新桩坐标。转向不能凭空增加公转角。 */
    x = b->x - ds * cosf(.5f * dyaw);
    y = b->y - ds * sinf(.5f * dyaw);
    if (now - b->last_tick_ms > 15U) b->still_ms = 0;
    b->last_tick_ms = now;
    if (b->stage == ORBIT_ENTRY || b->stage == ORBIT_CIRCLE || b->stage == ORBIT_BRAKE) {
        b->angle += atan2f(b->x * y - b->y * x, b->x * x + b->y * y);
        b->travel += ds;
    }
    b->x = c*x + s*y;
    b->y = c*y - s*x;
    r->v_meas_mps += dt / (.025f + dt) * (ds/dt - r->v_meas_mps);
    if (b->stage == ORBIT_APPROACH && !b->docking) {
        (void)orbit_sample(r, o, now);
    }
    d = sqrtf(b->x*b->x + b->y*b->y);
    beta = isfinite(d) ? atan2f(b->y,b->x) : 0.0f;
    if (!isfinite(d)) d = 0.0f;

    if (b->stage == ORBIT_APPROACH) {
        if (!b->docking && d <= b->params.lock_m) {
            b->docking = 1;
            /* 冻结圆心时按实车视觉偏置修正桩心（x 前正、y 左正），并立即重算 d/beta
             * 使车辆继续按编码器前推到真实障碍正前方再停稳。 */
            b->x += b->params.center_fwd_shift_m;
            b->y -= b->params.center_right_shift_m;
            d = sqrtf(b->x*b->x + b->y*b->y);
            beta = isfinite(d) ? atan2f(b->y, b->x) : 0.0f;
            if (!isfinite(d)) d = 0.0f;
        }
        if (d <= b->params.stop_m) {
            /* 到达首停距离立即撤驱动进入停稳，之后按仍为零轮速等待静止。 */
            orbit_enter(b, ORBIT_HOLD, now);
            return orbit_wheels(r,0,0);
        }
        /* 正对桩心减速。首次停稳前只修正横偏，不执行切入转向。 */
        v = fminf(b->params.approach_vmax,
                  fmaxf(.055f, b->params.approach_brake_gain * (d - b->params.stop_m)));
        return orbit_wheels(r, fminf(v,b->v+dt), limit(b->params.approach_steer_gain*beta,1.4f));
    }
    if (b->stage == ORBIT_HOLD || b->stage == ORBIT_BRAKE) {
        if (!still || fabsf(gyro) > .055f) b->still_ms = 0;
        else if (!b->still_ms) b->still_ms = now;
        else if (now - b->still_ms >= b->params.still_ms) {
            if (b->stage == ORBIT_HOLD) {
                orbit_enter(b, ORBIT_ALIGN, now);
            } else {
                orbit_enter(b, ORBIT_DONE, now);
                r->phase = TRACK_SEGMENT_FINISHED;
            }
        }
        return orbit_wheels(r,0,0);
    }
    if (b->stage == ORBIT_ALIGN) {
        const float target_beta = orbit_tangent_beta(b, d);
        err = beta - target_beta;
        if (fabsf(err) < .025f) {
            if (!still || fabsf(gyro) > .07f) b->still_ms = 0;
            else if (!b->still_ms) b->still_ms = now;
            else if (now - b->still_ms >= 60U) {
                b->dock_k = 0.0f;
                b->initial_yaw = r->yaw;
                b->initial_beta = beta;
                orbit_enter(b, ORBIT_ENTRY, now);
            }
            return orbit_wheels(r,0,0);
        }
        b->still_ms = 0;
        w = limit(4.5f * err, 1.05f);
        if (fabsf(w) < .45f) w = copysignf(.45f,w);
        return orbit_wheels(r,0,w);
    }
    if (b->stage == ORBIT_ENTRY) {
        /* 沿切线直行贴到圆周切点 (x=0, y=R)，只做温和的横向半径闭环，
         * 不再右打猛拐或与后续左转绕圈反向打架；到切点立即平滑转入左转绕桩。 */
        if (b->x > .018f) {
            v = fminf(b->v + dt*.65f, fminf(.18f, fmaxf(.10f, 1.5f*b->x)));
            w = limit(3.5f * (b->y - b->radius), 1.2f);
            w = b->w + limit(w - b->w, 5.5f * dt);
            return orbit_wheels(r, v, w);
        }
        orbit_enter(b, ORBIT_CIRCLE, now);
    }
    err = beta - .25f * ORBIT_TAU;
    if (b->angle >= ORBIT_FINISH_RAD) {
        orbit_enter(b, ORBIT_BRAKE, now);
        return orbit_wheels(r,0,0);
    }
    v = fminf(b->params.circle_vmax, fmaxf(.10f, (ORBIT_TAU - b->angle) * .60f));
    v = fminf(v,b->v + dt*.85f);
    /* 朝内偏转以缩短过大的半径：向外偏离（d > radius）时允许更大内收角（0.32 rad）
     * 防止车头/车尾外飘出 90 cm 圈；向内靠近桩时限制外推角（0.24 rad）保持贴桩平滑。 */
    {
        float rad_err = 3.8f * (d - b->radius);
        float rad_corr = (rad_err > 0.0f) ? fminf(rad_err, .32f) : fmaxf(rad_err, -.24f);
        w = limit(v*cosf(err)/fmaxf(d, .05f) + 3.8f*(err + rad_corr), 2.1f);
    }
    w = b->w + limit(w - b->w, 5.5f * dt);
    return orbit_wheels(r, v, w);
}
#endif
