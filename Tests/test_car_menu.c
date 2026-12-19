#include "Menu_Task.h"
#include "Sudoku.h"
#include "Proto_Bluetooth.h"
#include "Drv_Lcd.h"
#include <assert.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static char rows[LCD_ROWS][LCD_LINE_BYTES];

/* 与 Drv_Lcd 的逻辑列规则一致：ASCII 1 列，UTF-8 汉字 2 列。 */
static unsigned display_columns(const char *s)
{
    unsigned n = 0;
    while (*s) {
        unsigned char c = (unsigned char)*s;
        if (c < 0x80U) { n++; s++; }
        else if ((c & 0xE0U) == 0xC0U) { n += 2; s += 2; }
        else if ((c & 0xF0U) == 0xE0U) { n += 2; s += 3; }
        else { n++; s++; }
    }
    return n;
}

void Lcd_Print(uint8_t row, UI_Style_Enum style, const char *fmt, ...)
{
    va_list args;
    int n;
    (void)style;
    assert(row < LCD_ROWS);
    va_start(args,fmt);
    n = vsnprintf(rows[row],sizeof rows[row],fmt,args);
    va_end(args);
    assert(n >= 0 && n < (int)sizeof rows[row]);
    assert(display_columns(rows[row]) <= LCD_COLS);
}

static MenuAction press(MenuState *m, Car_Core *c, unsigned key, StartCondition ready)
{
    Key_Event_Struct event = {(uint8_t)key,KEY_EVENT_PRESS};
    return Menu_Key(m,event,c,ready);
}

static void test_orbit_launch(void)
{
    Car_Core car;
    MenuState m;
    MenuView v = {0};
    uint8_t board[36] = {0};
    Key_Event_Struct repeat = {KEY_OK,KEY_EVENT_REPEAT};
    Car_Init(&car);
    Menu_Init(&m);
    assert(press(&m,&car,KEY_OK,START_READY) == MENU_IDLE);
    assert(press(&m,&car,KEY_OK,START_READY) == MENU_IDLE);
    assert(m.group == MENU_LAUNCH_CTRL && m.item[m.group] == LAUNCH_ITEM_START);
    assert(press(&m,&car,KEY_UP,START_READY) == MENU_IDLE);
    assert(m.item[m.group] == LAUNCH_ITEM_ORBIT_TEST);
    assert(press(&m,&car,KEY_OK,START_READY) == MENU_IDLE && m.depth == 2U);
    assert(Menu_Key(&m,repeat,&car,START_READY) == MENU_IDLE);
    assert(press(&m,&car,KEY_DOWN,START_READY) == MENU_IDLE);
    assert(Menu_GetRaceRpm(&m) == TRACK_DEFAULT_RPM);
    v.menu = m;
    v.vision_enabled = BOARD_VISION_ENABLE;
    v.vision_phase = VISION_HS_BOUND;
    for (unsigned i=0; i<LCD_ROWS; ++i) Menu_DrawRow(&v,i,board,0);
    assert(strstr(rows[1],"盲盒调试") && strstr(rows[2],"独立绕桩"));
    assert(strstr(rows[7],"Kp10.00 Ki0.80 Kd0.00"));
#if BOARD_VISION_ENABLE
    assert(strstr(rows[5],"启动盲盒调试"));
    assert(press(&m,&car,KEY_OK,START_MOVING) == MENU_IDLE && !m.race_armed);
    assert(press(&m,&car,KEY_OK,START_NO_SESSION) == MENU_IDLE);
    assert(Menu_PollArmed(&m,START_NO_FRAME) == MENU_IDLE && m.race_armed == MENU_ARM_ORBIT_TEST);
    v.menu = m;
    Menu_DrawRow(&v,8,board,0);
    assert(strstr(rows[8],"等待视觉握手"));
    /* 等待时取消优先于本拍就绪；取消和切页都不允许串发。 */
    assert(press(&m,&car,KEY_OK,START_READY) == MENU_IDLE && !m.race_armed);
    assert(press(&m,&car,KEY_OK,START_NO_SESSION) == MENU_IDLE);
    assert(press(&m,&car,KEY_BACK,START_NO_SESSION) == MENU_IDLE && m.depth == 2U && !m.race_armed);
    assert(press(&m,&car,KEY_OK,START_NO_SESSION) == MENU_IDLE);
    assert(press(&m,&car,KEY_UP,START_NO_SESSION) == MENU_IDLE && !m.race_armed);
    assert(press(&m,&car,KEY_OK,START_NO_SESSION) == MENU_IDLE);
    m.item[m.group] = LAUNCH_ITEM_START;
    assert(Menu_PollArmed(&m,START_READY) == MENU_IDLE && !m.race_armed);
    assert(press(&m,&car,KEY_OK,START_NO_SESSION) == MENU_IDLE);
    m.item[m.group] = LAUNCH_ITEM_ORBIT_TEST;
    assert(Menu_PollArmed(&m,START_READY) == MENU_IDLE && !m.race_armed);
    assert(press(&m,&car,KEY_OK,START_NO_SESSION) == MENU_IDLE);
    assert(Menu_PollArmed(&m,START_VISION_ERROR) == MENU_IDLE && !m.race_armed);
    assert(press(&m,&car,KEY_OK,START_NO_FRAME) == MENU_IDLE);
    assert(Menu_PollArmed(&m,START_READY) == MENU_LAUNCH_ORBIT_TEST);
    assert(m.item[m.group] == LAUNCH_ITEM_STATUS && !m.race_armed);
    assert(Menu_PollArmed(&m,START_READY) == MENU_IDLE);
    m.item[m.group] = LAUNCH_ITEM_ORBIT_TEST;
    assert(press(&m,&car,KEY_OK,START_READY) == MENU_LAUNCH_ORBIT_TEST);
    assert(m.item[m.group] == LAUNCH_ITEM_STATUS && !m.race_armed);
    assert(press(&m,&car,KEY_OK,START_READY) == MENU_IDLE && car.state == CAR_STOP);
    m.item[m.group] = LAUNCH_ITEM_START;
    assert(press(&m,&car,KEY_OK,START_READY) == MENU_LAUNCH);
#else
    assert(press(&m,&car,KEY_OK,START_NO_SESSION) == MENU_IDLE && !m.race_armed);
    assert(press(&m,&car,KEY_OK,START_READY) == MENU_IDLE && !m.race_armed);
#endif
    v.menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_STATUS;
    v.menu.race_armed = 0;
    v.orbit_test = v.launch_calibrating = 1;
    Menu_DrawRow(&v,0,board,0);
    Menu_DrawRow(&v,2,board,0);
    assert(strstr(rows[0],"盲盒调试") && strstr(rows[2],"校零"));
    v.launch_calibrating = 0;
    v.state = CAR_RUN;
    v.fresh = v.gyro_ok = 1;
    v.obs.element = VISION_ELEMENT_GREEN;
    v.obs.tag_id = 7U;
    v.obs.valid_mask = VISION_DISTANCE_VALID;
    v.obs.distance_m = 0.62f;
    v.obs.lateral_m = -0.03f;
    for (unsigned i=0; i<LCD_ROWS; ++i) Menu_DrawRow(&v,i,board,0);
    assert(strstr(rows[2],"62.0cm") && strstr(rows[2],"-3.0cm"));
    assert(strstr(rows[6],"等待寻桩") && !strstr(rows[5],"数独"));
    v.orbit_wait_yellow = 1;
    Menu_DrawRow(&v,6,board,0);
    assert(strstr(rows[6],"等待路障"));
    v.orbit_wait_yellow = 0;
    v.fresh = 0;
    v.state = CAR_STOP;
    v.orbit_stage = ORBIT_DONE;
    Menu_DrawRow(&v,2,board,0);
    Menu_DrawRow(&v,6,board,0);
    assert(!strstr(rows[2],"62.0cm") && strstr(rows[6],"完成"));
    v.orbit_stage = ORBIT_ABORT;
    v.fault = CAR_RACE_FAULT;
    v.race_fault_reason = TRACK_FAULT_ORBIT;
    Menu_DrawRow(&v,6,board,0);
    Menu_DrawRow(&v,8,board,0);
    assert(strstr(rows[6],"失败") && strstr(rows[8],"盲盒失败"));
}

/* 从已导航到的“盲盒开关”继续，验证盲盒速度环只修改本次通电的独立参数。 */
static void test_orbit_pid(MenuState m, Car_Core car)
{
    const unsigned initial[] = {1000U,80U,0U};
    const unsigned fine[] = {10U,1U,1U}, coarse[] = {50U,10U,10U};
    const char *const high_text[] = {"60.50","10.90","10.10"};
    const Key_Event_Struct up = {KEY_UP,KEY_EVENT_REPEAT}, down = {KEY_DOWN,KEY_EVENT_REPEAT};
    MenuView v = {0};
    uint8_t board[36] = {0};
    CarParams before, after;
    Menu_FillParams(&m,&car,&before);
    for (unsigned i=0; i<3; ++i) {
        press(&m,&car,KEY_DOWN,START_READY);
        assert(m.item[m.group] == SUDOKU_ITEM_ORBIT_KP + i);
        press(&m,&car,KEY_OK,START_READY);
        assert(m.depth == 2 && m.candidate == initial[i]);
        for (unsigned n=0; n<101; ++n) Menu_Key(&m,up,&car,START_READY);
        assert(m.candidate == initial[i] + 101U * coarse[i]);  /* 无上限 */
        v.menu = m;
        for (unsigned r=0; r<LCD_ROWS; ++r) Menu_DrawRow(&v,r,board,0);
        assert(strstr(rows[3],high_text[i]) && !strstr(rows[3],"cm"));
        assert(strstr(rows[4],"双轮速度环") && strstr(rows[5],"长按") && strstr(rows[7],"仅本次通电有效"));
        for (unsigned n=0; n<101; ++n) Menu_Key(&m,down,&car,START_READY);
        assert(m.candidate == initial[i]);
        press(&m,&car,KEY_UP,START_READY);
        press(&m,&car,KEY_BACK,START_READY);
        press(&m,&car,KEY_OK,START_READY);
        assert(m.candidate == initial[i]);
        press(&m,&car,KEY_UP,START_READY);
        assert(m.candidate == initial[i] + fine[i]);
        Menu_Key(&m,up,&car,START_READY);
        assert(m.candidate == initial[i] + fine[i] + coarse[i]);
        car.state = CAR_RUN;
        press(&m,&car,KEY_OK,START_READY);
        assert(m.orbit_pid_x100[i] == initial[i]);
        car.state = CAR_STOP;
        car.speed[1] = -2.0f;
        press(&m,&car,KEY_OK,START_MOVING);
        assert(m.orbit_pid_x100[i] == initial[i]);
        car.speed[1] = 0.0f;
        m.race_armed = MENU_ARM_ORBIT_TEST;
        press(&m,&car,KEY_OK,START_READY);
        assert(m.orbit_pid_x100[i] == initial[i]);
        m.race_armed = 0;
        assert(press(&m,&car,KEY_OK,START_READY) == MENU_IDLE);
        assert(m.orbit_pid_x100[i] == initial[i] + fine[i] + coarse[i]);
        press(&m,&car,KEY_BACK,START_READY);
    }
    /* 盲盒可调运行参数：可编辑并应用到菜单快照，仅本次通电有效。 */
    {
        MenuState tm;
        Car_Core tc;
        OrbitParams op, def;
        Menu_Init(&tm);
        Car_Init(&tc);
        Orbit_ParamsDefaults(&def);
        Menu_GetOrbitParams(&tm, &op);
        assert(fabsf(op.trigger_dist_m - def.trigger_dist_m) < 1e-4f &&
               fabsf(op.lock_m - def.lock_m) < 1e-4f &&
               fabsf(op.stop_m - def.stop_m) < 1e-4f &&
               fabsf(op.pivot_rad - def.pivot_rad) < 1e-4f &&
               fabsf(op.approach_vmax - def.approach_vmax) < 1e-4f &&
               fabsf(op.approach_steer_gain - def.approach_steer_gain) < 1e-4f &&
               fabsf(op.approach_brake_gain - def.approach_brake_gain) < 1e-4f &&
               fabsf(op.circle_vmax - def.circle_vmax) < 1e-4f &&
               fabsf(op.center_right_shift_m - 0.05f) < 1e-4f &&
               op.still_ms == ORBIT_STILL_MS_DEFAULT);
        tm.depth = 1; tm.group = MENU_SUDOKU_CFG;
        tm.item[MENU_SUDOKU_CFG] = SUDOKU_ITEM_ORBIT_STOP;
        press(&tm,&tc,KEY_OK,START_READY);
        assert(tm.depth == 2 && tm.candidate == 305);
        press(&tm,&tc,KEY_UP,START_READY);          /* +0.5 cm */
        Menu_GetOrbitParams(&tm, &op);
        assert(fabsf(op.stop_m - def.stop_m) < 1e-6f); /* 未按 OK 不生效 */
        press(&tm,&tc,KEY_OK,START_READY);
        assert(tm.orbit_tune[ORBIT_TUNE_STOP] == 310);
        Menu_GetOrbitParams(&tm, &op);
        assert(fabsf(op.stop_m - 0.310f) < 1e-6f);
        Menu_Init(&tm);
        assert(tm.orbit_tune[ORBIT_TUNE_STOP] == 305);
        /* 圆心右移允许改到 0 cm 且按 OK 后不会回弹回默认值 5 cm。 */
        tm.depth = 1; tm.group = MENU_SUDOKU_CFG;
        tm.item[MENU_SUDOKU_CFG] = SUDOKU_ITEM_ORBIT_CENTER_RIGHT;
        press(&tm,&tc,KEY_OK,START_READY);
        assert(tm.depth == 2 && tm.candidate == ORBIT_CENTER_RIGHT_SHIFT_CM_DEFAULT);
        for (int k = 0; k < 5; ++k) press(&tm,&tc,KEY_DOWN,START_READY);
        assert(tm.candidate == 0);
        press(&tm,&tc,KEY_OK,START_READY);
        assert(tm.orbit_tune[ORBIT_TUNE_CENTER_RIGHT] == 0);
        Menu_GetOrbitParams(&tm, &op);
        assert(fabsf(op.center_right_shift_m) < 1e-6f);
        press(&tm,&tc,KEY_OK,START_READY);
        assert(tm.candidate == 0);
        press(&tm,&tc,KEY_BACK,START_READY);
        tm.depth = 1; tm.group = MENU_SUDOKU_CFG;
        tm.item[MENU_SUDOKU_CFG] = SUDOKU_ITEM_ORBIT_STILL;
        press(&tm,&tc,KEY_OK,START_READY);
        press(&tm,&tc,KEY_UP,START_READY);
        tc.state = CAR_RUN;
        press(&tm,&tc,KEY_OK,START_READY);
        assert(tm.orbit_tune[ORBIT_TUNE_STILL] == ORBIT_STILL_MS_DEFAULT);
        tc.state = CAR_STOP;
        tm.race_armed = MENU_ARM_ORBIT_TEST;
        press(&tm,&tc,KEY_OK,START_READY);
        assert(tm.orbit_tune[ORBIT_TUNE_STILL] == ORBIT_STILL_MS_DEFAULT);
        tm.race_armed = 0;
        press(&tm,&tc,KEY_OK,START_READY);
        assert(tm.orbit_tune[ORBIT_TUNE_STILL] == ORBIT_STILL_MS_DEFAULT + 50U);
        /* 菜单值不再受旧范围限制（超出原 25..45 cm、0..50 均可应用）。 */
        tm.depth = 1; tm.group = MENU_SUDOKU_CFG;
        tm.item[MENU_SUDOKU_CFG] = SUDOKU_ITEM_ORBIT_STOP;
        press(&tm,&tc,KEY_OK,START_READY);
        for (unsigned n = 0; n < 100; ++n) Menu_Key(&tm,up,&tc,START_READY);
        press(&tm,&tc,KEY_OK,START_READY);
        assert(tm.orbit_tune[ORBIT_TUNE_STOP] == 305U + 100U * 20U);
        tm.depth = 1; tm.group = MENU_SUDOKU_CFG;
        tm.item[MENU_SUDOKU_CFG] = SUDOKU_ITEM_ORBIT_KP;
        press(&tm,&tc,KEY_OK,START_READY);
        for (unsigned n = 0; n < 100; ++n) Menu_Key(&tm,up,&tc,START_READY);
        press(&tm,&tc,KEY_OK,START_READY);
        assert(tm.orbit_pid_x100[0] == 1000U + 100U * 50U);
    }
    for (unsigned n = 0; n < ORBIT_TUNE_COUNT; ++n) {
        press(&m,&car,KEY_DOWN,START_READY);
        assert(m.item[m.group] == SUDOKU_ITEM_ORBIT_TRIGGER_DIST + n);
    }
    press(&m,&car,KEY_DOWN,START_READY);
    assert(m.item[m.group] == SUDOKU_ITEM_SAVE);
    Menu_FillParams(&m,&car,&after);
    assert(CarParams_Equal(&before,&after));
    assert(m.sudoku_yaw_kp_x100 == TRACK_SUDOKU_YAW_KP_DEFAULT_X100 + 10U);
    assert(m.sudoku_yaw_ki_x100 == TRACK_SUDOKU_YAW_KI_DEFAULT_X100 + 1U);
    assert(m.sudoku_gyro_kd_x100 == TRACK_SUDOKU_GYRO_KD_DEFAULT_X100 + 100U);
    Menu_LoadParams(&m,&before);
    for (unsigned i=0; i<3; ++i) assert(m.orbit_pid_x100[i] == initial[i] + fine[i] + coarse[i]);
    Menu_Init(&m);
    for (unsigned i=0; i<3; ++i) assert(m.orbit_pid_x100[i] == initial[i]);
}

int main(void)
{
    Car_Core car;
    MenuState menu = {0};
    MenuRoadConfirm confirm = {0};
    CarVisionObservation road = {0};
    VisionHandshake hs = {0};
    MenuView view = {0};
    uint8_t board[36] = {0};
    unsigned row, group, item;
    float before;
    test_orbit_launch();
    Car_Init(&car);
    /* PID submenu must offer a fourth entry for explicit persistent saving. */
    menu.depth = 1;
    menu.group = MENU_LEFT_PID;
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.item[MENU_LEFT_PID] == 3);
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE);
    assert(menu.depth == 2);
    {
        Key_Event_Struct repeat = {KEY_OK,KEY_EVENT_REPEAT};
        assert(Menu_Key(&menu,repeat,&car,START_READY)==MENU_IDLE);
    }
    car.speed[0]=3;
    assert(press(&menu,&car,KEY_OK,START_READY)==MENU_IDLE);
    car.speed[0]=0;
    car.state=CAR_RUN;
    assert(press(&menu,&car,KEY_OK,START_READY)==MENU_IDLE);
    car.state=CAR_STOP;
    assert(press(&menu,&car,KEY_OK,START_RESULT)==MENU_IDLE);
    assert(press(&menu,&car,KEY_OK,START_READY)==MENU_SAVE_PARAMS);
    assert(menu.params_status==PARAMS_BUSY);
    assert(press(&menu,&car,KEY_OK,START_READY)==MENU_IDLE);
    memset(&menu,0,sizeof menu);
    memset(&confirm,0,sizeof confirm);
    road.session = 12;
    road.valid_mask = VISION_CURVATURE_VALID;
    road.confidence = 0.9f;
    hs.enabled = BOARD_VISION_ENABLE;
    hs.link_alive = 1U;
    hs.session_valid = 1U;
    hs.fresh = 1U;
    hs.reject = VISION_REJECT_NONE;
    hs.phase = VISION_HS_BOUND;
    /* 握手阶段判定顺序：关闭 > 离线 > 协议错误 > 未握手 > 无新帧 > 已绑定。 */
    assert(VisionHs_Phase(0,1,1,1,VISION_REJECT_NONE) == VISION_HS_OFF);
    assert(VisionHs_Phase(1,0,0,0,VISION_REJECT_NONE) == VISION_HS_OFFLINE);
    assert(VisionHs_Phase(1,1,1,1,VISION_REJECT_PAYLOAD) == VISION_HS_ERROR);
    assert(VisionHs_Phase(1,1,0,0,VISION_REJECT_NONE) == VISION_HS_WAIT_HELLO);
    assert(VisionHs_Phase(1,1,1,0,VISION_REJECT_NONE) == VISION_HS_STALE);
    assert(VisionHs_Phase(1,1,1,1,VISION_REJECT_NONE) == VISION_HS_BOUND);
#if BOARD_VISION_ENABLE
    /* 简化发车条件：视觉握手 BOUND 就 READY，不再看道路/曲率/元素/会话/帧数。 */
    road.session = 0U;
    road.valid_mask = 0U;
    road.confidence = 0.0f;
    road.element = VISION_ELEMENT_CROSS;
    road.sequence = 0U;
    road.received_ms = 10U;
    assert(Menu_StartCondition(&confirm,&car,1,0,&hs,&road,11) == START_READY);
    for (unsigned i = 0; i < 3; ++i)
        assert(Menu_StartCondition(&confirm,&car,1,0,&hs,&road,11) == START_READY);
    assert(Menu_StartCondition(&confirm,&car,1,0,&hs,NULL,11) == START_READY);

    /* 非视觉条件仍然拦截。 */
    assert(Menu_StartCondition(&confirm,&car,0,0,&hs,&road,11) == START_MOVING);
    assert(Menu_StartCondition(&confirm,&car,1,1,&hs,&road,11) == START_RESULT);
    {
        uint8_t saved_state = car.state;
        car.state = CAR_RUN;
        assert(Menu_StartCondition(&confirm,&car,1,0,&hs,&road,11) == START_STOP_FIRST);
        car.state = saved_state;
    }
    hs.phase = VISION_HS_STALE; hs.session_valid = 1U; hs.fresh = 0U;
    assert(Menu_StartCondition(&confirm,&car,1,0,&hs,&road,11) == START_NO_FRAME);
    hs.phase = VISION_HS_WAIT_HELLO; hs.session_valid = 0U; hs.fresh = 0U;
    assert(Menu_StartCondition(&confirm,&car,1,0,&hs,&road,11) == START_NO_SESSION);
    hs.phase = VISION_HS_ERROR; hs.reject = VISION_REJECT_PAYLOAD;
    assert(Menu_StartCondition(&confirm,&car,1,0,&hs,&road,11) == START_VISION_ERROR);
    hs.phase = VISION_HS_OFFLINE; hs.session_valid = 0U;
    assert(Menu_StartCondition(&confirm,&car,1,0,&hs,&road,11) == START_NO_SESSION);
    hs.phase = VISION_HS_OFFLINE; hs.session_valid = 1U;
    assert(Menu_StartCondition(&confirm,&car,1,0,&hs,&road,11) == START_NO_FRAME);
    hs.phase = VISION_HS_OFF; hs.enabled = 0U;
    assert(Menu_StartCondition(&confirm,&car,1,0,&hs,&road,11) == START_NO_VISION);
    /* 恢复 BOUND，后续发车/预备用例继续使用。 */
    hs.enabled = BOARD_VISION_ENABLE;
    hs.session_valid = 1U; hs.fresh = 1U; hs.reject = VISION_REJECT_NONE;
    hs.phase = VISION_HS_BOUND;
#else
    assert(Menu_StartCondition(&confirm,&car,1,0,&hs,&road,11) == START_NO_VISION);
    assert(Menu_StartCondition(&confirm,&car,0,0,&hs,&road,11) == START_MOVING);
    assert(Menu_StartCondition(&confirm,&car,1,1,&hs,&road,11) == START_RESULT);
#endif

    /* Entering menu levels must never start a motor. Long OK cannot launch.
     * Path: main -> 发车页 -> 发车控制 -> 发车启动 (depth=2). */
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 1 && menu.group == MENU_RACE);
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 1 && menu.group == MENU_LAUNCH_CTRL && menu.parent == MENU_RACE);
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 2 && menu.group == MENU_LAUNCH_CTRL && menu.item[MENU_LAUNCH_CTRL] == LAUNCH_ITEM_START);
    {
        Key_Event_Struct repeat = {KEY_OK,KEY_EVENT_REPEAT};
        assert(Menu_Key(&menu,repeat,&car,START_READY) == MENU_IDLE);
    }
    assert(press(&menu,&car,KEY_OK,START_NO_ROAD) == MENU_IDLE && car.state == CAR_STOP);
#if BOARD_VISION_ENABLE
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_LAUNCH);
    assert(menu.item[MENU_LAUNCH_CTRL] == LAUNCH_ITEM_STATUS);
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE);
    assert(Car_StartRace(&car));
    assert(Menu_StartCondition(&confirm,&car,1,0,&hs,&road,11) == START_STOP_FIRST);
    Car_LocalStop(&car);
#else
    /* 视觉关闭时发车页只能给出 FB_INVALID，绝不能返回 MENU_LAUNCH。 */
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE);
    assert(menu.item[MENU_LAUNCH_CTRL] == LAUNCH_ITEM_START && menu.race_armed == 0U);
    assert(menu.feedback != 0U);
#endif

    /* 发车页 -> 发车控制：可直接调节第 1/2 圈轮速与预瞄距离并写 Flash，与调参页共享单一数据源。 */
    Menu_Init(&menu);
    press(&menu,&car,KEY_OK,START_READY);          /* 进入发车页 */
    press(&menu,&car,KEY_OK,START_READY);          /* 进入发车控制 */
    assert(menu.group == MENU_LAUNCH_CTRL && menu.depth == 1 && menu.nav_sp == 1);
    press(&menu,&car,KEY_DOWN,START_READY);        /* 比赛状态 (1) */
    press(&menu,&car,KEY_DOWN,START_READY);        /* 一圈轮速 (2) */
    assert(menu.item[MENU_LAUNCH_CTRL] == LAUNCH_ITEM_LAP1_RPM);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.depth == 2 && menu.candidate == TRACK_DEFAULT_RPM);
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == TRACK_DEFAULT_RPM + TRACK_RPM_STEP_FINE);
    {
        Key_Event_Struct repeat = {KEY_UP,KEY_EVENT_REPEAT};
        assert(Menu_Key(&menu,repeat,&car,START_READY) == MENU_IDLE);
    }
    assert(menu.candidate == TRACK_DEFAULT_RPM + TRACK_RPM_STEP_FINE + TRACK_RPM_STEP_COARSE);
    press(&menu,&car,KEY_BACK,START_READY);
    assert(menu.depth == 1 && Menu_GetRaceRpm(&menu) == TRACK_DEFAULT_RPM);
    press(&menu,&car,KEY_OK,START_READY);
    {
        Key_Event_Struct repeat = {KEY_DOWN,KEY_EVENT_REPEAT};
        assert(Menu_Key(&menu,repeat,&car,START_READY) == MENU_IDLE);
    }
    press(&menu,&car,KEY_OK,START_READY);
    assert(Menu_GetRaceRpm(&menu) == TRACK_DEFAULT_RPM - TRACK_RPM_STEP_COARSE);
    /* 运行中不能应用转速。 */
    assert(Car_StartRace(&car));
    press(&menu,&car,KEY_UP,START_STOP_FIRST);
    press(&menu,&car,KEY_OK,START_STOP_FIRST);
    assert(Menu_GetRaceRpm(&menu) == TRACK_DEFAULT_RPM - TRACK_RPM_STEP_COARSE);
    Car_LocalStop(&car);
    press(&menu,&car,KEY_BACK,START_READY);
    /* 发车控制页直接调一圈预瞄 / 二圈轮速 / 二圈预瞄 */
    press(&menu,&car,KEY_DOWN,START_READY);        /* 一圈预瞄距离 */
    assert(menu.item[MENU_LAUNCH_CTRL] == LAUNCH_ITEM_LAP1_LA);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == TRACK_LAP1_LOOKAHEAD_DEFAULT_PX);
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);        /* 二圈轮速 */
    assert(menu.item[MENU_LAUNCH_CTRL] == LAUNCH_ITEM_LAP2_RPM);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == TRACK_DEFAULT_LAP2_RPM);
    press(&menu,&car,KEY_DOWN,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);        /* 二圈预瞄距离 */
    assert(menu.item[MENU_LAUNCH_CTRL] == LAUNCH_ITEM_LAP2_LA);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == TRACK_LAP2_LOOKAHEAD_DEFAULT_PX);
    press(&menu,&car,KEY_DOWN,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    {
        TrackLapProfile lp;
        Menu_GetLapProfile(&menu, &lp);
        assert(lp.lap1_lookahead_px == TRACK_LAP1_LOOKAHEAD_DEFAULT_PX + TRACK_LOOKAHEAD_STEP_FINE);
        assert(lp.lap2_rpm == TRACK_DEFAULT_LAP2_RPM - TRACK_RPM_STEP_FINE);
        assert(lp.lap2_lookahead_px == TRACK_LAP2_LOOKAHEAD_DEFAULT_PX - TRACK_LOOKAHEAD_STEP_FINE);
    }
    press(&menu,&car,KEY_BACK,START_READY);
    {
        CarParams saved;
        assert(LAUNCH_ITEM_SAVE == 16 && LAUNCH_ITEM_COUNT == 18);
        press(&menu,&car,KEY_DOWN,START_READY);
        assert(menu.item[MENU_LAUNCH_CTRL] == LAUNCH_ITEM_LAP1_RING_RPM);
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_UP,START_READY);
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY);
        press(&menu,&car,KEY_DOWN,START_READY);
        assert(menu.item[MENU_LAUNCH_CTRL] == LAUNCH_ITEM_LAP2_RING_RPM);
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_DOWN,START_READY);
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY);
        assert(menu.ring.rpm == 450U + TRACK_RPM_STEP_FINE);
        assert(menu.ring_lap2.rpm == 420U - TRACK_RPM_STEP_FINE);
        press(&menu,&car,KEY_DOWN,START_READY);
        assert(menu.item[MENU_LAUNCH_CTRL] == LAUNCH_ITEM_SUDOKU_RPM);
        press(&menu,&car,KEY_OK,START_READY);
        assert(menu.candidate == TRACK_SUDOKU_SPEED_RPM);
        press(&menu,&car,KEY_UP,START_READY);
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY);
        assert(menu.lap.sudoku_rpm == TRACK_SUDOKU_SPEED_RPM + TRACK_RPM_STEP_FINE);
        for (int item = LAUNCH_ITEM_YELLOW_RPM; item <= LAUNCH_ITEM_SAVE; ++item) {
            press(&menu,&car,KEY_DOWN,START_READY);
            assert(menu.item[MENU_LAUNCH_CTRL] == item);
        }
        press(&menu,&car,KEY_OK,START_READY);
        assert(press(&menu,&car,KEY_OK,START_READY) == MENU_SAVE_PARAMS);
        Menu_FillParams(&menu, &car, &saved);
        assert(saved.lap.lap1_ring_rpm == menu.ring.rpm && saved.ring_lap[0].rpm == menu.ring.rpm);
        assert(saved.lap.lap2_ring_rpm == menu.ring_lap2.rpm && saved.ring_lap[1].rpm == menu.ring_lap2.rpm);
        assert(saved.lap.sudoku_rpm == TRACK_SUDOKU_SPEED_RPM + TRACK_RPM_STEP_FINE);
        menu.params_status = PARAMS_SAVED;
        press(&menu,&car,KEY_BACK,START_READY);
    }
    press(&menu,&car,KEY_BACK,START_READY);        /* 返回发车页 */
    assert(menu.depth == 1 && menu.group == MENU_RACE && menu.nav_sp == 0);

    /* 调参页 -> 第二圈 -> 环岛 / 数独 独立参数验证（含多级返回栈）。 */
    Menu_Init(&menu);
    press(&menu,&car,KEY_DOWN,START_READY);        /* 顶层：调参页 */
    assert(menu.group == MENU_TUNE);
    press(&menu,&car,KEY_OK,START_READY);          /* 调参页：第一圈(0) / 第二圈(1) */
    press(&menu,&car,KEY_DOWN,START_READY);        /* 第二圈 */
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.group == MENU_TUNE_LAP2 && menu.depth == 1 && menu.nav_sp == 1);
    press(&menu,&car,KEY_UP,START_READY);          /* 环形链表上一项 = 数独(2) */
    assert(menu.item[MENU_TUNE_LAP2] == TUNE_LAP2_ITEM_SUDOKU);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.group == MENU_SUDOKU_CFG && menu.depth == 1 && menu.nav_sp == 2);
    press(&menu,&car,KEY_OK,START_READY);          /* 数独轮速 */
    assert(menu.depth == 2 && menu.candidate == TRACK_SUDOKU_SPEED_RPM);
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);        /* 数独预瞄距离 */
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == TRACK_SUDOKU_LOOKAHEAD_PX);
    press(&menu,&car,KEY_DOWN,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    {
        TrackLapProfile lp;
        Menu_GetLapProfile(&menu, &lp);
        assert(lp.sudoku_rpm == TRACK_SUDOKU_SPEED_RPM + TRACK_RPM_STEP_FINE);
        assert(lp.sudoku_lookahead_px == TRACK_SUDOKU_LOOKAHEAD_PX - TRACK_LOOKAHEAD_STEP_FINE);
    }
    /* 屏幕预瞄去掉 50..220 限幅：可向下直调到 <50 (直至 1 px)，向上直调到 >220 (直至 500 px)。 */
    {
        int step_i;
        TrackLapProfile lp;
        Key_Event_Struct rep_dn = {KEY_DOWN, KEY_EVENT_REPEAT};
        Key_Event_Struct rep_up = {KEY_UP, KEY_EVENT_REPEAT};
        for (step_i = 0; step_i < 12; step_i++) {
            assert(Menu_Key(&menu, rep_dn, &car, START_READY) == MENU_IDLE);
        }
        press(&menu, &car, KEY_OK, START_READY);
        Menu_GetLapProfile(&menu, &lp);
        assert(lp.sudoku_lookahead_px == TRACK_LOOKAHEAD_MIN_PX);
        assert(lp.sudoku_lookahead_px < 50U);
        press(&menu, &car, KEY_UP, START_READY);
        press(&menu, &car, KEY_OK, START_READY);
        Menu_GetLapProfile(&menu, &lp);
        assert(lp.sudoku_lookahead_px == TRACK_LOOKAHEAD_STEP_FINE);
        for (step_i = 0; step_i < 35; step_i++) {
            assert(Menu_Key(&menu, rep_up, &car, START_READY) == MENU_IDLE);
        }
        press(&menu, &car, KEY_OK, START_READY);
        Menu_GetLapProfile(&menu, &lp);
        assert(lp.sudoku_lookahead_px > 220U);
        assert(lp.sudoku_lookahead_px <= TRACK_LOOKAHEAD_MAX_PX);
    }
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);        /* 数独后退距离 */
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == TRACK_SUDOKU_ENTRY_BACK_DEFAULT_CM);
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == TRACK_SUDOKU_ENTRY_BACK_DEFAULT_CM + TRACK_SUDOKU_ENTRY_BACK_STEP_CM);
    press(&menu,&car,KEY_OK,START_READY);
    {
        TrackLapProfile lp;
        Menu_GetLapProfile(&menu, &lp);
        assert(lp.sudoku_entry_back_cm == TRACK_SUDOKU_ENTRY_BACK_DEFAULT_CM + TRACK_SUDOKU_ENTRY_BACK_STEP_CM);
    }
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);        /* 数独角 Kp */
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == TRACK_SUDOKU_YAW_KP_DEFAULT_X100);
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);        /* 数独角 Ki */
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == TRACK_SUDOKU_YAW_KI_DEFAULT_X100);
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);        /* 数独阻尼 Kd */
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == TRACK_SUDOKU_GYRO_KD_DEFAULT_X100);
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    {
        uint32_t kp_x100, kd_x100;
        uint16_t ki_x100;
        Menu_GetSudokuPid(&menu, &kp_x100, &ki_x100, &kd_x100);
        assert(kp_x100 == TRACK_SUDOKU_YAW_KP_DEFAULT_X100 + 10U);
        assert(ki_x100 == TRACK_SUDOKU_YAW_KI_DEFAULT_X100 + 1U);
        assert(kd_x100 == TRACK_SUDOKU_GYRO_KD_DEFAULT_X100 + 100U);
    }
    press(&menu,&car,KEY_BACK,START_READY);
    assert(menu.sudoku_stop_cm == 35 && menu.orbit_radius_cm == 21 && menu.orbit_enable == 1);
    press(&menu,&car,KEY_DOWN,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == 35);
    for (int i=0; i<12; ++i) press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == 65);
    for (int i=0; i<12; ++i) press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.candidate == 15);
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.sudoku_stop_cm == 20);
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == 21);
    for (int i=0; i<12; ++i) press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == 33);                  /* 绕桩半径不再限制在 21..25 */
    for (int i=0; i<12; ++i) press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.candidate == 21);
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.orbit_radius_cm == 22);
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.orbit_enable == 0);
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_BACK,START_READY);
    assert(menu.orbit_enable == 0);
    test_orbit_pid(menu,car);
    press(&menu,&car,KEY_BACK,START_READY);        /* 返回第二圈 */
    assert(menu.group == MENU_TUNE_LAP2 && menu.item[MENU_TUNE_LAP2] == TUNE_LAP2_ITEM_SUDOKU);
    press(&menu,&car,KEY_UP,START_READY);          /* 第二圈 -> 环岛 */
    assert(menu.item[MENU_TUNE_LAP2] == TUNE_LAP2_ITEM_RING);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.group == MENU_LAP2_RING && menu.nav_sp == 2);
    press(&menu,&car,KEY_OK,START_READY);          /* 二圈环岛轮速 */
    assert(menu.candidate == TRACK_RING_LAP2_DEFAULT_RPM);
    press(&menu,&car,KEY_DOWN,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);        /* 二圈环岛预瞄 */
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == TRACK_LAP2_RING_LOOKAHEAD_PX);
    press(&menu,&car,KEY_DOWN,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    {
        TrackLapProfile lp;
        Menu_GetLapProfile(&menu, &lp);
        assert(lp.lap2_ring_rpm == TRACK_RING_LAP2_DEFAULT_RPM - TRACK_RPM_STEP_FINE);
        assert(lp.lap2_ring_lookahead_px == TRACK_LAP2_RING_LOOKAHEAD_PX - TRACK_LOOKAHEAD_STEP_FINE);
        assert(lp.lap1_ring_rpm == TRACK_RING_DEFAULT_RPM); /* 一/二圈环岛完全独立 */
        assert(lp.lap1_ring_lookahead_px == TRACK_LAP1_RING_LOOKAHEAD_PX);
    }

    /* 发车页 -> 发车控制 -> 发车启动：直接调速 + 预备自动发车。 */
    Menu_Init(&menu);
    press(&menu,&car,KEY_OK,START_READY);          /* 发车页 */
    press(&menu,&car,KEY_OK,START_READY);          /* 发车控制 */
    press(&menu,&car,KEY_OK,START_READY);          /* 发车启动 (depth=2) */
    press(&menu,&car,KEY_DOWN,START_NO_VISION);
    assert(Menu_GetRaceRpm(&menu) == TRACK_DEFAULT_RPM - TRACK_RPM_STEP_FINE);
    menu.race_rpm = TRACK_MIN_RPM;
    press(&menu,&car,KEY_DOWN,START_NO_VISION);
    assert(Menu_GetRaceRpm(&menu) == TRACK_MIN_RPM);
    menu.race_rpm = TRACK_MAX_RPM;
    press(&menu,&car,KEY_UP,START_NO_VISION);
    assert(Menu_GetRaceRpm(&menu) == TRACK_MAX_RPM);
    menu.race_rpm = 120U;
#if BOARD_VISION_ENABLE
    assert(press(&menu,&car,KEY_OK,START_NO_VISION) == MENU_IDLE && menu.race_armed == 1U);
    assert(Menu_PollArmed(&menu,START_NO_ROAD) == MENU_IDLE && menu.race_armed == 1U);
    assert(Menu_PollArmed(&menu,START_NO_FRAME) == MENU_IDLE && menu.race_armed == 1U);
    assert(Menu_PollArmed(&menu,START_VISION_ERROR) == MENU_IDLE && menu.race_armed == 0U);
    assert(press(&menu,&car,KEY_OK,START_VISION_ERROR) == MENU_IDLE &&
           menu.race_armed == 0U && menu.feedback != 0U);
    assert(press(&menu,&car,KEY_OK,START_NO_SESSION) == MENU_IDLE && menu.race_armed == 1U);
    memset(&confirm,0,sizeof confirm);
    road.element = VISION_ELEMENT_NONE;
    road.valid_mask = VISION_CURVATURE_VALID;
    road.confidence = 0.9f;
    road.session = 12U;
    for (unsigned i = 1; i <= 3; ++i) {
        StartCondition state;
        ++road.sequence;
        road.received_ms += 40U;
        state = Menu_StartCondition(&confirm,&car,1,0,&hs,&road,11);
        assert(Menu_PollArmed(&menu,state) == (i == 1 ? MENU_LAUNCH : MENU_IDLE));
    }
    assert(menu.race_armed == 0U && menu.item[MENU_LAUNCH_CTRL] == LAUNCH_ITEM_STATUS && Menu_GetRaceRpm(&menu) == 120U);
    menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_START;
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_LAUNCH);
    assert(menu.item[MENU_LAUNCH_CTRL] == LAUNCH_ITEM_STATUS);
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE);
    assert(Car_StartRace(&car));
    Car_LocalStop(&car);
#else
    assert(press(&menu,&car,KEY_OK,START_NO_VISION) == MENU_IDLE && menu.race_armed == 0U);
#endif

    memset(&menu,0,sizeof menu);
    /* 顶层组环形链表（3 项）：发车页 -> 传感器监控 -> 调参页 -> 发车页。 */
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.group == MENU_SENSORS);
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.group == MENU_TUNE);
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.group == MENU_RACE);
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.group == MENU_TUNE);

    /* 调参页 -> 第一圈 -> 常态 -> 双轮速度环 -> Kp；BACK 逐层精准弹栈。 */
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 1 && menu.group == MENU_TUNE);
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 1 && menu.group == MENU_TUNE_LAP1);
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 1 && menu.group == MENU_LAP1_NORMAL);
    press(&menu,&car,KEY_DOWN,START_READY);        /* 一圈预瞄距离 (1) */
    press(&menu,&car,KEY_DOWN,START_READY);        /* 双轮速度环 (2) */
    assert(menu.item[MENU_LAP1_NORMAL] == NORMAL_ITEM_SPEED_PID);
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 1);
    assert(menu.group == MENU_LEFT_PID && menu.parent == MENU_LAP1_NORMAL && menu.nav_sp == 3);
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 2);
    assert(menu.group == MENU_LEFT_PID && menu.item[MENU_LEFT_PID] == 0);
    before = car.pid_speed[0].kp;
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_BACK,START_READY);
    assert(car.pid_speed[0].kp == before); /* cancellation preserves gains */
    assert(menu.depth == 1 && menu.group == MENU_LEFT_PID);
    /* Kp：单按 0.10、连发 0.50；BACK 仍丢弃候选值。 */
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == (unsigned)(before*100.0f+0.5f));
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == (unsigned)(before*100.0f+0.5f) + 10U);
    {
        Key_Event_Struct repeat = {KEY_UP,KEY_EVENT_REPEAT};
        assert(Menu_Key(&menu,repeat,&car,START_READY) == MENU_IDLE);
    }
    assert(menu.candidate == (unsigned)(before*100.0f+0.5f) + 60U);
    press(&menu,&car,KEY_BACK,START_READY);
    assert(car.pid_speed[0].kp == before);
    assert(menu.depth == 1 && menu.group == MENU_LEFT_PID);
    press(&menu,&car,KEY_OK,START_READY);
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    /* 左右轮速度环 PID 已合并：修改 Kp 必须同时同步写入左右两轮。 */
    assert(fabsf(car.pid_speed[0].kp-before-0.10f) < 0.0001f);
    assert(fabsf(car.pid_speed[1].kp-car.pid_speed[0].kp) < 0.0001f);
    before = car.pid_speed[0].kp;
    assert(Car_StartRace(&car));
    press(&menu,&car,KEY_UP,START_STOP_FIRST);
    press(&menu,&car,KEY_OK,START_STOP_FIRST);
    assert(car.pid_speed[0].kp == before);
    Car_LocalStop(&car);

    /* Ki：保持单按 0.01、连发 0.10。 */
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.depth == 1 && menu.group == MENU_LEFT_PID && menu.item[MENU_LEFT_PID] == 1);
    press(&menu,&car,KEY_OK,START_READY);
    {
        float ki_before = car.pid_speed[0].ki;
        unsigned base = (unsigned)(ki_before*100.0f+0.5f);
        assert(menu.candidate == base);
        press(&menu,&car,KEY_UP,START_READY);
        assert(menu.candidate == base + 1U);
        {
            Key_Event_Struct repeat = {KEY_UP,KEY_EVENT_REPEAT};
            assert(Menu_Key(&menu,repeat,&car,START_READY) == MENU_IDLE);
        }
        assert(menu.candidate == base + 11U);
        press(&menu,&car,KEY_BACK,START_READY);
        assert(car.pid_speed[0].ki == ki_before);
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_UP,START_READY);
        press(&menu,&car,KEY_OK,START_READY);
        assert(fabsf(car.pid_speed[0].ki-ki_before-0.01f) < 0.0001f);
        assert(fabsf(car.pid_speed[1].ki-car.pid_speed[0].ki) < 0.0001f);
    }

    /* 子页 BACK 链：双轮速度环 -> 一圈常态 -> 角速度环 -> 航向与横向环。 */
    press(&menu,&car,KEY_BACK,START_READY);
    assert(menu.depth == 1 && menu.group == MENU_LEFT_PID);
    press(&menu,&car,KEY_BACK,START_READY);
    assert(menu.depth == 1 && menu.group == MENU_LAP1_NORMAL && menu.item[MENU_LAP1_NORMAL] == NORMAL_ITEM_SPEED_PID);

    /* 一圈常态 -> 角速度环：开关、Kp、Ki、Kd 都能写进 Car_Core / menu.nav。 */
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.item[MENU_LAP1_NORMAL] == NORMAL_ITEM_YAW);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.group == MENU_YAW && menu.depth == 1 && menu.parent == MENU_LAP1_NORMAL);
    assert(menu.item[MENU_YAW] == YAW_ITEM_ENABLE);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.depth == 2 && menu.candidate == 1);
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.candidate == 0);
    press(&menu,&car,KEY_OK,START_READY);
    assert(car.yaw_configured == 1U && car.yaw_enable == 0U);
    assert(fabsf(car.yaw_kp - TRACK_YAW_KP) < 0.0001f);
    assert(fabsf(car.yaw_ki - TRACK_YAW_KI) < 0.0001f);
    press(&menu,&car,KEY_BACK,START_READY);
    assert(menu.depth == 1 && menu.group == MENU_YAW);
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.item[MENU_YAW] == YAW_ITEM_KP);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.depth == 2 && menu.candidate == (unsigned)(TRACK_YAW_KP*100.0f+0.5f));
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    assert(fabsf(car.yaw_kp - (TRACK_YAW_KP + 0.10f)) < 0.0001f);
    assert(car.yaw_enable == 0U);                    /* 改 Kp 不清开关 */
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.item[MENU_YAW] == YAW_ITEM_KI);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == (unsigned)(TRACK_YAW_KI*100.0f+0.5f));
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    assert(fabsf(car.yaw_ki - (TRACK_YAW_KI + 0.01f)) < 0.0001f);

    /* 角速度环第 4 项：微分阻尼 Kd（默认 10.00 -> 1000），BACK 丢弃，OK 应用到 menu.nav。 */
    {
        const unsigned kd_def = (unsigned)(TRACK_GYRO_KD_PWM * 100.0f + 0.5f);
        const unsigned k_psi_def = (unsigned)(TRACK_STANLEY_K_PSI * 100.0f + 0.5f);
        press(&menu,&car,KEY_BACK,START_READY);
        press(&menu,&car,KEY_DOWN,START_READY);
        assert(menu.item[MENU_YAW] == YAW_ITEM_KD);
        press(&menu,&car,KEY_OK,START_READY);
        assert(menu.depth == 2 && menu.candidate == kd_def);
        press(&menu,&car,KEY_UP,START_READY);
        assert(menu.candidate == kd_def + 100U);
        press(&menu,&car,KEY_BACK,START_READY);
        assert(menu.nav.gyro_kd_x100 == kd_def);
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_UP,START_READY);
        press(&menu,&car,KEY_OK,START_READY);
        assert(menu.nav.gyro_kd_x100 == kd_def + 100U);

        /* 角速度环保存项：YAW_ITEM_SAVE 共用 MENU_SAVE_PARAMS。 */
        press(&menu,&car,KEY_BACK,START_READY);
        press(&menu,&car,KEY_DOWN,START_READY);
        assert(menu.item[MENU_YAW] == YAW_ITEM_SAVE);
        assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 2);
        car.state = CAR_RUN;
        assert(press(&menu,&car,KEY_OK,START_STOP_FIRST) == MENU_IDLE &&
               menu.params_status == PARAMS_STOP_FIRST);
        car.state = CAR_STOP;
        assert(press(&menu,&car,KEY_OK,START_READY) == MENU_SAVE_PARAMS &&
               menu.params_status == PARAMS_BUSY);
        menu.params_status = PARAMS_SAVED;

        /* 子页 BACK 链：角速度环 -> 一圈常态 -> 航向与横向环。 */
        press(&menu,&car,KEY_BACK,START_READY);
        assert(menu.depth == 1 && menu.group == MENU_YAW);
        press(&menu,&car,KEY_BACK,START_READY);
        assert(menu.depth == 1 && menu.group == MENU_LAP1_NORMAL && menu.item[MENU_LAP1_NORMAL] == NORMAL_ITEM_YAW);
        press(&menu,&car,KEY_DOWN,START_READY);
        assert(menu.item[MENU_LAP1_NORMAL] == NORMAL_ITEM_NAV);
        press(&menu,&car,KEY_OK,START_READY);
        assert(menu.group == MENU_NAV && menu.depth == 1 && menu.parent == MENU_LAP1_NORMAL);
        assert(menu.item[MENU_NAV] == NAV_ITEM_ENABLE);
        press(&menu,&car,KEY_OK,START_READY);
        assert(menu.depth == 2 && menu.candidate == 1U);
        press(&menu,&car,KEY_DOWN,START_READY);
        assert(menu.candidate == 0U);
        press(&menu,&car,KEY_OK,START_READY);
        assert(menu.nav.stanley_enable == 0U);
        press(&menu,&car,KEY_BACK,START_READY);
        press(&menu,&car,KEY_DOWN,START_READY);
        assert(menu.item[MENU_NAV] == NAV_ITEM_K_PSI);
        press(&menu,&car,KEY_OK,START_READY);
        assert(menu.candidate == k_psi_def);
        press(&menu,&car,KEY_UP,START_READY);
        assert(menu.candidate == k_psi_def + 10U);
        car.state = CAR_RUN;
        press(&menu,&car,KEY_OK,START_STOP_FIRST);
        assert(menu.nav.k_psi_x100 == k_psi_def); /* 运行中不应用 */
        car.state = CAR_STOP;
        press(&menu,&car,KEY_OK,START_READY);
        assert(menu.nav.k_psi_x100 == k_psi_def + 10U);
    }
    press(&menu,&car,KEY_BACK,START_READY);
    /* 验证导航参数项滚动与急弯降速控制（降速倍率、急弯降速开关、保存页）。 */
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.item[MENU_NAV] == NAV_ITEM_SAVE);
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 2);
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_SAVE_PARAMS &&
           menu.params_status == PARAMS_BUSY);
    menu.params_status = PARAMS_SAVED;
    press(&menu,&car,KEY_BACK,START_READY);

    /* 纯斯坦利开关: 默认 0 -> UP 切到 1 (屏蔽曲率, 仅横偏+航向角)。 */
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.item[MENU_NAV] == NAV_ITEM_PURE_STANLEY);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == 0U);
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.nav.pure_stanley_enable == 1U);
    press(&menu,&car,KEY_BACK,START_READY);

    /* 降速惩罚倍率: 索引 3 (100%) -> 向下两格为索引 1 (30%)。 */
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.item[MENU_NAV] == NAV_ITEM_ERR_SLOW);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == 3U);
    press(&menu,&car,KEY_DOWN,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.nav.err_slow_pct == 30U);
    press(&menu,&car,KEY_BACK,START_READY);

    /* 急弯降速开关: 默认 1 -> 切到 0 (恒速过弯)。 */
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.item[MENU_NAV] == NAV_ITEM_CURVE_SLOW);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == 1U);
    press(&menu,&car,KEY_DOWN,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.nav.curve_slow_enable == 0U);
    press(&menu,&car,KEY_BACK,START_READY);

    /* 侧向加速度上限: 默认 4.50 m/s2 -> UP 一次 +0.50 -> 5.00。 */
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.item[MENU_NAV] == NAV_ITEM_LAT_ACCEL);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == 450U);
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == 500U);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.nav.ay_max_x100 == 500U);
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_BACK,START_READY);
    assert(menu.depth == 1 && menu.group == MENU_LAP1_NORMAL && menu.item[MENU_LAP1_NORMAL] == NORMAL_ITEM_NAV);

    /* 一圈常态 -> 排错速查（第 6 项）：UP/DOWN 翻 7 类卡片，OK 一键直达对应参数编辑页，BACK 返回一圈常态。 */
    press(&menu,&car,KEY_DOWN,START_READY);        /* 转向限幅 (5) */
    press(&menu,&car,KEY_DOWN,START_READY);        /* 排错速查 (6) */
    assert(menu.item[MENU_LAP1_NORMAL] == NORMAL_ITEM_GUIDE);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.group == MENU_GUIDE && menu.depth == 1 && menu.parent == MENU_LAP1_NORMAL);
    assert(menu.item[MENU_GUIDE] == GUIDE_ITEM_HF_SHAKE);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.depth == 2 && menu.group == MENU_GUIDE && menu.item[MENU_GUIDE] == GUIDE_ITEM_HF_SHAKE);
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.item[MENU_GUIDE] == GUIDE_ITEM_SINGLE_EDGE);
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.item[MENU_GUIDE] == GUIDE_ITEM_HF_SHAKE);
    /* 卡片 0 按 OK 直达角速度环 Kp 编辑页。 */
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.depth == 2 && menu.group == MENU_YAW && menu.item[MENU_YAW] == YAW_ITEM_KP);
    assert(menu.candidate == (unsigned)(car.yaw_kp * 100.0f + 0.5f));
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_BACK,START_READY);
    assert(menu.depth == 1 && menu.group == MENU_LAP1_NORMAL);
    /* 卡片 1 按 OK 直达航向与横向环 Ky 编辑页。 */
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.group == MENU_GUIDE);
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.item[MENU_GUIDE] == GUIDE_ITEM_WEAVE);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.depth == 2 && menu.item[MENU_GUIDE] == GUIDE_ITEM_WEAVE);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.depth == 2 && menu.group == MENU_NAV && menu.item[MENU_NAV] == NAV_ITEM_K_Y);
    assert(menu.candidate == menu.nav.k_y_x100);
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_BACK,START_READY);
    assert(menu.depth == 1 && menu.group == MENU_LAP1_NORMAL);

    /* 返回第一圈 -> 进入环岛 -> 环岛轮速/预瞄 + 环岛闭环PID（5 项纯 PID）。 */
    press(&menu,&car,KEY_BACK,START_READY);
    assert(menu.depth == 1 && menu.group == MENU_TUNE_LAP1);
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.item[MENU_TUNE_LAP1] == TUNE_LAP1_ITEM_RING);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.group == MENU_LAP1_RING && menu.depth == 1 && menu.parent == MENU_TUNE_LAP1);
    /* 调节一圈环岛轮速 */
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.depth == 2 && menu.candidate == TRACK_RING_DEFAULT_RPM);
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.candidate == TRACK_RING_DEFAULT_RPM - TRACK_RPM_STEP_FINE);
    press(&menu,&car,KEY_BACK,START_READY);
    assert(menu.ring.rpm == TRACK_RING_DEFAULT_RPM);
    press(&menu,&car,KEY_OK,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);
    car.state = CAR_RUN;
    press(&menu,&car,KEY_OK,START_STOP_FIRST);
    assert(menu.ring.rpm == TRACK_RING_DEFAULT_RPM);
    car.state = CAR_STOP;
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.ring.rpm == TRACK_RING_DEFAULT_RPM - TRACK_RPM_STEP_FINE);
    press(&menu,&car,KEY_BACK,START_READY);
    /* 调节一圈环岛预瞄 */
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.item[MENU_LAP1_RING] == RING_CFG_ITEM_LOOKAHEAD);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.candidate == TRACK_LAP1_RING_LOOKAHEAD_PX);
    press(&menu,&car,KEY_DOWN,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    {
        TrackLapProfile lp;
        Menu_GetLapProfile(&menu, &lp);
        assert(lp.lap1_ring_lookahead_px == TRACK_LAP1_RING_LOOKAHEAD_PX - TRACK_LOOKAHEAD_STEP_FINE);
    }
    press(&menu,&car,KEY_BACK,START_READY);
    /* 进入环岛闭环PID子页：修改环岛角速度 Kp */
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.item[MENU_LAP1_RING] == RING_CFG_ITEM_PID);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.group == MENU_RING && menu.depth == 1 && menu.parent == MENU_LAP1_RING);
    assert(menu.item[MENU_RING] == RING_ITEM_YAW_KP);
    press(&menu,&car,KEY_OK,START_READY);
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.ring.yaw_kp_x100 == (unsigned)(TRACK_YAW_KP * 100.0f + 0.5f) + 10U);
    press(&menu,&car,KEY_BACK,START_READY);
    press(&menu,&car,KEY_BACK,START_READY);        /* -> 一圈环岛 */
    assert(menu.depth == 1 && menu.group == MENU_LAP1_RING);
    press(&menu,&car,KEY_BACK,START_READY);        /* -> 第一圈 */
    assert(menu.depth == 1 && menu.group == MENU_TUNE_LAP1);
    press(&menu,&car,KEY_BACK,START_READY);        /* -> 调参页 */
    assert(menu.depth == 1 && menu.group == MENU_TUNE);
    press(&menu,&car,KEY_BACK,START_READY);        /* -> 顶层 */
    assert(menu.depth == 0 && menu.group == MENU_TUNE && menu.nav_sp == 0);

    /* 候选值边界：速度环/角度环/角速度环 Kp 已去掉上限，Ki/Kd 保留 655.35 上限。 */
    menu.depth = 2;
    menu.group = MENU_LEFT_PID;
    menu.item[MENU_LEFT_PID] = 0;
    menu.candidate = 65535U;
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == 65545U);
    press(&menu,&car,KEY_OK,START_READY);
    assert(fabsf(car.pid_speed[0].kp - 655.45f) < 0.01f);
    assert(Car_SetPid(&car, 0U, before, car.pid_speed[0].ki, car.pid_speed[0].kd) == 0U);
    assert(Car_SetPid(&car, 1U, before, car.pid_speed[1].ki, car.pid_speed[1].kd) == 0U);
    menu.item[MENU_LEFT_PID] = 1;
    menu.candidate = 65535U;
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == 65535U);
    menu.item[MENU_LEFT_PID] = 0;
    menu.candidate = 0;
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.candidate == 0);
    /* 角速度环 Kp、航向锁 Kp、环岛 Kp 均允许超过原 20.00 上限。 */
    menu.group = MENU_YAW; menu.item[MENU_YAW] = YAW_ITEM_KP; menu.candidate = 2500U;
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == 2510U);
    press(&menu,&car,KEY_OK,START_READY);
    assert(fabsf(car.yaw_kp - 25.10f) < 0.01f);
    menu.group = MENU_NAV; menu.item[MENU_NAV] = NAV_ITEM_HEADING_KP; menu.candidate = 5000U;
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == 5010U);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.nav.heading_kp_x100 == 5010U);
    menu.group = MENU_RING; menu.item[MENU_RING] = RING_ITEM_YAW_KP; menu.candidate = 4000U;
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == 4010U);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.ring.yaw_kp_x100 == 4010U);
    assert(Car_SetPid(&car,2,1,1,1) == 2);
    assert(Car_SetPid(&car,0,NAN,1,1) == 2);
    assert(car.pid_speed[0].kp == before);

    /* 转向限幅页：3 项（曲率限幅 + 角速度限幅 + 保存；曲率滤波已删除）。 */
    Menu_Init(&menu);
    car.state = CAR_STOP;
    menu.group = MENU_CURVE;
    menu.depth = 1;
    menu.item[MENU_CURVE] = CURVE_ITEM_LIMIT_KAPPA;
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 2);
    assert(menu.candidate == TRACK_CURVE_LIMIT_MILLI);
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == TRACK_CURVE_LIMIT_MILLI + 100U);
    press(&menu,&car,KEY_BACK,START_READY);
    assert(menu.curve.curve_limit_milli == TRACK_CURVE_LIMIT_MILLI); /* BACK 丢弃 */

    menu.depth = 1;
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE);
    press(&menu,&car,KEY_UP,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.curve.curve_limit_milli == TRACK_CURVE_LIMIT_MILLI + 100U);

    /* 运行中只改候选值，不允许生效（与 PID 页一致）。 */
    menu.depth = 1;
    menu.item[MENU_CURVE] = CURVE_ITEM_LIMIT_OMEGA;
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 2);
    assert(menu.candidate == TRACK_YAW_COMMAND_LIMIT_MILLI);
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.candidate == TRACK_YAW_COMMAND_LIMIT_MILLI - 100U);
    {
        unsigned before_val = menu.curve.omega_limit_milli;
        car.state = CAR_RUN;
        press(&menu,&car,KEY_OK,START_STOP_FIRST);
        assert(menu.curve.omega_limit_milli == before_val);
        car.state = CAR_STOP;
    }
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.curve.omega_limit_milli == TRACK_YAW_COMMAND_LIMIT_MILLI - 100U);

    /* 保存页入口与 PID 共用 MENU_SAVE_PARAMS。 */
    menu.depth = 1;
    menu.item[MENU_CURVE] = CURVE_ITEM_SAVE;
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 2);
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_SAVE_PARAMS);
    assert(menu.params_status == PARAMS_BUSY);
    Menu_Init(&menu);

    Menu_ShowResult(&menu);
    assert(menu.depth == 2 && menu.group == MENU_RACE && menu.item[MENU_RACE] == RACE_ITEM_SUDOKU);

    /* Menu_Init rebuilds the circular links and returns to the group page. */
    Menu_Init(&menu);
    assert(menu.depth == 0 && menu.group == MENU_RACE && menu.item[MENU_RACE] == 0);
    assert(menu.node == MENU_RACE);

    /* Corrupt indices are clamped, not followed out of the node table. */
    menu.depth = 9;
    menu.group = (uint8_t)(MENU_GROUPS + 5);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.depth == 1 && menu.group == MENU_RACE);
    memset(&menu,0,sizeof menu);
    menu.depth = 1;
    menu.group = MENU_RACE;
    menu.item[MENU_RACE] = 99;
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.group == MENU_RACE && menu.item[MENU_RACE] < RACE_ITEM_COUNT);

    /* Invalid key ids and NULL objects are ignored instead of being dereferenced. */
    {
        Key_Event_Struct bad = {(uint8_t)KEY_NUM, KEY_EVENT_PRESS};
        Key_Event_Struct ok = {KEY_OK, KEY_EVENT_PRESS};
        assert(Menu_Key(&menu,bad,&car,START_READY) == MENU_IDLE);
        assert(Menu_Key(NULL,ok,&car,START_READY) == MENU_IDLE);
    }
    assert(Menu_StartCondition(&confirm,NULL,1,0,&hs,&road,11) == START_STOP_FIRST);
    Menu_ShowResult(NULL);
    Menu_DrawRow(NULL,0,board,0);

    /* Render every detail page through the actual formatter and fixed row width. */
    view.menu.depth = 2;
    view.samples = GYRO_BIAS_SAMPLES;
    view.imu_present = 1;
    view.gyro_ok = 1;
    view.bias_dps = 0.567f;
    view.gyro_dps = -12.34f;
    view.gyro_angle_deg = 45.25f;
    Track_CurveDefaults(&view.menu.curve);
    Track_NavDefaults(&view.menu.nav);
    for (group=0; group<MENU_GROUPS; ++group) {
        unsigned item_limit = (group == MENU_NAV) ? NAV_ITEM_COUNT
                            : (group == MENU_YAW ? YAW_ITEM_COUNT
                            : ((group == MENU_RING || group == MENU_RING_LAP2) ? RING_ITEM_COUNT
                            : (group == MENU_GUIDE ? GUIDE_ITEM_COUNT
                            : (group == MENU_LAUNCH_CTRL ? LAUNCH_ITEM_COUNT
                            : ((group == MENU_LAP1_NORMAL || group == MENU_LAP2_NORMAL) ? NORMAL_ITEM_COUNT
                            : ((group == MENU_LAP1_RING || group == MENU_LAP2_RING) ? RING_CFG_ITEM_COUNT
                            : (group == MENU_SUDOKU_CFG ? SUDOKU_ITEM_COUNT
                            : (group == MENU_TUNE_LAP2 ? TUNE_LAP2_ITEM_COUNT
                            : ((group == MENU_RACE || group == MENU_TUNE || group == MENU_TUNE_LAP1) ? 2U
                            : (group == MENU_CURVE ? CURVE_ITEM_COUNT : 4U))))))))));
        view.menu.group = (uint8_t)group;
        for (item=0; item<item_limit; ++item) {
            view.menu.item[group] = (uint8_t)item;
            view.menu.depth = 1;
            for (row=0; row<LCD_ROWS; ++row) Menu_DrawRow(&view,row,board,2);
            view.menu.depth = 2;
            for (row=0; row<LCD_ROWS; ++row) Menu_DrawRow(&view,row,board,2);
        }
    }

    /* 转向限幅页 3 项：曲率限幅、角速度限幅、保存参数。 */
    view.menu.depth = 1;
    view.menu.group = MENU_CURVE;
    view.menu.item[MENU_CURVE] = CURVE_ITEM_LIMIT_OMEGA;
    for (row=0; row<LCD_ROWS; ++row) Menu_DrawRow(&view,row,board,0);
    assert(strstr(rows[1],"曲率限幅"));
    assert(strstr(rows[2],"角速度限幅") && strstr(rows[2],">"));
    view.menu.item[MENU_CURVE] = CURVE_ITEM_SAVE;
    for (row=0; row<LCD_ROWS; ++row) Menu_DrawRow(&view,row,board,0);
    assert(strstr(rows[3],"保存参数") && strstr(rows[3],">"));
    view.menu.depth = 2;
    view.menu.group=MENU_RIGHT_PID;
    view.menu.item[MENU_RIGHT_PID]=3;
    for(item=PARAMS_DEFAULTS;item<=PARAMS_STOP_FIRST;item++) {
        view.menu.params_status=(CarParamsStatus)item;
        for(row=0;row<LCD_ROWS;row++) Menu_DrawRow(&view,row,board,0);
    }
    view.menu.params_status=PARAMS_SAVED;
    view.params_saved=1; view.params_dirty=1;
    Menu_DrawRow(&view,4,board,0);
    assert(strstr(rows[4],"有未保存"));
    view.start=START_RESULT;
    Menu_DrawRow(&view,5,board,0);
    assert(strstr(rows[5],"请等待数独"));
    view.start=START_READY;
    view.menu.group = MENU_SENSORS;
    view.menu.item[MENU_SENSORS] = 1;
    view.gyro_ok = 0;
    Menu_DrawRow(&view,5,board,0);
    Menu_DrawRow(&view,6,board,0);
    assert(!rows[5][0] && !rows[6][0]); /* stale gyro values are hidden */
    /* 校零进行中：显示采样进度，隐藏未定型的零偏。 */
    view.imu_present = 1;
    view.samples = 1200U;
    for (row=2; row<=7; ++row) Menu_DrawRow(&view,row,board,0);
    assert(strstr(rows[2],"校零中"));
    assert(strstr(rows[3],"1200/2000"));
    assert(!rows[4][0]);
    assert(strstr(rows[7],"发车1s自动校零"));
    /* 校零完成且数据新鲜：完整打印 Z 轴零偏、速率和角度。 */
    view.samples = GYRO_BIAS_SAMPLES;
    view.gyro_ok = 1;
    view.bias_dps = 0.567f;
    view.gyro_dps = -12.34f;
    view.gyro_angle_deg = 45.25f;
    for (row=2; row<=7; ++row) Menu_DrawRow(&view,row,board,0);
    assert(strstr(rows[2],"陀螺仪数据正常"));
    assert(strstr(rows[3],"2000/2000"));
    assert(strstr(rows[4],"Z轴零偏") && strstr(rows[4],"+0.567"));
    assert(strstr(rows[5],"Z轴速率") && strstr(rows[5],"-12.34"));
    assert(strstr(rows[6],"Z轴角度") && strstr(rows[6],"+45.25"));
    view.menu.group = MENU_RACE;
    view.menu.item[MENU_RACE] = RACE_ITEM_SUDOKU;
    view.tile_mask = 5;
    Menu_DrawRow(&view,2,board,SUDOKU_AMBIGUOUS);
    assert(strstr(rows[2],"存在多解"));
    Menu_DrawRow(&view,3,board,SUDOKU_MISSING);
    assert(strstr(rows[3],"已收"));
    Menu_DrawRow(&view,4,board,SUDOKU_MISSING);
    assert(strstr(rows[4],"缺失"));
    Menu_DrawRow(&view,2,board,SUDOKU_INVALID);
    assert(strstr(rows[2],"题面冲突"));
    /* 实时数独上屏：收到任意子块时在 SUDOKU_COLLECTING 下立即画 6x6 部分盘面；解出后显示已解标题。 */
    {
        uint8_t partial[36] = {1,0,3,0,0,0};
        uint8_t solved[36]  = {1,2,3,4,5,6};
        Menu_DrawRow(&view,1,partial,SUDOKU_COLLECTING);
        assert(strstr(rows[1],"数独实时") && strstr(rows[1],"2/4"));
        Menu_DrawRow(&view,2,partial,SUDOKU_COLLECTING);
        assert(strstr(rows[2],"1") && strstr(rows[2],".") && strstr(rows[2],"3"));
        view.tile_mask = 15;
        Menu_DrawRow(&view,1,solved,SUDOKU_SOLVED);
        assert(strstr(rows[1],"数独已解") && strstr(rows[1],"4/4"));
        Menu_DrawRow(&view,2,solved,SUDOKU_SOLVED);
        assert(strstr(rows[2],"1  2  3 | 4  5  6"));
    }
    /* 比赛状态页第 6 行：数独区限速 100 rpm 提示。 */
    view.menu.group = MENU_LAUNCH_CTRL;
    view.menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_STATUS;
    view.phase = TRACK_SEGMENT_TRACK;
    view.sudoku_zone_active = 1;
    Menu_DrawRow(&view,6,board,SUDOKU_COLLECTING);
    assert(strstr(rows[6],"数独区限速100rpm"));
    view.sudoku_zone_active = 0;

    /* 顶层 3 组占第 1..3 行（发车页 / 调参页 / 传感器监控）；第 5 行 MPU6050；第 6 行摄像头+香橙派；第 7 行蓝牙。 */
    memset(&view,0,sizeof view);
    view.menu.depth = 0;
    view.vision_enabled = 1;
    view.vision_phase = VISION_HS_OFFLINE;
    view.camera_status = VISION_CAMERA_NO_FRAME;
    view.pi_connected = 0;
    Menu_DrawRow(&view,1,board,0);
    assert(strstr(rows[1],"发车页"));
    Menu_DrawRow(&view,2,board,0);
    assert(strstr(rows[2],"调参页"));
    Menu_DrawRow(&view,3,board,0);
    assert(strstr(rows[3],"传感器监控"));
    Menu_DrawRow(&view,6,board,0);
    assert(strstr(rows[6],"无画面") && strstr(rows[6],"未连接"));
    view.camera_status = VISION_CAMERA_STREAMING;
    view.pi_connected = 1;
    view.vision_phase = VISION_HS_BOUND;
    Menu_DrawRow(&view,6,board,0);
    assert(strstr(rows[6],"已连接"));
    view.vision_phase = VISION_HS_WAIT_HELLO;
    Menu_DrawRow(&view,6,board,0);
    assert(strstr(rows[6],"未握手"));
    view.vision_phase = VISION_HS_ERROR;
    Menu_DrawRow(&view,6,board,0);
    assert(strstr(rows[6],"协议错误"));
    view.vision_enabled = 0;
    view.vision_phase = VISION_HS_OFF;
    Menu_DrawRow(&view,6,board,0);
    assert(strstr(rows[6],"已关闭"));
    view.vision_enabled = 1;
    view.vision_phase = VISION_HS_BOUND;
    view.params_saved = 1;
    view.params_dirty = 1;
    view.battery_valid = 0;
    Menu_DrawRow(&view,4,board,0);
    assert(strstr(rows[4],"有未保存修改"));
    /* 首页第 4 行电池电压显示（满电 12.6V、正常、偏低、<=11.3V 请充电!、未接分压、与未存 Flash 共存）。 */
    view.battery_valid = 1;
    view.battery_low = 0;
    view.battery_v = 12.40f;
    view.battery_pct = 90U;
    Menu_DrawRow(&view,4,board,0);
    assert(strstr(rows[4],"12.4V") && strstr(rows[4],"有未保存修改"));
    view.params_dirty = 0;
    view.battery_v = 12.60f;
    view.battery_pct = 100U;
    Menu_DrawRow(&view,4,board,0);
    assert(strstr(rows[4],"12.60V") && strstr(rows[4],"100%") && strstr(rows[4],"满电"));
    view.battery_v = 12.10f;
    view.battery_pct = 68U;
    Menu_DrawRow(&view,4,board,0);
    assert(strstr(rows[4],"12.10V") && strstr(rows[4],"68%") && strstr(rows[4],"正常"));
    view.battery_v = 11.48f;
    view.battery_pct = 12U;
    Menu_DrawRow(&view,4,board,0);
    assert(strstr(rows[4],"11.48V") && strstr(rows[4],"12%") && strstr(rows[4],"偏低"));
    view.params_dirty = 1;
    view.battery_v = 11.25f;
    view.battery_pct = 0U;
    view.battery_low = 1U;
    Menu_DrawRow(&view,4,board,0);
    assert(strstr(rows[4],"11.25V") && strstr(rows[4],"请充电!"));
    view.params_dirty = 0;
    view.battery_valid = 0;
    view.battery_low = 0;
    view.battery_raw = 123U;
    view.battery_v = 1.1f;
    Menu_DrawRow(&view,4,board,0);
    assert(strstr(rows[4],"PA3=123") && strstr(rows[4],"1.1V"));
    view.imu_present = 0;
    Menu_DrawRow(&view,5,board,0);
    assert(strstr(rows[5],"MPU6050不可用"));
    view.imu_present = 1;
    view.samples = 1200U;
    Menu_DrawRow(&view,5,board,0);
    assert(strstr(rows[5],"MPU校零") && strstr(rows[5],"1200/2000"));
    view.samples = GYRO_BIAS_SAMPLES;
    view.gyro_ok = 1;
    view.gyro_angle_deg = 45.2f;
    view.gyro_dps = -12.3f;
    Menu_DrawRow(&view,5,board,0);
    assert(strstr(rows[5],"Z角:") && strstr(rows[5],"+45.2deg") && strstr(rows[5],"-12.3d/s"));
    view.bt_connected = 1;
    Menu_DrawRow(&view,7,board,0);
    assert(strstr(rows[7],"已连接"));
    view.bt_connected = 0;
    Menu_DrawRow(&view,7,board,0);
    assert(strstr(rows[7],"未连接"));

    /* 发车启动页第 3/4 行：握手阶段与条件文案必须一一对应。 */
    memset(&view,0,sizeof view);
    view.menu.depth = 2;
    view.menu.group = MENU_LAUNCH_CTRL;
    view.menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_START;
    view.vision_enabled = 1;
    view.vision_phase = VISION_HS_WAIT_HELLO;
    view.start = START_NO_SESSION;
    Menu_DrawRow(&view,3,board,0);
    assert(strstr(rows[3],"等待握手"));
    Menu_DrawRow(&view,4,board,0);
    assert(strstr(rows[4],"等待视觉握手"));
    view.vision_phase = VISION_HS_ERROR;
    view.start = START_VISION_ERROR;
    Menu_DrawRow(&view,3,board,0);
    assert(strstr(rows[3],"协议错误"));
    Menu_DrawRow(&view,4,board,0);
    assert(strstr(rows[4],"视觉协议错误"));
    view.vision_phase = VISION_HS_STALE;
    view.start = START_NO_FRAME;
    Menu_DrawRow(&view,3,board,0);
    assert(strstr(rows[3],"握手后无帧"));
    Menu_DrawRow(&view,4,board,0);
    assert(strstr(rows[4],"视觉无新帧"));
    view.vision_phase = VISION_HS_OFFLINE;
    view.start = START_NO_SESSION;
    Menu_DrawRow(&view,3,board,0);
    assert(strstr(rows[3],"链路离线"));

    /* 元素只显示、不阻止发车：READY 时也把识别到的元素显示出来。 */
    view.vision_phase = VISION_HS_BOUND;
    view.start = START_READY;
    view.obs.element = VISION_ELEMENT_CROSS;
    view.obs.confidence = 0.9f;
    view.obs.valid_mask = VISION_CURVATURE_VALID;
    Menu_DrawRow(&view,3,board,0);
    assert(strstr(rows[3],"元素 2"));

    /* 标题运行时间、故障 5/7 细分和预备发车状态栏与原版菜单一致。 */
    view.uptime_s = 1234567U;
    Menu_DrawRow(&view,0,board,0);
    assert(strstr(rows[0],"T1234567"));
    view.state = CAR_FAULT;
    view.fault = CAR_TIMING_FAULT;
    view.timing_fault_us = 20000U;
    Menu_DrawRow(&view,8,board,0);
    assert(strstr(rows[8],"故障 5") && strstr(rows[8],"20000us"));
    /* 记录模式下故障不停车：state=RUN 也要显示故障 5 细分。 */
    view.state = CAR_RUN;
    Menu_DrawRow(&view,8,board,0);
    assert(strstr(rows[8],"故障 5") && strstr(rows[8],"20000us"));
    view.state = CAR_FAULT;
    view.fault = CAR_RACE_FAULT;
    view.race_fault_reason = TRACK_FAULT_GAP;
    Menu_DrawRow(&view,8,board,0);
    assert(strstr(rows[8],"故障 7") && strstr(rows[8],"断路超限"));
    view.state = CAR_STOP;
    view.fault = 0;
    view.menu.race_armed = 1;
    view.race_rpm = 250U;
    Menu_DrawRow(&view,8,board,0);
    assert(strstr(rows[8],"待视觉握手") && strstr(rows[8],"250RPM"));
    view.menu.race_armed = 0;
    /* 故障降额提示：仅当降额开启时才显示“限速xx%”。 */
    view.fault_derate = 1;
    Menu_DrawRow(&view,8,board,0);
#if CAR_FAULT_DERATE_PERCENT > 0U
    assert(strstr(rows[8],"限速90%"));
#else
    assert(!strstr(rows[8],"限速"));
#endif
    view.fault_derate = 0;

    /* 故障记录页：每个故障码独立计数，上下翻页，OK 清空但不停车。 */
    memset(&view,0,sizeof view);
    view.menu.depth = 2;
    view.menu.group = MENU_SENSORS;
    view.menu.item[MENU_SENSORS] = 3;
    view.fault_log[CAR_LINK_FAULT].count = 2;
    view.fault_log[CAR_LINK_FAULT].first_ms = 1000;
    view.fault_log[CAR_LINK_FAULT].last_ms = 5000;
    view.fault_log[CAR_OVERSPEED_FAULT].count = 1;
    view.fault_log[CAR_OVERSPEED_FAULT].last_ms = 9000;
    view.menu.fault_page = 0;
    Menu_DrawRow(&view,1,board,0);
    assert(strstr(rows[1],"P1/2"));
    Menu_DrawRow(&view,2,board,0);
    assert(strstr(rows[2],"无故障"));
    Menu_DrawRow(&view,3,board,0);
    assert(strstr(rows[3],"通信超时") && strstr(rows[3],"x2") && strstr(rows[3],"5s"));
    view.menu.fault_page = 1;
    Menu_DrawRow(&view,1,board,0);
    assert(strstr(rows[1],"P2/2"));
    Menu_DrawRow(&view,4,board,0);   /* 第 2 页：idx 8 = 超速 */
    assert(strstr(rows[4],"超速") && strstr(rows[4],"x1"));
    Menu_DrawRow(&view,9,board,0);
    assert(strstr(rows[9],"OK清空"));

    /* 一圈常态页列出“轮速/预瞄 + 闭环页 + 限幅 + 排错速查”。 */
    memset(&view,0,sizeof view);
    view.menu.depth = 1;
    view.menu.group = MENU_LAP1_NORMAL;
    view.menu.item[MENU_LAP1_NORMAL] = NORMAL_ITEM_YAW;
    Menu_DrawRow(&view,3,board,0);
    assert(strstr(rows[3],"双轮速度环"));
    Menu_DrawRow(&view,4,board,0);
    assert(strstr(rows[4],"角速度环"));
    Menu_DrawRow(&view,5,board,0);
    assert(strstr(rows[5],"航向与横向环"));
    Menu_DrawRow(&view,6,board,0);
    assert(strstr(rows[6],"转向限幅"));

    /* 圈数计数与第一/二圈转速渲染校验。 */
    memset(&view,0,sizeof view);
    view.menu.depth = 2;
    view.menu.group = MENU_LAUNCH_CTRL;
    view.menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_STATUS;
    view.state = CAR_RUN;
    view.motion = CAR_MOTION_RACE;
    view.lap = 2;
    view.zebra_cross_count = 2;
    view.race_rpm = 320;
    view.race_rpm_lap2 = 200;
    Menu_DrawRow(&view,0,board,0);
    assert(strstr(rows[0],"L2/2") && strstr(rows[0],"过2"));
    Menu_DrawRow(&view,2,board,0);
    assert(strstr(rows[2],"第2/2圈") && strstr(rows[2],"过线2"));
    Menu_DrawRow(&view,7,board,0);
    assert(strstr(rows[7],"设200"));
    view.race_cmd_rpm = 165.0f;
    view.pwm[0] = 90.0f; view.pwm[1] = 24.0f;
    Menu_DrawRow(&view,3,board,0);
    Menu_DrawRow(&view,4,board,0);
    assert(strstr(rows[3],"CMD165") && strstr(rows[4],"PWM+90/+24"));
    Menu_DrawRow(&view,8,board,0);
    assert(strstr(rows[8],"2/2圈") && strstr(rows[8],"过2"));
    view.menu.orbit_radius_cm = 24;
    view.orbit_stage = 4;
    Menu_DrawRow(&view,6,board,0);
    assert(strstr(rows[6],"绕桩") && strstr(rows[6],"R24cm"));
    view.orbit_stage = 0;

    view.menu.depth = 2;
    view.menu.group = MENU_YAW;
    view.menu.item[MENU_YAW] = YAW_ITEM_ENABLE;
    view.yaw_enable = 1;
    view.yaw_kp = 0.30f;
    view.yaw_ki = 4.0f;
    view.yaw_configured = 1;
    view.menu.candidate = 0;
    Menu_DrawRow(&view,2,board,0);
    assert(strstr(rows[2],"当前 启用"));
    Menu_DrawRow(&view,3,board,0);
    assert(strstr(rows[3],"编辑 旁路"));
    view.menu.item[MENU_YAW] = YAW_ITEM_KP;
    view.menu.candidate = 31;
    Menu_DrawRow(&view,2,board,0);
    assert(strstr(rows[2],"0.30"));
    Menu_DrawRow(&view,3,board,0);
    assert(strstr(rows[3],"0.31"));
    view.menu.item[MENU_YAW] = YAW_ITEM_KI;
    view.menu.candidate = 450;
    Menu_DrawRow(&view,2,board,0);
    assert(strstr(rows[2],"4.00"));
    Menu_DrawRow(&view,3,board,0);
    assert(strstr(rows[3],"4.50"));

    memset(&menu,0,sizeof menu);
    menu.depth = 2;
    menu.group = MENU_SENSORS;
    menu.item[MENU_SENSORS] = 3;
    menu.fault_page = 1;
    car.fault_log[CAR_STALL_FAULT].count = 1;
    car.fault = CAR_STALL_FAULT;
    {
        uint8_t state_before = car.state;
        assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE);
        assert(car.fault_log[CAR_STALL_FAULT].count == 0 && car.fault == CAR_NO_FAULT);
        assert(car.state == state_before);
        press(&menu,&car,KEY_UP,START_READY);
        assert(menu.fault_page == 0);
        press(&menu,&car,KEY_DOWN,START_READY);
        assert(menu.fault_page == 1);
    }

    /* Out-of-range row/start/phase/save-status must clamp, never index out of bounds. */
    Menu_DrawRow(&view,LCD_ROWS,board,0);
    memset(&view,0,sizeof view);
    view.menu.depth = 2;
    view.menu.group = MENU_LAUNCH_CTRL;
    view.menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_START;
    view.start = (StartCondition)99;
    Menu_DrawRow(&view,4,board,0);
    assert(strstr(rows[4],"等待有效"));
    view.menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_STATUS;
    view.lap = 1;
    view.phase = 99;
    Menu_DrawRow(&view,2,board,0);
    assert(strstr(rows[2],"故障"));
    view.menu.group = MENU_LEFT_PID;
    view.menu.item[MENU_LEFT_PID] = 3;
    view.menu.params_status = (CarParamsStatus)99;
    Menu_DrawRow(&view,3,board,0);
    assert(strstr(rows[3],"读写失败"));

    /* 发车前陀螺仪重校零界面渲染：显示采样进度、请保持静止与取消提示。 */
    memset(&view,0,sizeof view);
    view.menu.depth = 2;
    view.menu.group = MENU_LAUNCH_CTRL;
    view.menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_STATUS;
    view.launch_calibrating = 1U;
    view.samples = 420U;
    view.samples_target = GYRO_LAUNCH_BIAS_SAMPLES;
    Menu_DrawRow(&view,2,board,0);
    assert(strstr(rows[2],"发车校零中"));
    Menu_DrawRow(&view,3,board,0);
    assert(strstr(rows[3],"420/1000"));
    Menu_DrawRow(&view,4,board,0);
    assert(strstr(rows[4],"自动发车"));
    Menu_DrawRow(&view,7,board,0);
    assert(strstr(rows[7],"取消发车"));

    /* 黄障轮速调节验证（发车控制页 -> 黄障轮速）。 */
    Menu_Init(&menu);
    car.state = CAR_STOP;
    menu.depth = 1;
    menu.group = MENU_LAUNCH_CTRL;
    menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_YELLOW_RPM;
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 2 &&
           menu.candidate == TRACK_YELLOW_DEFAULT_RPM);
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.candidate == TRACK_YELLOW_DEFAULT_RPM - TRACK_RPM_STEP_FINE);
    press(&menu,&car,KEY_OK,START_READY);
    {
        TrackLapProfile lp;
        Menu_GetLapProfile(&menu, &lp);
        assert(lp.yellow_rpm == TRACK_YELLOW_DEFAULT_RPM - TRACK_RPM_STEP_FINE);
    }

    /* 黄障偏移调节验证：默认 23cm，单按 ±1cm，范围 15..35cm，编辑页显示公式说明。 */
    Menu_Init(&menu);
    car.state = CAR_STOP;
    menu.depth = 1;
    menu.group = MENU_LAUNCH_CTRL;
    menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_YELLOW_OFFSET;
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 2 &&
           menu.candidate == TRACK_YELLOW_OFFSET_DEFAULT_CM);
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == TRACK_YELLOW_OFFSET_DEFAULT_CM + TRACK_YELLOW_OFFSET_STEP_CM);
    press(&menu,&car,KEY_OK,START_READY);
    {
        TrackLapProfile lp;
        Menu_GetLapProfile(&menu, &lp);
        assert(lp.yellow_offset_cm == TRACK_YELLOW_OFFSET_DEFAULT_CM + TRACK_YELLOW_OFFSET_STEP_CM);
    }
    /* 上下限夹紧 */
    menu.candidate = TRACK_YELLOW_OFFSET_MIN_CM;
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.candidate == TRACK_YELLOW_OFFSET_MIN_CM);
    menu.candidate = TRACK_YELLOW_OFFSET_MAX_CM;
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == TRACK_YELLOW_OFFSET_MAX_CM);
    /* 编辑页说明行渲染（row4 公式说明，row5 范围/调法提示）。 */
    {
        MenuView mv;
        memset(&mv, 0, sizeof mv);
        mv.menu.depth = 2;
        mv.menu.group = MENU_LAUNCH_CTRL;
        mv.menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_YELLOW_OFFSET;
        mv.menu.candidate = TRACK_YELLOW_OFFSET_DEFAULT_CM;
        mv.state = CAR_STOP;
        for (row = 0; row < LCD_ROWS; ++row) Menu_DrawRow(&mv, row, board, 0);
        assert(strstr(rows[4], "车半宽"));
        assert(strstr(rows[5], "更贴障"));
    }

    /* 断路轮速调节验证（发车控制页 -> 断路轮速：默认 0 随圈速 -> UP 首步 200 -> DOWN 195 -> 确认 -> 调回 0）。 */
    Menu_Init(&menu);
    car.state = CAR_STOP;
    menu.depth = 1;
    menu.group = MENU_LAUNCH_CTRL;
    menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_GAP_RPM;
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 2 &&
           menu.candidate == 0U);
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == TRACK_GAP_FIRST_STEP_RPM);
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.candidate == TRACK_GAP_FIRST_STEP_RPM - TRACK_RPM_STEP_FINE);
    press(&menu,&car,KEY_OK,START_READY);
    {
        TrackLapProfile lp;
        Menu_GetLapProfile(&menu, &lp);
        assert(lp.gap_rpm == TRACK_GAP_FIRST_STEP_RPM - TRACK_RPM_STEP_FINE);
    }
    menu.candidate = TRACK_MIN_RPM;
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.candidate == 0U);
    press(&menu,&car,KEY_OK,START_READY);
    {
        TrackLapProfile lp;
        Menu_GetLapProfile(&menu, &lp);
        assert(lp.gap_rpm == 0U);
    }

    /* 出断加速调节验证：默认 0.60 m/s²，单按 ±0.10，范围 0.20..2.00，编辑页显示说明。 */
    Menu_Init(&menu);
    car.state = CAR_STOP;
    menu.depth = 1;
    menu.group = MENU_LAUNCH_CTRL;
    menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_GAP_OUT_ACCEL;
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 2 &&
           menu.candidate == TRACK_GAP_OUT_ACCEL_DEFAULT_X100);
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == TRACK_GAP_OUT_ACCEL_DEFAULT_X100 + TRACK_GAP_OUT_ACCEL_STEP_X100);
    press(&menu,&car,KEY_DOWN,START_READY);
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.candidate == TRACK_GAP_OUT_ACCEL_DEFAULT_X100 - TRACK_GAP_OUT_ACCEL_STEP_X100);
    press(&menu,&car,KEY_OK,START_READY);
    {
        TrackLapProfile lp;
        Menu_GetLapProfile(&menu, &lp);
        assert(lp.gap_out_accel_x100 == TRACK_GAP_OUT_ACCEL_DEFAULT_X100 - TRACK_GAP_OUT_ACCEL_STEP_X100);
    }
    menu.depth = 2;
    menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_GAP_OUT_ACCEL;
    menu.candidate = TRACK_GAP_OUT_ACCEL_MIN_X100;
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.candidate == TRACK_GAP_OUT_ACCEL_MIN_X100);
    menu.candidate = TRACK_GAP_OUT_ACCEL_MAX_X100;
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == TRACK_GAP_OUT_ACCEL_MAX_X100);
    {
        MenuView mv;
        memset(&mv, 0, sizeof mv);
        mv.menu.depth = 2;
        mv.menu.group = MENU_LAUNCH_CTRL;
        mv.menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_GAP_OUT_ACCEL;
        mv.menu.candidate = TRACK_GAP_OUT_ACCEL_DEFAULT_X100;
        mv.state = CAR_STOP;
        for (row = 0; row < LCD_ROWS; ++row) Menu_DrawRow(&mv, row, board, 0);
        assert(strstr(rows[2], "0.60"));
        assert(strstr(rows[4], "减速不变"));
    }

    /* 出环加速调节验证：默认 0.60 m/s²，单按 ±0.10，范围 0.20..2.00，编辑页显示说明。 */
    Menu_Init(&menu);
    car.state = CAR_STOP;
    menu.depth = 1;
    menu.group = MENU_LAUNCH_CTRL;
    menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_RING_OUT_ACCEL;
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 2 &&
           menu.candidate == TRACK_RING_OUT_ACCEL_DEFAULT_X100);
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == TRACK_RING_OUT_ACCEL_DEFAULT_X100 + TRACK_RING_OUT_ACCEL_STEP_X100);
    press(&menu,&car,KEY_DOWN,START_READY);
    press(&menu,&car,KEY_OK,START_READY);
    {
        TrackLapProfile lp;
        Menu_GetLapProfile(&menu, &lp);
        assert(lp.ring_out_accel_x100 == TRACK_RING_OUT_ACCEL_DEFAULT_X100);
    }
    menu.depth = 2;
    menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_RING_OUT_ACCEL;
    menu.candidate = TRACK_RING_OUT_ACCEL_MIN_X100;
    press(&menu,&car,KEY_DOWN,START_READY);
    assert(menu.candidate == TRACK_RING_OUT_ACCEL_MIN_X100);
    menu.candidate = TRACK_RING_OUT_ACCEL_MAX_X100;
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == TRACK_RING_OUT_ACCEL_MAX_X100);
    {
        MenuView mv;
        memset(&mv, 0, sizeof mv);
        mv.menu.depth = 2;
        mv.menu.group = MENU_LAUNCH_CTRL;
        mv.menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_RING_OUT_ACCEL;
        mv.menu.candidate = TRACK_RING_OUT_ACCEL_DEFAULT_X100;
        mv.state = CAR_STOP;
        for (row = 0; row < LCD_ROWS; ++row) Menu_DrawRow(&mv, row, board, 0);
        assert(strstr(rows[2], "0.60"));
        assert(strstr(rows[4], "减速不变"));
    }

    /* 外轮增速系数 / 内轮减速系数编辑验证 + 不可同为 0 拦截 + 陀螺阻尼 Kd 放宽至 10000.00。 */
    Menu_Init(&menu);
    car.state = CAR_STOP;
    menu.depth = 1;
    menu.group = MENU_LAUNCH_CTRL;
    menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_DIFF_OUT;
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.depth == 2 &&
           menu.candidate == TRACK_DIFF_DEFAULT_PCT);
    press(&menu,&car,KEY_DOWN,START_READY); /* 100 -> 98 */
    assert(menu.candidate == 98U);
    menu.candidate = 50U;
    press(&menu,&car,KEY_OK,START_READY);
    menu.depth = 1;
    menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_DIFF_IN;
    assert(press(&menu,&car,KEY_OK,START_READY) == MENU_IDLE && menu.candidate == TRACK_DIFF_DEFAULT_PCT);
    menu.candidate = 150U;
    press(&menu,&car,KEY_OK,START_READY);
    {
        TrackLapProfile lp;
        Menu_GetLapProfile(&menu, &lp);
        assert(lp.diff_out_pct == 50U && lp.diff_in_pct == 150U);
    }
    /* 外轮设为 0 允许（内轮仍为 150），但随后试图把内轮也设为 0 必须被拒绝。 */
    menu.depth = 1;
    menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_DIFF_OUT;
    press(&menu,&car,KEY_OK,START_READY);
    menu.candidate = 0U;
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.lap.diff_out_pct == 0U);
    menu.depth = 1;
    menu.item[MENU_LAUNCH_CTRL] = LAUNCH_ITEM_DIFF_IN;
    press(&menu,&car,KEY_OK,START_READY);
    menu.candidate = 0U;
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.feedback != 0U && menu.lap.diff_in_pct == 150U);

    /* 角速度环 Kd 与环岛 Kd 支持调节到 10000.00（1000000U）。 */
    Menu_Init(&menu);
    menu.depth = 2;
    menu.group = MENU_YAW;
    menu.item[MENU_YAW] = YAW_ITEM_KD;
    menu.candidate = 995000U;
    press(&menu,&car,KEY_UP,START_READY);
    assert(menu.candidate == TRACK_GYRO_KD_MAX_X100);
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.nav.gyro_kd_x100 == TRACK_GYRO_KD_MAX_X100);
    menu.group = MENU_RING;
    menu.item[MENU_RING] = RING_ITEM_YAW_KD;
    menu.candidate = 500000U;
    press(&menu,&car,KEY_OK,START_READY);
    assert(menu.ring.gyro_kd_x100 == 500000U);

    /* 四态独立 PID + 转向限幅 + 一/二圈环岛闭环 PID 独立编辑与 Flash v7 往返校验。 */
    {
        CarParams p_out, p_back;
        float sp[3];
        TrackCurveParams cs[TRACK_SLOT_COUNT];
        TrackNavParams n1, n2;
        TrackRingParams r1, r2;
        uint8_t y1_en, y2_en;
        float y1_kp, y1_ki, y2_kp, y2_ki;

        Car_Init(&car);
        Menu_Init(&menu);
        /* 1) 进入 调参页 -> 第一圈 -> 环岛 -> 环岛闭环PID，调高一圈环岛 Kp (+10 -> +0.10) */
        press(&menu,&car,KEY_DOWN,START_READY); /* 调参页 */
        press(&menu,&car,KEY_OK,START_READY);   /* -> 第一圈 */
        press(&menu,&car,KEY_OK,START_READY);   /* -> 常态 */
        press(&menu,&car,KEY_DOWN,START_READY); /* -> 环岛 */
        press(&menu,&car,KEY_OK,START_READY);   /* -> 一圈环岛 */
        assert(menu.group == MENU_LAP1_RING);
        press(&menu,&car,KEY_DOWN,START_READY); /* 一圈环岛预瞄 */
        press(&menu,&car,KEY_DOWN,START_READY); /* 环岛闭环PID */
        press(&menu,&car,KEY_OK,START_READY);   /* -> MENU_RING (slot 1 / lap 1) */
        assert(menu.group == MENU_RING && menu.parent == MENU_LAP1_RING);
        press(&menu,&car,KEY_OK,START_READY);   /* 编辑环岛角速度 Kp */
        press(&menu,&car,KEY_UP,START_READY);   /* +0.10 */
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY);
        /* 环岛闭环 PID 子页内提供直接保存入口 RING_ITEM_SAVE */
        press(&menu,&car,KEY_UP,START_READY);
        assert(menu.item[MENU_RING] == RING_ITEM_SAVE);
        press(&menu,&car,KEY_OK,START_READY);
        assert(press(&menu,&car,KEY_OK,START_READY) == MENU_SAVE_PARAMS);
        menu.params_status = PARAMS_SAVED;
        press(&menu,&car,KEY_BACK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY); /* -> 一圈环岛 */
        /* 改一圈环岛双轮速度环 Kp (+0.10)，不污染槽 0（一圈常态） */
        press(&menu,&car,KEY_DOWN,START_READY); /* 双轮速度环 */
        assert(menu.item[MENU_LAP1_RING] == RING_CFG_ITEM_SPEED_PID);
        press(&menu,&car,KEY_OK,START_READY);   /* -> MENU_LEFT_PID (slot 1) */
        press(&menu,&car,KEY_OK,START_READY);   /* Kp */
        press(&menu,&car,KEY_UP,START_READY);   /* +0.10 */
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY); /* -> 一圈环岛 */
        press(&menu,&car,KEY_BACK,START_READY); /* -> 第一圈 */
        press(&menu,&car,KEY_BACK,START_READY); /* -> 调参页 */

        /* 2) 进入 第二圈 -> 常态：独立修改二圈常态速度环、角速度环、航向环与转向限幅 */
        press(&menu,&car,KEY_DOWN,START_READY); /* 第二圈 */
        press(&menu,&car,KEY_OK,START_READY);   /* -> MENU_TUNE_LAP2 */
        press(&menu,&car,KEY_OK,START_READY);   /* -> 二圈常态 */
        assert(menu.group == MENU_LAP2_NORMAL);
        press(&menu,&car,KEY_DOWN,START_READY); /* 二圈预瞄距离 */
        press(&menu,&car,KEY_DOWN,START_READY); /* 双轮速度环 (slot 2) */
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_DOWN,START_READY); /* -0.10 */
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY); /* -> 二圈常态 */
        press(&menu,&car,KEY_DOWN,START_READY); /* 角速度环 (lap 2) */
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_DOWN,START_READY); /* Kp */
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_UP,START_READY);
        press(&menu,&car,KEY_UP,START_READY);   /* +0.20 */
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY); /* -> 二圈常态 */
        press(&menu,&car,KEY_DOWN,START_READY); /* 航向与横向环 (lap 2) */
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_DOWN,START_READY); /* Kpsi */
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_UP,START_READY);   /* +0.10 */
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY); /* -> 二圈常态 */
        press(&menu,&car,KEY_DOWN,START_READY); /* 转向限幅 (slot 2) */
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_OK,START_READY);   /* 曲率限幅 */
        press(&menu,&car,KEY_DOWN,START_READY); /* -0.10 */
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY); /* -> 二圈常态 */
        press(&menu,&car,KEY_BACK,START_READY); /* -> 第二圈 */

        /* 3) 进入 第二圈 -> 环岛：独立修改二圈环岛 PID Kp (-0.10) 与速度环 Kp (+0.20) */
        press(&menu,&car,KEY_DOWN,START_READY); /* 环岛 */
        press(&menu,&car,KEY_OK,START_READY);   /* -> 二圈环岛 */
        assert(menu.group == MENU_LAP2_RING);
        press(&menu,&car,KEY_DOWN,START_READY); /* 预瞄 */
        press(&menu,&car,KEY_DOWN,START_READY); /* 二圈环岛PID (MENU_RING_LAP2) */
        press(&menu,&car,KEY_OK,START_READY);
        assert(menu.group == MENU_RING_LAP2 && menu.parent == MENU_LAP2_RING);
        press(&menu,&car,KEY_OK,START_READY);   /* 2圈环角 Kp */
        press(&menu,&car,KEY_DOWN,START_READY); /* -0.10 */
        press(&menu,&car,KEY_OK,START_READY);
        /* 渲染校验：2圈环岛PID 标题列宽合法且显示 2圈环角 Kp */
        memset(&view, 0, sizeof view);
        view.menu = menu;
        for (row = 0; row < LCD_ROWS; ++row) Menu_DrawRow(&view, row, board, 0);
        assert(strstr(rows[0], "2圈环岛PID"));
        assert(strstr(rows[1], "2圈环角 Kp"));
        press(&menu,&car,KEY_BACK,START_READY);
        press(&menu,&car,KEY_BACK,START_READY); /* -> 二圈环岛 */
        press(&menu,&car,KEY_DOWN,START_READY); /* 双轮速度环 (slot 3) */
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_OK,START_READY);
        press(&menu,&car,KEY_UP,START_READY);
        press(&menu,&car,KEY_UP,START_READY);   /* +0.20 */
        press(&menu,&car,KEY_OK,START_READY);

        /* 断言四态全部严格隔离、互不串改！ */
        Menu_GetSpeedPid(&menu, &car, TRACK_SLOT_LAP1_NORMAL, sp);
        assert(fabsf(sp[0] - PID_DEFAULT_KP) < 0.01f);
        Menu_GetSpeedPid(&menu, &car, TRACK_SLOT_LAP1_RING, sp);
        assert(fabsf(sp[0] - (PID_DEFAULT_KP + 0.10f)) < 0.01f);
        Menu_GetSpeedPid(&menu, &car, TRACK_SLOT_LAP2_NORMAL, sp);
        assert(fabsf(sp[0] - (PID_DEFAULT_KP - 0.10f)) < 0.01f);
        Menu_GetSpeedPid(&menu, &car, TRACK_SLOT_LAP2_RING, sp);
        assert(fabsf(sp[0] - (PID_DEFAULT_KP + 0.20f)) < 0.01f);

        Menu_GetYawForLap(&menu, &car, 0U, &y1_en, &y1_kp, &y1_ki);
        Menu_GetYawForLap(&menu, &car, 1U, &y2_en, &y2_kp, &y2_ki);
        assert(fabsf(y1_kp - TRACK_YAW_KP) < 0.01f);
        assert(fabsf(y2_kp - (TRACK_YAW_KP + 0.20f)) < 0.01f);

        Menu_GetNavForLap(&menu, 0U, &n1);
        Menu_GetNavForLap(&menu, 1U, &n2);
        assert(n1.k_psi_x100 == (unsigned)(TRACK_STANLEY_K_PSI * 100.0f + 0.5f));
        assert(n2.k_psi_x100 == n1.k_psi_x100 + 10U);

        Menu_GetRingForLap(&menu, 0U, &r1);
        Menu_GetRingForLap(&menu, 1U, &r2);
        assert(r1.yaw_kp_x100 == (unsigned)(TRACK_YAW_KP * 100.0f + 0.5f) + 10U);
        assert(r2.yaw_kp_x100 == (unsigned)(TRACK_YAW_KP * 100.0f + 0.5f) - 10U);

        Menu_GetCurveSlots(&menu, cs);
        assert(cs[TRACK_SLOT_LAP1_NORMAL].curve_limit_milli == TRACK_CURVE_LIMIT_MILLI);
        assert(cs[TRACK_SLOT_LAP2_NORMAL].curve_limit_milli == TRACK_CURVE_LIMIT_MILLI - 100U);

        /* Menu_FillParams -> Menu_LoadParams 往返无损 */
        Menu_FillParams(&menu, &car, &p_out);
        Menu_Init(&menu);
        Menu_LoadParams(&menu, &p_out);
        Menu_FillParams(&menu, &car, &p_back);
        assert(CarParams_Equal(&p_out, &p_back));
    }
    puts("PASS three-level menu, launch gates, PID transaction, cancellation and rendering");
    return 0;
}
