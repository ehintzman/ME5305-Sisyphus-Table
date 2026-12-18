/*
 * motion.c  --  Simple blocking CoreXY motion for the Sisyphus table (Tier 1)
 *
 * How it works:
 *   - Every move is a straight line in X/Y, converted to motor steps with
 *     CoreXY math:  A = X + Y,  B = X - Y
 *   - Bresenham: the motor with more steps steps every tick, the other one
 *     steps proportionally, so the path is straight.
 *   - Blocking: the CPU waits during the move. Kill switch and limit
 *     switches are checked every tick.
 *   - Microsecond delays use the Cortex-M4 DWT cycle counter.
 */
#include "motion.h"
#include <math.h>
#include <stdlib.h>

#define LIMIT_PRESSED   GPIO_PIN_RESET   /* pull-up, switch to GND: pressed = 0 */
#define PULSE_US        2u               /* STEP high time (TMC2209 needs ~0.1 us) */
#define DIR_SETUP_US    5u               /* wait after changing DIR             */
#define HOME_EXTRA_MM   20.0f            /* search a bit past full travel       */
#define SEG_MM          2.0f             /* pattern segment length              */
#define TWO_PI_F        6.28318531f

typedef enum { STOP_NONE = 0, STOP_ON_LIMIT_X, STOP_ON_LIMIT_Y } StopOn_t;

static int32_t pos_x = 0, pos_y = 0;     /* current position, in steps */
static bool    homed = false;

/* ---------------- low level helpers ---------------- */

static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000u);
    while ((DWT->CYCCNT - start) < ticks) { }
}

static inline void pin_hi(GPIO_TypeDef *port, uint16_t pin) { port->BSRR = pin; }
static inline void pin_lo(GPIO_TypeDef *port, uint16_t pin) { port->BSRR = (uint32_t)pin << 16; }

static inline bool lim_x(void)    { return HAL_GPIO_ReadPin(LIMIT_X_GPIO_Port, LIMIT_X_Pin) == LIMIT_PRESSED; }
static inline bool lim_y(void)    { return HAL_GPIO_ReadPin(LIMIT_Y_GPIO_Port, LIMIT_Y_Pin) == LIMIT_PRESSED; }

static int32_t mm_to_steps(float mm)
{
    float s = mm * STEPS_PER_MM;
    return (int32_t)(s >= 0.0f ? s + 0.5f : s - 0.5f);
}

static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

/* ---------------- core move ----------------
 * Moves dx, dy (steps, Cartesian). Updates position when the move completes.
 * stop_on: stop early (and set *hit) when that limit switch is pressed.     */
static Motion_Status_t move_steps(int32_t dx, int32_t dy, uint32_t step_us,
                                  StopOn_t stop_on, bool *hit)
{
    if (hit) *hit = false;
    if (step_us < PULSE_US + 1u) step_us = PULSE_US + 1u;

    /* direction calibration: invert first, then swap (order matters, see README) */
    int32_t cx = dx, cy = dy;
#if INVERT_X
    cx = -cx;
#endif
#if INVERT_Y
    cy = -cy;
#endif
#if SWAP_XY
    { int32_t t = cx; cx = cy; cy = t; }
#endif

    /* CoreXY */
    int32_t a = cx + cy;
    int32_t b = cx - cy;

    HAL_GPIO_WritePin(DIR_A_GPIO_Port, DIR_A_Pin, (a >= 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DIR_B_GPIO_Port, DIR_B_Pin, (b >= 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    delay_us(DIR_SETUP_US);

    uint32_t na = (uint32_t)labs((long)a);
    uint32_t nb = (uint32_t)labs((long)b);
    uint32_t n  = (na > nb) ? na : nb;
    uint32_t ea = 0, eb = 0;

    for (uint32_t i = 0; i < n; i++)
    {
        if (stop_on == STOP_ON_LIMIT_X && lim_x()) { if (hit) *hit = true; return MOTION_OK; }
        if (stop_on == STOP_ON_LIMIT_Y && lim_y()) { if (hit) *hit = true; return MOTION_OK; }

        /* moving toward a switch that is already pressed = something is wrong */
        if (stop_on != STOP_ON_LIMIT_X && dx < 0 && lim_x()) { homed = false; return MOTION_ABORTED; }
        if (stop_on != STOP_ON_LIMIT_Y && dy < 0 && lim_y()) { homed = false; return MOTION_ABORTED; }

        /* Bresenham */
        bool sa = false, sb = false;
        ea += na; if (ea >= n) { ea -= n; sa = true; }
        eb += nb; if (eb >= n) { eb -= n; sb = true; }

        if (sa) pin_hi(STEP_A_GPIO_Port, STEP_A_Pin);
        if (sb) pin_hi(STEP_B_GPIO_Port, STEP_B_Pin);
        delay_us(PULSE_US);
        pin_lo(STEP_A_GPIO_Port, STEP_A_Pin);
        pin_lo(STEP_B_GPIO_Port, STEP_B_Pin);
        delay_us(step_us - PULSE_US);
    }

    pos_x += dx;
    pos_y += dy;
    return MOTION_OK;
}

/* ---------------- public API ---------------- */

void Motion_Init(void)
{
    dwt_init();
    pin_lo(STEP_A_GPIO_Port, STEP_A_Pin);
    pin_lo(STEP_B_GPIO_Port, STEP_B_Pin);
    Motion_Enable(false);
}

void Motion_Enable(bool on)
{
    /* EN is active low */
    HAL_GPIO_WritePin(EN_GPIO_Port, EN_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
    if (!on) homed = false;   /* motors are free -> position is lost */
}

bool Motion_IsHomed(void) { return homed; }

void Motion_GetPos(float *x_mm, float *y_mm)
{
    if (x_mm) *x_mm = (float)pos_x / STEPS_PER_MM;
    if (y_mm) *y_mm = (float)pos_y / STEPS_PER_MM;
}

Motion_Status_t Motion_Jog(float dx_mm, float dy_mm, uint32_t step_us)
{
    return move_steps(mm_to_steps(dx_mm), mm_to_steps(dy_mm), step_us, STOP_NONE, NULL);
}

Motion_Status_t Motion_Home(void)
{
    Motion_Status_t st;
    bool hit;

    Motion_Enable(true);
    HAL_Delay(20);
    homed = false;

    /* 1. clear: +Y 20 mm */
    st = move_steps(0, mm_to_steps(X_CLEAR_MM), HOME_STEP_US, STOP_NONE, NULL);
    if (st != MOTION_OK) return st;

    /* 2. Home X */
    st = move_steps(-mm_to_steps(TRAVEL_X_MM + HOME_EXTRA_MM), 0, HOME_STEP_US, STOP_ON_LIMIT_X, &hit);
    if (st != MOTION_OK) return st;
    if (!hit) return MOTION_HOME_FAIL;
    pos_x = 0;
    st = move_steps(mm_to_steps(HOME_BACKOFF_MM), 0, HOME_STEP_US, STOP_NONE, NULL);
    if (st != MOTION_OK) return st;
    if (lim_x()) return MOTION_HOME_FAIL;

    /* 3. Home Y */
    st = move_steps(0, -mm_to_steps(TRAVEL_Y_MM + HOME_EXTRA_MM), HOME_STEP_US, STOP_ON_LIMIT_Y, &hit);
    if (st != MOTION_OK) return st;
    if (!hit) return MOTION_HOME_FAIL;
    pos_y = 0;
    st = move_steps(0, mm_to_steps(HOME_BACKOFF_MM), HOME_STEP_US, STOP_NONE, NULL);
    if (st != MOTION_OK) return st;
    if (lim_y()) return MOTION_HOME_FAIL;

    homed = true;
    return MOTION_OK;
}

Motion_Status_t Motion_MoveTo(float x_mm, float y_mm, uint32_t step_us)
{
    if (!homed) return MOTION_NOT_HOMED;

    x_mm = clampf(x_mm, EDGE_MARGIN_MM, TRAVEL_X_MM - EDGE_MARGIN_MM);
    y_mm = clampf(y_mm, EDGE_MARGIN_MM, TRAVEL_Y_MM - EDGE_MARGIN_MM);

    int32_t tx = mm_to_steps(x_mm);
    int32_t ty = mm_to_steps(y_mm);
    return move_steps(tx - pos_x, ty - pos_y, step_us, STOP_NONE, NULL);
}

/* Archimedean spiral from the centre outward: r = pitch * theta / 2pi */
Motion_Status_t Motion_Spiral(float pitch_mm, uint32_t step_us)
{
    if (!homed) return MOTION_NOT_HOMED;

    float cx   = TRAVEL_X_MM * 0.5f;
    float cy   = TRAVEL_Y_MM * 0.5f;
    float rmax = ((cx < cy) ? cx : cy) - EDGE_MARGIN_MM;

    Motion_Status_t st = Motion_MoveTo(cx, cy, step_us);
    if (st != MOTION_OK) return st;

    float theta = 0.0f;
    for (;;)
    {
        float r = pitch_mm * theta / TWO_PI_F;
        if (r > rmax) break;

        st = Motion_MoveTo(cx + r * cosf(theta), cy + r * sinf(theta), step_us);
        if (st != MOTION_OK) return st;

        float rr = (r > SEG_MM) ? r : SEG_MM;   /* keeps segments ~SEG_MM long */
        theta += SEG_MM / rr;
    }
    return MOTION_OK;
}

/* ================= Pattern engine (CORDIC) - from teammate ================= */
extern CORDIC_HandleTypeDef hcordic;   /* created by CubeMX in main.c */

#define PI_F        3.14159265f
#define Q31_SCALE   2147483648.0f      /* 2^31 */

static Pattern_Type_t active_pattern = PATTERN_NONE;
static uint32_t       pat_step_idx   = 0;
static float          pat_theta      = 0.0f;
static bool           auto_erase_en  = true;
static bool           is_erasing     = false;

void Motion_CordicInit(void)
{
    CORDIC_ConfigTypeDef sConfig = {0};
    sConfig.Function  = CORDIC_FUNCTION_COSINE;
    sConfig.Precision = CORDIC_PRECISION_6CYCLES;
    sConfig.Scale     = CORDIC_SCALE_0;
    sConfig.NbWrite   = CORDIC_NBWRITE_2;
    sConfig.NbRead    = CORDIC_NBREAD_2;
    sConfig.InSize    = CORDIC_INSIZE_32BITS;
    sConfig.OutSize   = CORDIC_OUTSIZE_32BITS;
    HAL_CORDIC_Configure(&hcordic, &sConfig);
}

static inline float wrap_pi(float theta)
{
    while (theta >= PI_F)  theta -= TWO_PI_F;
    while (theta < -PI_F)  theta += TWO_PI_F;
    return theta;
}

void Motion_PolarToXY(float theta_rad, float r_norm, float max_r_mm, float *x_mm, float *y_mm)
{
    float angle_norm = wrap_pi(theta_rad) / PI_F;
    if (angle_norm >= 1.0f)  angle_norm = 0.9999999f;
    if (angle_norm < -1.0f)  angle_norm = -1.0f;
    if (r_norm < 0.0f)  r_norm = 0.0f;
    if (r_norm >= 1.0f) r_norm = 0.9999999f;

    int32_t in_buf[2]  = { (int32_t)(angle_norm * Q31_SCALE), (int32_t)(r_norm * Q31_SCALE) };
    int32_t out_buf[2] = {0};
    HAL_CORDIC_CalculateZO(&hcordic, in_buf, out_buf, 1, 0);

    if (x_mm) *x_mm = ((float)out_buf[0] / Q31_SCALE) * max_r_mm;
    if (y_mm) *y_mm = ((float)out_buf[1] / Q31_SCALE) * max_r_mm;
}

Motion_Status_t Motion_MovePolar(float theta_rad, float r_mm, uint32_t step_us)
{
    float cx = TRAVEL_X_MM * 0.5f, cy = TRAVEL_Y_MM * 0.5f;
    float rmax = ((cx < cy) ? cx : cy) - EDGE_MARGIN_MM;
    if (r_mm > rmax) r_mm = rmax;
    float r_norm = (rmax > 0.0f) ? (r_mm / rmax) : 0.0f;
    float dx, dy;
    Motion_PolarToXY(theta_rad, r_norm, rmax, &dx, &dy);
    return Motion_MoveTo(cx + dx, cy + dy, step_us);
}

void Motion_SetAutoErase(bool enable) { auto_erase_en = enable; }
bool Motion_GetAutoErase(void)        { return auto_erase_en; }

void Motion_PatternStart(Pattern_Type_t pat)
{
    active_pattern = pat;
    pat_step_idx   = 0;
    pat_theta      = 0.0f;
    is_erasing = (auto_erase_en && pat != PATTERN_NONE && pat != PATTERN_SPIRAL);
}

static Motion_Status_t step_spiral_internal(float pitch_mm, float cx, float cy, float rmax,
                                            uint32_t step_us, bool *finished)
{
    if (pat_step_idx == 0) { pat_step_idx++; return Motion_MoveTo(cx, cy, step_us); }

    float r = pitch_mm * pat_theta / TWO_PI_F;
    if (r > rmax) { if (finished) *finished = true; return MOTION_OK; }

    Motion_Status_t st = Motion_MovePolar(pat_theta, r, step_us);
    float rr = (r > SEG_MM) ? r : SEG_MM;
    pat_theta += SEG_MM / rr;
    pat_step_idx++;
    return st;
}

Motion_Status_t Motion_PatternStep(uint32_t step_us, bool *finished)
{
    if (finished) *finished = false;
    if (!homed) return MOTION_NOT_HOMED;
    if (active_pattern == PATTERN_NONE) { if (finished) *finished = true; return MOTION_OK; }

    float cx = TRAVEL_X_MM * 0.5f, cy = TRAVEL_Y_MM * 0.5f;
    float rmax = ((cx < cy) ? cx : cy) - EDGE_MARGIN_MM;

    if (is_erasing) {
        bool erase_done = false;
        Motion_Status_t st = step_spiral_internal(4.5f, cx, cy, rmax, step_us, &erase_done);
        if (erase_done) { is_erasing = false; pat_step_idx = 0; pat_theta = 0.0f; }
        return st;
    }

    switch (active_pattern)
    {
        case PATTERN_SPIRAL:
            return step_spiral_internal(6.5f, cx, cy, rmax, step_us, finished);

        case PATTERN_ROSE:
        {
            const uint32_t total = 720; const float k = 5.0f;
            if (pat_step_idx > total) { if (finished) *finished = true; return MOTION_OK; }
            float theta = ((float)pat_step_idx / (float)total) * TWO_PI_F;
            float r_norm, unused;
            Motion_PolarToXY(k * theta, 0.9999999f, 1.0f, &r_norm, &unused);
            if (r_norm < 0.0f) { r_norm = -r_norm; theta += PI_F; }
            float dx, dy;
            Motion_PolarToXY(theta, r_norm, rmax, &dx, &dy);
            pat_step_idx++;
            return Motion_MoveTo(cx + dx, cy + dy, step_us);
        }

        case PATTERN_SPIROGRAPH:
        {
            const uint32_t total = 1400; const float turns = 5.0f;
            if (pat_step_idx > total) { if (finished) *finished = true; return MOTION_OK; }
            float t = ((float)pat_step_idx / (float)total) * (turns * TWO_PI_F);
            float x1, y1, x2, y2;
            Motion_PolarToXY(t, 0.62f, rmax, &x1, &y1);
            Motion_PolarToXY(-1.4f * t, 0.37f, rmax, &x2, &y2);
            pat_step_idx++;
            return Motion_MoveTo(cx + x1 + x2, cy + y1 + y2, step_us);
        }

        case PATTERN_STAR:
        {
            const uint32_t total = 800; const float points = 8.0f;
            if (pat_step_idx > total) { if (finished) *finished = true; return MOTION_OK; }
            float theta = ((float)pat_step_idx / (float)total) * TWO_PI_F;
            float wave, unused;
            Motion_PolarToXY(points * theta, 0.35f, 1.0f, &wave, &unused);
            float dx, dy;
            Motion_PolarToXY(theta, 0.64f + wave, rmax, &dx, &dy);
            pat_step_idx++;
            return Motion_MoveTo(cx + dx, cy + dy, step_us);
        }

        default:
            if (finished) *finished = true;
            return MOTION_OK;
    }
}

