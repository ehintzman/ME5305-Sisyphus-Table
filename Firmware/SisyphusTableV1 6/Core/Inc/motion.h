/*
 * motion.h  --  Simple blocking CoreXY motion for the Sisyphus table (Tier 1)
 *
 * Needs these CubeMX labels (already in your project except STEP_A / STEP_B):
 *   STEP_A (PA5)  GPIO_Output     <-- change from TIM2_CH1
 *   STEP_B (PA6)  GPIO_Output     <-- change from TIM3_CH1
 *   DIR_A (PC0), DIR_B (PC1), EN (PC2, active low)
 *   LIMIT_X (PC9), LIMIT_Y (PA8)  pull-up, pressed = 0
 *   SW_MODE (PA0)                 1 = kill (motors off), same as your bring-up test
 */
#ifndef MOTION_H
#define MOTION_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* ===================== MACHINE CONFIG: CHECK THESE ===================== */

/* 1/8 microstep: 200*8 = 1600 steps/rev.
 * GT2 belt, 2 mm pitch. 20-tooth pulley -> 40 mm/rev -> 40 steps/mm.
 * COUNT YOUR PULLEY TEETH:  STEPS_PER_MM = 1600 / (teeth * 2)            */
#define STEPS_PER_MM      40.0f

/* Usable travel measured FROM the switch click point to the far hard stop.
 * PLACEHOLDERS - measure on the real table and update.                    */
#define TRAVEL_X_MM       300.0f
#define TRAVEL_Y_MM       300.0f
#define EDGE_MARGIN_MM    5.0f    /* never go closer than this to either end */

/* Speed = time per step tick. 1000 us -> 1 kHz -> 25 mm/s at 40 steps/mm.
 * No acceleration, so start slow. If motors skip/stall, make these BIGGER. */
#define DRAW_STEP_US      1000u
#define HOME_STEP_US      1500u

#define HOME_BACKOFF_MM   3.0f    /* back off after the switch clicks       */
#define X_CLEAR_MM        20.0f   /* move X away from its switch before homing Y */

/* Direction calibration - see README. Run the jog test and set these.     */
#define SWAP_XY           0
#define INVERT_X          0
#define INVERT_Y          0

/* ======================================================================= */

typedef enum {
    MOTION_OK = 0,
    MOTION_ABORTED,       /* kill switch, or a limit switch hit unexpectedly */
    MOTION_HOME_FAIL,     /* switch never clicked, or never released       */
    MOTION_NOT_HOMED
} Motion_Status_t;

void            Motion_Init(void);
void            Motion_Enable(bool on);            /* false = motors free, loses position */
bool            Motion_IsHomed(void);
void            Motion_GetPos(float *x_mm, float *y_mm);

Motion_Status_t Motion_Home(void);                 /* Y first, then X */
Motion_Status_t Motion_Jog(float dx_mm, float dy_mm, uint32_t step_us);   /* relative, no homing needed */
Motion_Status_t Motion_MoveTo(float x_mm, float y_mm, uint32_t step_us);  /* absolute, needs homing */
Motion_Status_t Motion_Spiral(float pitch_mm, uint32_t step_us);          /* centre -> outward */

typedef enum {
    PATTERN_NONE = 0, PATTERN_SPIRAL, PATTERN_ROSE, PATTERN_SPIROGRAPH, PATTERN_STAR, PATTERN_COUNT
} Pattern_Type_t;

void            Motion_CordicInit(void);
void            Motion_PolarToXY(float theta_rad, float r_norm, float max_r_mm, float *x_mm, float *y_mm);
Motion_Status_t Motion_MovePolar(float theta_rad, float r_mm, uint32_t step_us);
void            Motion_SetAutoErase(bool enable);
bool            Motion_GetAutoErase(void);
void            Motion_PatternStart(Pattern_Type_t pat);
Motion_Status_t Motion_PatternStep(uint32_t step_us, bool *finished);


#endif /* MOTION_H */
