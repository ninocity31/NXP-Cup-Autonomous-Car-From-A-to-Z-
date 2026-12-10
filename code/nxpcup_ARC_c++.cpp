/*
 * NXP Cup - Autonomous Line Following Car
 * Platform : RDDRONE-CUPK64 (MK64FN1M0VLL12) + Pixy2 over SPI1
 * Author   : MOURADI Souhail
 *
 * Noise filtering, emergency stop, servo saver, PID with integral decay,
 * apex targeting, electronic differential.
 */

extern "C" {
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "board.h"
#include "peripherals.h"
#include "pin_mux.h"
#include "clock_config.h"
#include "MK64F12.h"
#include "fsl_debug_console.h"
#include "Modules/mTimer.h"
#include "Modules/mCpu.h"
#include "Modules/mSwitch.h"
#include "Modules/mSpi.h"
#include "Modules/mDelay.h"
}

#include "Pixy/Pixy2SPI_SS.h"


/* ---- Perception ---------------------------------------------------------- */

/* Vectors shorter than this are glare or track seams, not lane edges. */
#define MIN_LINE_LENGTH     12.0f

/* Pixy2 line-tracking frame is 78 x 51, not the sensor's native resolution. */
#define SCREEN_W            78.0f

/* Optical centre measured on track. Theoretical value is 39.0. */
#define CENTER_X            37.00f

/* Measured lane width in Pixy pixels. Used to rebuild a missing edge. */
#define TRACK_WIDTH_STD     44.22f

/* ---- Speed --------------------------------------------------------------- */

#define MAX_SPEED           0.60f
#define CORNER_SPEED        0.35f
#define SINGLE_LINE_SPEED   0.40f

/* ---- Steering ------------------------------------------------------------ */

#define KP_STEER            0.04f
#define KD_STEER            0.040f
#define KI_STEER            0.00f

/* Pixels to shift the target into the corner. 0 disables apex targeting. */
#define APEX_OFFSET         0.00f

#define DIFF_STRENGTH       0.17f

/* ---- Servo protection ---------------------------------------------------- */

#define DEAD_BAND           2.00f
#define SERVO_MAX_LIMIT     1.00f
#define SERVO_OFFSET        -0.1f

/* ---- Safety -------------------------------------------------------------- */

/* Cycles without a valid line before propulsion is cut. 10 cycles ~ 100 ms. */
#define LOST_TIMEOUT        10


typedef struct { float x, y; } Point_t;
typedef struct { Point_t head, tail; float length, angle; bool valid; } LineData_t;
typedef struct { float curvature; } CarState_t;


float getLength(Point_t p1, Point_t p2) {
    return sqrtf(powf(p2.x - p1.x, 2) + powf(p2.y - p1.y, 2));
}

float getAngle(Point_t head, Point_t tail) {
    float dy = tail.y - head.y;
    float dx = head.x - tail.x;
    if (dy < 0.1f) return 0.0f;
    return dx / dy;
}


/*
 * Builds the left and right lane edges from the raw Pixy2 vectors.
 *
 * getAllFeatures() returns a BITMASK of the feature types it found
 * (LINE_VECTOR = 0x01), not a vector count. Using its return value as the loop
 * bound makes the loop run exactly once no matter how many vectors the camera
 * detected, so only vectors[0] is ever examined and lane centring can never
 * work. The real count is pixy.line.numVectors.
 */
void AnalyzeTrack(Pixy2SPI_SS &pixy, LineData_t *left, LineData_t *right) {

    pixy.line.getAllFeatures(LINE_VECTOR, 1);

    int nb = pixy.line.numVectors;

    left->valid = false; left->length = 0; right->valid = false; right->length = 0;
    int bestLeftY = -1, bestRightY = -1;

    if (nb > 0) {
        for (int i = 0; i < nb; i++) {
            float x0 = pixy.line.vectors[i].m_x0; float y0 = pixy.line.vectors[i].m_y0;
            float x1 = pixy.line.vectors[i].m_x1; float y1 = pixy.line.vectors[i].m_y1;

            float len = sqrtf(powf(x1 - x0, 2) + powf(y1 - y0, 2));

            if (len < MIN_LINE_LENGTH) {
                continue;
            }

            float mx = (x0 + x1) / 2.0f;
            float my = y0;

            /* Winner takes all: keep only the candidate closest to the bumper,
             * so the PID reacts to the road under the wheels rather than the
             * road two metres ahead. */
            if (mx < CENTER_X) {
                if (my > bestLeftY) {
                    left->tail = {x0, y0}; left->head = {x1, y1};
                    left->length = len;
                    left->angle  = getAngle(left->head, left->tail);
                    left->valid  = true; bestLeftY = my;
                }
            } else {
                if (my > bestRightY) {
                    right->tail = {x0, y0}; right->head = {x1, y1};
                    right->length = len;
                    right->angle  = getAngle(right->head, right->tail);
                    right->valid  = true; bestRightY = my;
                }
            }
        }
    }
}


/*
 * Ultrasonic echo edge interrupt (PTB11).
 *
 * Unfinished. To complete: read the pin state, start a timer on the rising
 * edge, stop it on the falling edge, and convert the pulse width to a distance
 * (cm = microseconds / 58).
 */
#ifndef SDK_ISR_EXIT_BARRIER
#define SDK_ISR_EXIT_BARRIER __DSB()
#endif

void PORTB_IRQHandler(void)
{
    if ((1U << BOARD_ULTRASONIC_ECHO_PIN) & PORT_GetPinsInterruptFlags(BOARD_ULTRASONIC_ECHO_PORT))
    {
        PORT_ClearPinsInterruptFlags(BOARD_ULTRASONIC_ECHO_PORT, (1U << BOARD_ULTRASONIC_ECHO_PIN));
    }

    SDK_ISR_EXIT_BARRIER;
}


int main(void)
{
    mCpu_Setup(); mSwitch_Setup(); mSwitch_Open(); mSpi_Setup(); mSpi_Open();
    mDelay_Setup(); mDelay_Open(); mTimer_Setup(); mTimer_Open();

    Pixy2SPI_SS pixy;
    pixy.init();
    pixy.setLED(0, 0, 0);

    LineData_t LineL, LineR;
    CarState_t Car;

    float error = 0, prevError = 0, integral = 0;
    float lastKnownCurvature = 0.0f;
    float lastValidCenterPos = CENTER_X;
    float filteredSteering = 0.0f;

    bool singleLineMode = false;
    int lostCounter = 0;

    printf("Safety System Active (Filter + Auto-Stop).\n");

    for (;;)
    {
        AnalyzeTrack(pixy, &LineL, &LineR);

        if (!LineL.valid && !LineR.valid) {
            lostCounter++;
        } else {
            lostCounter = 0;
        }

        bool emergencyStop = (lostCounter > LOST_TIMEOUT);

        /* Curvature is predicted from the shape of the lane, not from the
         * current error. Perspective shortens the inside edge first, so the
         * length asymmetry moves before the car is off-centre. */
        float curvatureRaw = 0.0f;

        if (!emergencyStop) {
            if (LineL.valid && LineR.valid) {
                singleLineMode = false;
                float lengthAsymmetry = (LineL.length - LineR.length) / (LineR.length + LineL.length + 1.0f);
                float angleMean = (LineL.angle + LineR.angle) / 2.0f;
                curvatureRaw = (angleMean * 0.6f) + (lengthAsymmetry * 1.6f);
            }
            else if (LineL.valid) {
                singleLineMode = true;
                curvatureRaw = LineL.angle + 0.2f;
            }
            else if (LineR.valid) {
                singleLineMode = true;
                curvatureRaw = LineR.angle - 0.2f;
            }
            else {
                curvatureRaw = lastKnownCurvature;
            }
            lastKnownCurvature = (lastKnownCurvature * 0.5f) + (curvatureRaw * 0.5f);
        }
        Car.curvature = lastKnownCurvature;


        /* With one edge missing, rebuild the centre from the known lane width
         * plus a bias that pushes the car away from the edge it can still see. */
        float centerPos = CENTER_X;

        if (LineL.valid && LineR.valid) {
            centerPos = (LineL.tail.x + LineR.tail.x) / 2.0f;
            lastValidCenterPos = centerPos;
        }
        else if (LineL.valid) {
            centerPos = LineL.tail.x + (TRACK_WIDTH_STD / 2.0f) + 5.0f;
            lastValidCenterPos = centerPos;
        }
        else if (LineR.valid) {
            centerPos = LineR.tail.x - (TRACK_WIDTH_STD / 2.0f) - 5.0f;
            lastValidCenterPos = centerPos;
        }
        else {
            centerPos = lastValidCenterPos;
        }

        /* The offset is subtracted, so its sign is opposite to the turn. */
        float targetOffset = 0.0f;
        if (Car.curvature > 0.35f) targetOffset = -APEX_OFFSET;
        else if (Car.curvature < -0.35f) targetOffset = APEX_OFFSET;

        error = (centerPos - CENTER_X) - targetOffset;

        /* Below the deadband the error is pixel quantisation noise. Correcting
         * it makes the servo buzz and overheat without moving the car. */
        if (fabs(error) < DEAD_BAND) {
            error = 0.0f;
            integral *= 0.8f;
        }

        float speedTarget = 0.0f;

        if (emergencyStop) {
            speedTarget = 0.0f;
            error = 0.0f;
        }
        else if (singleLineMode) {
            speedTarget = SINGLE_LINE_SPEED;
        }
        else {
            float curveSeverity = fabsf(Car.curvature);
            speedTarget = MAX_SPEED - (curveSeverity * (MAX_SPEED - CORNER_SPEED) * 1.2f);
            if(speedTarget < CORNER_SPEED) speedTarget = CORNER_SPEED;
        }

        float P = error * KP_STEER;
        float D = (error - prevError) * KD_STEER;

        /* Decaying the integral instead of only accumulating it clears the
         * memory of a long corner, which is what makes the car keep steering
         * on the straight that follows. */
        integral = integral * 0.90f;
        integral += error * KI_STEER;

        if (integral > 0.15f) integral = 0.15f;
        if (integral < -0.15f) integral = -0.15f;

        float rawSteering = P + D + integral;
        prevError = error;

        filteredSteering = (filteredSteering * 0.4f) + (rawSteering * 0.6f);

        if (filteredSteering > SERVO_MAX_LIMIT) filteredSteering = SERVO_MAX_LIMIT;
        if (filteredSteering < -SERVO_MAX_LIMIT) filteredSteering = -SERVO_MAX_LIMIT;

        if (mSwitch_ReadSwitch(kSw1) && mSwitch_ReadSwitch(kSw2))
        {
            float mLeft  = speedTarget + (filteredSteering * DIFF_STRENGTH);
            float mRight = speedTarget - (filteredSteering * DIFF_STRENGTH);

            if (emergencyStop) {
                mLeft = 0.0f;
                mRight = 0.0f;
            }

            if (mLeft > 1.0f) mLeft = 1.0f;
            if (mLeft < 0.0f) mLeft = 0.0f;

            if (mRight > 1.0f) mRight = 1.0f;
            if (mRight < 0.0f) mRight = 0.0f;

            mTimer_SetMotorDuty(mLeft, mRight);
        }
        else
        {
            mTimer_SetMotorDuty(0, 0);
            integral = 0; filteredSteering = 0; lostCounter = 0;
        }

        /* Steering is inverted relative to the differential. Channel is board
         * dependent: FTM2_CH0 is PTB18, FTM2_CH1 is PTB19. */
        if (mSwitch_ReadSwitch(kSw3))
            mTimer_SetServoDuty(1, -filteredSteering + SERVO_OFFSET);
        else
            mTimer_SetServoDuty(1, SERVO_OFFSET);

        if (emergencyStop) {
            pixy.setLED(255, 0, 0);         /* red   - stopped, no line found */
        }
        else if (singleLineMode) {
            pixy.setLED(0, 0, 255);         /* blue  - one edge only */
        }
        else {
            pixy.setLED(0, 255, 0);         /* green - both edges tracked */
        }

        /* Analog servos overheat above ~100 Hz refresh. This delay sets the
         * whole control loop period and is not optional. */
        mDelay_DelayMs(10);
    }

    return 0;
}
