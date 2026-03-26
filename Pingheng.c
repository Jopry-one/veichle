#include "Pingheng.h"

balance_ctrl_t g_balance_ctrl;
float servo_offset = 0.0f;


static float balance_clampf(float value, float low, float high)
{
    if(value < low)
    {
        return low;
    }
    if(value > high)
    {
        return high;
    }
    return value;
}


static float balance_pd_solve(balance_pd_t *pd, float error)
{
    float derivative;
    float output;

    derivative = (error - pd->prev_error) / pd->dt;
    output = pd->kp * error + pd->kd * derivative;

    pd->prev_error = error;
    return balance_clampf(output, -pd->out_limit, pd->out_limit);
}


static float balance_angle_diff(float target_deg, float current_deg)
{
    float diff_deg;

    diff_deg = target_deg - current_deg;
    if(diff_deg > 180.0f)
    {
        diff_deg -= 360.0f;
    }
    if(diff_deg < -180.0f)
    {
        diff_deg += 360.0f;
    }
    return diff_deg;
}


void Balance_Init(void)
{
    memset(&g_balance_ctrl, 0, sizeof(g_balance_ctrl));

    // Roll angle loop (outer, slower): maps angle error to desired roll rate.
    g_balance_ctrl.angle_pd.kp = 207.0f;
    g_balance_ctrl.angle_pd.kd = 0.0f;
    g_balance_ctrl.angle_pd.dt = 0.02f;
    g_balance_ctrl.angle_pd.out_limit = 600.0f;

    // Roll rate loop (inner, faster): maps rate error to steering servo offset.
    g_balance_ctrl.rate_pd.kp = 0.440f;
    g_balance_ctrl.rate_pd.kd = 0.0f;
    g_balance_ctrl.rate_pd.dt = 0.005f;
    g_balance_ctrl.rate_pd.out_limit = 85.0f;

    // Heading loop: maps yaw error to target roll angle.
    g_balance_ctrl.turn_pd.kp = 1.20f;
    g_balance_ctrl.turn_pd.kd = 0.02f;
    g_balance_ctrl.turn_pd.dt = 0.025f;
    g_balance_ctrl.turn_pd.out_limit = 20.0f;

    // Two-loop mode direct controller: roll angle error -> servo offset.
    g_balance_ctrl.direct_servo_pd.kp = 8.0f;
    g_balance_ctrl.direct_servo_pd.kd = 0.05f;
    g_balance_ctrl.direct_servo_pd.dt = 0.005f;
    g_balance_ctrl.direct_servo_pd.out_limit = 70.0f;

    g_balance_ctrl.target_roll_deg = 0.05f;
    g_balance_ctrl.target_roll_rate_dps = 0.0f;

    g_balance_ctrl.roll_rate_after_fliter = 0.0f;
    g_balance_ctrl.roll_rate_fliter_alpha = 0.1f;
    g_balance_ctrl.Roll_after_filter = 0.0f;

    g_balance_ctrl.target_yaw_deg = 0.0f;
    g_balance_ctrl.turn_rate_cmd = 0.0f;

    g_balance_ctrl.servo_center = SERVO_CENTER;
    g_balance_ctrl.servo_cmd = SERVO_CENTER;
//    g_balance_ctrl.servo_left_limit = SERVO_L_MAX;
//    g_balance_ctrl.servo_right_limit = SERVO_R_MAX;

    g_balance_ctrl.enable = 1;
    g_balance_ctrl.mode = BALANCE_MODE_THREE_LOOP;

    Servo_Init(g_balance_ctrl.servo_center);
}
// Set servo command with saturation and direction handling.
void Balance_SetEnable(uint8 enable)
{
    g_balance_ctrl.enable = enable;
}


void Balance_SetMode(uint8 mode)
{
    g_balance_ctrl.mode = mode;
}


void Balance_SetTargetRoll(float target_roll_deg)
{
    // Protect the robot from excessive lean command.
    g_balance_ctrl.target_roll_deg = balance_clampf(target_roll_deg, -15.0f, 15.0f);
}

// Reset yaw target, typically called when re-locking heading to avoid derivative kick.
// This is a simple way to prevent a large sudden error in the yaw loop 
//when the heading is re-locked, which could otherwise cause a large transient in the roll command and potentially destabilize the robot. 
//By resetting the target yaw to the current yaw and clearing the turn rate command and previous error, we ensure a smooth transition when re-locking the heading.
void Balance_ResetYawTarget(float target_yaw_deg)
{
    // Reset yaw loop state to avoid derivative kick when re-locking heading.
    g_balance_ctrl.target_yaw_deg = target_yaw_deg;
    g_balance_ctrl.turn_rate_cmd = 0.0f;
    g_balance_ctrl.turn_pd.prev_error = 0.0f;
}


void Balance_TurnOuterLoop_25ms(void)
{
    float yaw_error_deg;
    float target_roll_angle;

    if(!g_balance_ctrl.enable)
    {
        g_balance_ctrl.target_roll_deg = 0.0f;
        return;
    }

    // Integrate commanded yaw rate, then close yaw error loop.
    g_balance_ctrl.target_yaw_deg += g_balance_ctrl.turn_rate_cmd * g_balance_ctrl.turn_pd.dt;
    yaw_error_deg = balance_angle_diff(g_balance_ctrl.target_yaw_deg, imu_Angle.Yaw);
    target_roll_angle = balance_pd_solve(&g_balance_ctrl.turn_pd, yaw_error_deg);

    Balance_SetTargetRoll(target_roll_angle);
}


void Balance_OuterLoop_20ms(void)
{
    float roll_raw;
    float roll_filtered;
    float roll_error;

    // Mild LPF to attenuate IMU noise in roll feedback.
    roll_raw = imu_Angle.Roll;
    g_balance_ctrl.Roll_after_filter += 0.05f * (roll_raw - g_balance_ctrl.Roll_after_filter);
    roll_filtered = g_balance_ctrl.Roll_after_filter;

    if(!g_balance_ctrl.enable)
    {
        g_balance_ctrl.target_roll_rate_dps = 0.0f;
        return;
    }

    if(BALANCE_MODE_THREE_LOOP == g_balance_ctrl.mode)
    {
        roll_error = g_balance_ctrl.target_roll_deg - roll_filtered;
        g_balance_ctrl.target_roll_rate_dps = balance_pd_solve(&g_balance_ctrl.angle_pd, roll_error);
    }
    else
    {
        // In two-loop mode, inner loop directly controls servo from angle error.
        g_balance_ctrl.target_roll_rate_dps = 0.0f;
    }
}


void Balance_InnerLoop_5ms(void)
{
    float roll_rate_raw_dps;
    float roll_rate_dps;
    float rate_error;
    float roll_error;

    if(!g_balance_ctrl.enable)
    {
        g_balance_ctrl.servo_cmd = g_balance_ctrl.servo_center;
        zzz(g_balance_ctrl.servo_cmd);
        return;
    }

    if(BALANCE_MODE_TWO_LOOP == g_balance_ctrl.mode)
    {
        // Direct two-loop: roll error -> servo offset.
        roll_error = g_balance_ctrl.target_roll_deg - g_balance_ctrl.Roll_after_filter;
        servo_offset = balance_pd_solve(&g_balance_ctrl.direct_servo_pd, roll_error);
    }
    else
    {
        // Three-loop: rate error -> servo offset.
        roll_rate_raw_dps = imu_data.GX * RAD_TO_DEG;
        g_balance_ctrl.roll_rate_after_fliter += g_balance_ctrl.roll_rate_fliter_alpha * (roll_rate_raw_dps - g_balance_ctrl.roll_rate_after_fliter);
        roll_rate_dps = g_balance_ctrl.roll_rate_after_fliter;

        rate_error = g_balance_ctrl.target_roll_rate_dps - roll_rate_dps;
        servo_offset = balance_pd_solve(&g_balance_ctrl.rate_pd, rate_error);
    }

    g_balance_ctrl.servo_cmd = g_balance_ctrl.servo_center + servo_offset;
    g_balance_ctrl.servo_cmd = balance_clampf(g_balance_ctrl.servo_cmd,SERVO_L_MAX,SERVO_R_MAX);

    //    g_balance_ctrl.servo_cmd = balance_clampf(g_balance_ctrl.servo_cmd,
//                                              g_balance_ctrl.servo_left_limit,
//                                              g_balance_ctrl.servo_right_limit);
    zzz(g_balance_ctrl.servo_cmd);
}


