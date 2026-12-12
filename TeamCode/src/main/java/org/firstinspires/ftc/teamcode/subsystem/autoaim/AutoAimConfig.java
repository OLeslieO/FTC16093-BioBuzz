package org.firstinspires.ftc.teamcode.subsystem.autoaim;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class AutoAimConfig {


    public static String SERVO_NAME_0 = "lalaR";
    public static String SERVO_NAME_1 = "lalaL";

    public static boolean SERVO_REVERSED_0 = false;
    public static boolean SERVO_REVERSED_1 = false;

    public static String ENCODER_NAME = "preShooter";

    public static boolean ENCODER_REVERSED = false;

    public static double ENCODER_CPR = 8192.0;

    public static double ENCODER_TO_TURRET = 0.569;
    // 舵机→云台齿轮：舵机端 108 齿，云台端 107 齿（旧版是 舵机 3 : 云台 4）

    public static double ticksPerTurretRev() {
        return ENCODER_CPR / ENCODER_TO_TURRET;
    }

    public static double ZERO_OFFSET_DEG = 0.0;

    public static double MIN_ANGLE_DEG = -175.0;
    public static double MAX_ANGLE_DEG = 175.0;

    public static double LIMIT_MARGIN_DEG = 3.0;

    public static double PIVOT_OFFSET_FORWARD_IN = 0.0;
    public static double PIVOT_OFFSET_LEFT_IN = 0.0;

    public static double YAW_TRIM_DEG = 0.0;


    /**
     * 舵机位置每变化 1.0，云台转多少度。
     * Axon 舵机行程设为 350°（PWM 500~2500us），齿轮 舵机 108 : 云台 107
     * → 350 × 108/107 ≈ 353.3。按规格推算，上车后用 TurretPositionServoTest MODE 4 标定。
     */
    public static double TURRET_DEG_PER_POS = 353.3;
    public static double CENTER_POS = 0.5;

    public static double PWM_MIN_US = 500.0;
    public static double PWM_MAX_US = 2500.0;

    public static double SERVO_1_TRIM = 0.0;

    public static double SERVO_LEAD_TIME = 0.05;

    public static double MAX_TURRET_VEL = 0.0;

    public static double TRIM_KI = 0.0;
    public static double TRIM_WINDOW_DEG = 3.0;
    public static double TRIM_MAX_DEG = 5.0;

    public static double DEADBAND_DEG = 0.5;

    public static double FF_DEADBAND = 0.05;

    public static double VEL_FILTER_ALPHA = 0.5;


    public static double CHASSIS_VEL_FILTER_ALPHA = 0.3;

    public static double CHASSIS_ACCEL_FILTER_ALPHA = 0.4;

    public static double OMEGA_FILTER_ALPHA = 0.1;

    public static double POSE_LATENCY = 0.015;


    public static double FORWARD_BRAKE_DECEL = 30.0;

    public static double LATERAL_BRAKE_DECEL = 50.0;

    public static double BRAKE_PREDICTION_WEIGHT = 0.55;


    public static double SHOOT_DELAY = 0.08;

    public static double VELOCITY_INHERITANCE = 1.0;

    public static int LEAD_ITERATIONS = 3;

    public static double[] FLIGHT_DIST_IN = {24.0, 48.0, 72.0, 96.0, 120.0, 144.0};
    public static double[] FLIGHT_TIME_SEC = {0.45, 0.55, 0.65, 0.75, 0.85, 0.95};

    public static double MAX_SHOOT_SPEED = 60.0;

    public static double MAX_STATIONARY_SHOOT_SPEED = 5.0;


    public static double AIM_HALF_WIDTH_IN = 4.0;

    public static double MIN_LOCK_TOLERANCE_DEG = 1.0;
    public static double MAX_LOCK_TOLERANCE_DEG = 10.0;
    public static double LOCK_MAX_RATE_ERROR_DEG = 30.0;

    private AutoAimConfig() {
    }
}
