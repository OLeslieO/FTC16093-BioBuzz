package org.firstinspires.ftc.teamcode.subsystem.vision;

import com.bylazar.configurables.annotations.Configurable;


@Configurable
public class LimelightConfig {

    public static String LIMELIGHT_NAME = "limelight";
    public static int RED_PIPELINE = 1;
    public static int BLUE_PIPELINE = 0;
    public static int POLL_RATE_HZ = 50;

    public static long MAX_RESULT_AGE_MS = 200;
    public static double MIN_TAG_AREA = 0.01;
    public static int MIN_TAGS = 1;
    public static double MAX_TAG_DISTANCE_M = 4.0;

    public static double HIVE_PIVOT_HEIGHT_IN = 43.95;
    public static double MAX_SOLVE_TILT_DEG = 35.0;
    public static double LEVEL_TOLERANCE_DEG = 10.0;

    public static double MAP_CELL_UP_TILT_DEG = 30.0;
    public static double HIGH_TILT_THRESHOLD_DEG = 23.0;


    public static double FTC_TO_PEDRO_ROTATION_DEG = -90.0;

    public static double MAX_CHASSIS_SPEED_IN_S = 4.0;     // 10 cm/s
    public static double MAX_CHASSIS_TURN_DEG_S = 5.0;
    public static double MAX_TURRET_RATE_DEG_S = 20.0;
    public static double POSITION_TRIGGER_IN = 4.0;        // 10 cm
    public static double HEADING_TRIGGER_DEG = 15.0;
    public static double AIM_TRIGGER_DEG = 2.0;
    public static double MAX_SPREAD_IN = 1.2;              // 3 cm
    public static double MAX_SPREAD_DEG = 2.0;
    public static int CONFIRM_FRAMES = 3;
    public static long COOLDOWN_MS = 300;
    public static boolean ALWAYS_CORRECT_HEADING = false;

    public static boolean APPLY_IN_TELEOP = false;

    /** true：只用本联盟 HIVE 的 tag（红 30-37 / 蓝 38-45），看到对方 tag 的帧整帧丢弃 */
    public static boolean ONLY_OWN_HIVE = true;

    private LimelightConfig() {
    }
}
