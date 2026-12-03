package org.firstinspires.ftc.teamcode.subsystem.vision;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Limelight 视觉纠偏参数（Panels 可调）。
 *
 * Limelight 网页端设置要求：
 *  - AprilTag pipeline，开启 Full 3D / MegaTag1，ID 过滤按联盟设置（红 30-37，蓝 38-45）
 *  - field map：默认用"每个 CELL 都按自己朝上画"的地图（ftc2026BIOBUZZ.fmap，倾角 30°）；
 *    换成 HIVE 水平的地图时把 MAP_CELL_UP_TILT_DEG 改成 0
 *  - "Camera Pose in Robot Space" 填相机相对【云台转轴在地面的投影点】的位姿，
 *    yaw 取云台角度 = 0 时相机的朝向。这样 botpose 就是云台底座坐标系。
 */
@Configurable
public class LimelightConfig {

    // ---- 硬件 / pipeline ----
    public static String LIMELIGHT_NAME = "limelight";
    public static int RED_PIPELINE = 1;
    public static int BLUE_PIPELINE = 0;
    public static int POLL_RATE_HZ = 50;

    // ---- 帧过滤 ----
    public static long MAX_RESULT_AGE_MS = 200;
    /** 和 16095 同口径：fiducial.getTargetArea() * 100 >= 该值 */
    public static double MIN_TAG_AREA = 0.01;
    public static int MIN_TAGS = 1;
    public static double MAX_TAG_DISTANCE_M = 4.0;

    // ---- HIVE 几何（手册 9.6：转轴高 43.95 in）----
    public static double HIVE_PIVOT_HEIGHT_IN = 43.95;
    public static double MAX_SOLVE_TILT_DEG = 35.0;
    public static double LEVEL_TOLERANCE_DEG = 10.0;
    /**
     * field map 里每个 CELL 按"自己朝上"画时相对水平 HIVE 的倾角。
     * 30 = 当前的 ftc2026BIOBUZZ.fmap；0 = HIVE 水平的地图。
     */
    public static double MAP_CELL_UP_TILT_DEG = 30.0;
    /** |倾角| 超过该值才判断哪个 CELL 朝上 */
    public static double HIGH_TILT_THRESHOLD_DEG = 23.0;

    // ---- 坐标转换 ----
    /** FTC 场地坐标 → Pedro 坐标的旋转角，需实测确认（另一个可能是 +90） */
    public static double FTC_TO_PEDRO_ROTATION_DEG = -90.0;

    // ---- 纠偏门控（16095 的数值换成 inch）----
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
    /** false：只在 heading 偏差超过 HEADING_TRIGGER_DEG 时才纠 heading，平时信任里程计 heading */
    public static boolean ALWAYS_CORRECT_HEADING = false;

    /** TeleOp 里是否真的改写坐标。用测试 OpMode 验证无误前保持 false（只显示）。 */
    public static boolean APPLY_IN_TELEOP = false;

    private LimelightConfig() {
    }
}
