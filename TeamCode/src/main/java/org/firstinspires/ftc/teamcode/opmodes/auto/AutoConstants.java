package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

@Configurable
public class AutoConstants {

    public static class FieldPoint {
        public double x;
        public double y;
        public double h;

        public FieldPoint(double x, double y, double h) {
            this.x = x;
            this.y = y;
            this.h = h;
        }

        public Pose pose() {
            return pose(h);
        }

        public Pose pose(double headingDeg) {
            return POSE.of(x, y, headingDeg);
        }
    }

    private static final PoseFactory POSE = PoseFactory.degrees();

    // ================= 起点 =================

    /** 起点（下方）。 */
    public static FieldPoint START_BOT_VER = new FieldPoint(55.6255, 6.6967, 90);
    public static FieldPoint START_BOT_STRAFE = new FieldPoint(54.13,6.65,180);

    // ================= 中间一排 =================

    /** startToPrepmid 终点：中间一排吸球准备点。 */
    public static FieldPoint PREP_MID = new FieldPoint(21.46, 46.73, 180);
    /** prepmidToFlowermid 终点：中间一排吸球终点。 */
    public static FieldPoint FLOWER_MID = new FieldPoint(15.4, 47.09, 180);
    public static FieldPoint FLOWER_MID_SHAKE = new FieldPoint(16.3, 47.09, 180);

    /** flowermidToPrepmid 终点：吸完退回的准备点。 */
    public static FieldPoint PREP_MID_2 = new FieldPoint(20.35, 46.26, 180);

    // ================= 射球点 =================

    /** prepmidToShoottop 终点：上方射球点。 */
    public static FieldPoint SHOOT_TOP = new FieldPoint(51.73, 117.43, 30);
    /** prepmidToShoottop 控制点。 */
    public static FieldPoint CTRL_PREP_MID_TO_SHOOT_TOP = new FieldPoint(25.8934, 115.0229, 0);
    /** loadbotToShoottop 终点：第二次上方射球点。 */
    public static FieldPoint SHOOT_TOP_2 = new FieldPoint(53.46, 122.486, -90);

    // ================= 上方一排 ===============

    /** shoottopToPreptop 终点：上方吸球准备点。 */
    public static FieldPoint PREP_TOP = new FieldPoint(52.95,122.2, 90);
    /** preptopToFlowertop 终点：上方吸球终点。 */
    public static FieldPoint FLOWER_TOP = new FieldPoint(47.19, 124.8, 90);
    public static FieldPoint FLOWER_TOP_SHAKE = new FieldPoint(47.19, 124.2, 90);

    // ================= 下方装填区 =================
    public static FieldPoint CTRL_FLOWERTOP_PREPBOT_1 = new FieldPoint(23.3503, 126.6348, 0);
    public static FieldPoint CTRL_FLOWERTOP_PREPBOT_2 = new FieldPoint(33.8294, 26.9064, 0);
    /** flowertopToPrepbot 分段朝向：前多少比例保持 90°，之后再转向 -90°。 */
    public static double FLOWERTOP_PREPBOT_HOLD_T = 0.15;

    public static FieldPoint CTRL_LOAD_SHOOT = new FieldPoint(33.91, 28.18, 0);




    /** flowertopToPrepbot 终点：装填区准备点。 */
    public static FieldPoint PREP_BOT = new FieldPoint(9.88, 20.14, 270);
    /** prepbotToLoadbot 终点：装填区。 */
    public static FieldPoint LOAD_BOT = new FieldPoint(9.88, 8.0, -270);

    // ================= 下方装填区 2（Full2TipV666） =================

    /** startToPrepbot2 终点：装填区 2 准备点。 */
    public static FieldPoint PREP_BOT_2 = new FieldPoint(22.428, 7, 180);
    /** prepbot2ToLoadbot2 终点：装填区 2。 */
    public static FieldPoint LOAD_BOT_2 = new FieldPoint(11.02, 7, 180);

    // ================= Full2TipV666 专用点 =================

    /** shoottop2ToFlowertop 终点：上方一排吸球终点（V666）。 */
    public static FieldPoint FLOWER_TOP_V666 = new FieldPoint(46.6466, 131.5903, 90);
    /** shoottop2ToPrepmid 终点：中间一排吸球准备点（V666）。 */
    public static FieldPoint PREP_MID_V666 = new FieldPoint(16.5984, 46.7024, 180);
    /** prepmidToFlowermid 终点：中间一排吸球终点（V666）。 */
    public static FieldPoint FLOWER_MID_V666 = new FieldPoint(10.7749, 46.7181, 180);
    /** shoottop2ToPark 终点（V666）。 */
    public static FieldPoint PARK_V666 = new FieldPoint(12.28, 99, 180);

    // ================= Full2TipV666 控制点 =================

    /** loadbot2ToShoottop2 控制点。 */
    public static FieldPoint CTRL_LOAD_BOT_2_TO_SHOOT_TOP_2 = new FieldPoint(34.0299, 121.7004, 0);
    /** shoottop2ToPrepmid 控制点。 */
    public static FieldPoint CTRL_SHOOT_TOP_2_TO_PREP_MID = new FieldPoint(33.6595, 121.7533, 0);
    /** flowermidToShoottop2 控制点。 */
    public static FieldPoint CTRL_FLOWER_MID_TO_SHOOT_TOP_2 = new FieldPoint(34.0384, 121.3177, 0);

    // ================= TopPreloadPark =================

    /** TopPreloadPark 起点（上方）。 */
    public static FieldPoint START_TOP = new FieldPoint(66.26, 131.69, -90);
    /** shoottoppreloadToPark 终点。 */
    public static FieldPoint PARK_TOP_PRELOAD = new FieldPoint(12.36, 118.7, 180);
    /** shoottoppreloadToPark 控制点。 */
    public static FieldPoint CTRL_START_TOP_TO_PARK = new FieldPoint(57.0962, 118.0968, 0);

    // ================= 停车点 =================

    /** shoottopToPark 终点。 */
    public static FieldPoint PARK = new FieldPoint(12.48, 115.94, 180);

    private AutoConstants() {
    }
}
