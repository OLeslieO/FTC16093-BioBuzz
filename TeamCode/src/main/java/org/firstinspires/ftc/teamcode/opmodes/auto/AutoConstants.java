package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

@Configurable
public final class AutoConstants {
    // 公共动作时间（毫秒）
    public static double SPIN_UP_MS = 1500;
    public static double GATE_TO_FEED_DELAY_MS = 200; // 与 TeleOp Solo 一致，先开门再送球
    // *_GATE_MS 表示实际送球时长，不含开门等待。
    public static double PRELOAD_GATE_MS = 700;
    public static double START_TO_LOAD_TIMEOUT_MS = 1900;
    public static double LOAD_BOT_MS = 600;
    public static double SHOOT_TOP_TO_FLOWER_TOP_TIMEOUT_MS = 3800;
    public static double SHOOT_TOP_TO_FLOWER_TOP_TIMEOUT_MS_FALCON = 1700;

    public static double FLOWER_TOP_WAIT_MS = 700;
    public static double PREP_MID_TO_FLOWER_MID_TIMEOUT_MS = 1000;
    public static double FLOWER_DOWN_MS = 600;
    public static double FLOWER_MID_MS = 600;
    public static double SETTLE_MS = 1000;
    public static double SHOOT_GATE_MS = 700;

    // 仅起点到装填区的最大速度比例，1.0 为全速。
    public static double START_TO_LOAD_SPEED_SCALE = 0.8;

    // 装填区到上方射球点的行程比例（0～1），数值越小，铲子越早放下。
    public static double LOAD_TO_TOP_FLOWER_DOWN_PROGRESS = 0.70;

    // 点位格式为 (x 英寸, y 英寸, 航向角度)。CTRL 为贝塞尔控制点，只使用 x 和 y。
    // 2tip 和 3tip 共用起点、装填、上排和中排点位。
    public static FieldPoint START = new FieldPoint(33.39, 8.46, 180);
    public static FieldPoint LOAD = new FieldPoint(7.06, 7.64, 180);
    public static FieldPoint CTRL_LOAD_TO_TOP_1 = new FieldPoint(22.4636, 19.5724, 0);
    public static FieldPoint CTRL_LOAD_TO_TOP_2 = new FieldPoint(27.12, 119, 0);
    public static FieldPoint SHOOT_TOP = new FieldPoint(34.21, 123.19, 90);
    public static FieldPoint CTRL_TOP_TO_FLOWER = new FieldPoint(42.3411, 111.5086, 0);
    public static FieldPoint FLOWER_TOP = new FieldPoint(47.95, 126, 90);
    public static FieldPoint CTRL_FLOWER_TO_TOP = new FieldPoint(41.9457, 111.0796, 0);
    public static FieldPoint SHOOT_TOP_AFTER_FLOWER = new FieldPoint(34.7106, 122.9085, 90);
    public static FieldPoint CTRL_TOP_TO_PREP_MID = new FieldPoint(35.063, 122.5627, 0);
    public static FieldPoint PREP_MID = new FieldPoint(24.88, 46.85, 180);
    public static FieldPoint FLOWER_MID = new FieldPoint(16.3, 46.85, 180);
    public static FieldPoint CTRL_MID_TO_TOP = new FieldPoint(36.5752, 112.6005, 0);
    public static FieldPoint SHOOT_TOP_AFTER_MID = new FieldPoint(34.5367, 122.7673, 90);

    // 2tip 从上方射球点侧停
    public static FieldPoint TWO_CTRL_TOP_TO_PARK = new FieldPoint(20.2475, 105.3698, 0);
    public static FieldPoint TWO_PARK_SIDE = new FieldPoint(15.08, 96.8, 0);

    // 3tip：公共路径 → partner 吸球 → 下方射球 → 中排翻花 → 下方射球 → 停车
    public static double PARTNER_MS = 600;

    public static FieldPoint THREE_CTRL_LOAD_TO_TOP_1 = new FieldPoint(40.31, 19.5724, 0);

    public static FieldPoint THREE_CTRL_TOP_TO_PARTNER_1 = new FieldPoint(36.31, 66.67, 0);
    public static FieldPoint THREE_CTRL_TOP_TO_PARTNER_2 = new FieldPoint(14.47, 59.71, 0);
    public static FieldPoint THREE_PARTNER = new FieldPoint(7.95, 84.06, 90);
    public static FieldPoint THREE_SHOOT_BOT = new FieldPoint(40.0, 8.94, 90);
    public static FieldPoint THREE_CTRL_BOT_TO_PREP_MID = new FieldPoint(31.47, 24.3577, 0);
    public static FieldPoint THREE_SHOOT_BOT_AFTER_MID = new FieldPoint(40.0, 8.94, 90);
    public static FieldPoint THREE_PRE_PARK = new FieldPoint(7.95, 84.06, 90);
    public static FieldPoint THREE_PRE_PARK_28770 = new FieldPoint(7.95, 86.06, 90);

    public static FieldPoint THREE_PARK = new FieldPoint(8.6, 91.8833, 90);

    // 3tip vision：下方未看到目标标签，跨场到上方射球，再去中排翻花。
    public static FieldPoint THREE_PREP_CROSS = new FieldPoint(58.7738, 21.3086, 90);
    public static FieldPoint THREE_AFTER_CROSS = new FieldPoint(58.1364, 115.7299, 90);
    public static FieldPoint THREE_CTRL_BOT_TO_PRE_PARK = new FieldPoint(10.7283, 45.4519, 0);
    public static FieldPoint THREE_CROSS_PARK = new FieldPoint(9.0187, 91.9076, 90);

    private static final PoseFactory POSE = PoseFactory.degrees();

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
            return POSE.of(x, y, h);
        }
    }

    private AutoConstants() {
    }
}
