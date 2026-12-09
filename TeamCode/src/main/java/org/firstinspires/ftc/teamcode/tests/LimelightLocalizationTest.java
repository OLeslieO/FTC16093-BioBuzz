package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.PPDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.autoaim.AutoAimSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.vision.LimelightLocalizer;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Limelight 纠偏标定 / 验证。
 *
 * 操作：
 *   init 阶段：X 蓝 / B 红 选联盟（切换 pipeline）
 *   dpad_up / left / right：云台保持 0° / +90° / -90°（验证云台换算：三个角度下"视觉底盘"应基本不变）
 *   dpad_down：松开云台
 *   A：切换自动应用（默认关，只显示）
 *   X：强制纠正一次（需自动应用开启）
 *   Y：把里程计重置为起点 START_*
 *   左摇杆平移、右摇杆转向，LB 慢速
 *
 * 验证步骤：
 *   1. 车摆在已知 Pedro 坐标，看"LL 视觉底盘"是否接近真实坐标；不对先调 LimelightConfig.FTC_TO_PEDRO_ROTATION_DEG
 *   2. 云台转 0/+90/-90，"LL 视觉底盘"变化应 < 1 in / 2°；不对检查 Limelight 相机位姿、云台零点和正方向
 *   3. HIVE 两种倾斜状态下都测一次，"LL HIVE 倾角"应接近实际倾角且水平误差小
 *   4. 都没问题后打开 A，推着车走一圈回到原点看纠正效果；再把 LimelightConfig.APPLY_IN_TELEOP 设为 true
 */
@TeleOp(name = "Limelight Localization Test", group = "test")
@Configurable
public class LimelightLocalizationTest extends LinearOpMode {

    public static double START_X = 70.75;
    public static double START_Y = 70.75;
    public static double START_HEADING_DEG = 90.0;
    public static double SLOW_SCALE = 0.35;

    @Override
    public void runOpMode() {
        Telemetry out = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        if (!Alliance.isSet()) Alliance.set(Alliance.DEFAULT);

        Follower follower = Constants.create(hardwareMap);
        PPDriveSubsystem drive = new PPDriveSubsystem(follower, out);
        drive.setRobotCentric(true);
        drive.setPose(startPose());

        AutoAimSubsystem aim = new AutoAimSubsystem(hardwareMap, out, drive::getPose, drive::getVelocity, true);
        LimelightLocalizer vision = new LimelightLocalizer(hardwareMap, drive,
                aim::getTurretAngle, aim::getTurretVelocity, aim::resetAfterPoseJump);
        vision.setAutoApply(false);

        while (opModeInInit()) {
            Alliance.selectWithGamepad(gamepad1);
            follower.update();
            vision.update();
            out.addLine("Limelight Localization Test（X 蓝 / B 红）");
            out.addData("Alliance", Alliance.get());
            addPose(out, drive.getPose());
            vision.addTelemetry(out);
            out.update();
        }
        if (isStopRequested()) {
            vision.stop();
            return;
        }

        drive.startTeleOp();
        boolean lastA = false, lastX = false, lastY = false;
        boolean lastUp = false, lastLeft = false, lastRight = false, lastDown = false;
        String turretMode = "free";

        try {
            while (opModeIsActive()) {
                if (gamepad1.a && !lastA) vision.setAutoApply(!vision.isAutoApply());
                if (gamepad1.x && !lastX) vision.requestForcedCorrection();
                if (gamepad1.y && !lastY) drive.setPose(startPose());
                if (gamepad1.dpad_up && !lastUp) { aim.holdAngle(0.0); turretMode = "0°"; }
                if (gamepad1.dpad_left && !lastLeft) { aim.holdAngle(Math.toRadians(90)); turretMode = "+90°"; }
                if (gamepad1.dpad_right && !lastRight) { aim.holdAngle(Math.toRadians(-90)); turretMode = "-90°"; }
                if (gamepad1.dpad_down && !lastDown) { aim.disable(); turretMode = "free"; }
                lastA = gamepad1.a;
                lastX = gamepad1.x;
                lastY = gamepad1.y;
                lastUp = gamepad1.dpad_up;
                lastLeft = gamepad1.dpad_left;
                lastRight = gamepad1.dpad_right;
                lastDown = gamepad1.dpad_down;

                drive.setPowerScale(gamepad1.left_bumper ? SLOW_SCALE : 1.0);
                drive.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

                drive.update();
                vision.update();
                aim.update();

                out.addData("Turret", "%s  实测 %.1f°", turretMode, Math.toDegrees(aim.getTurretAngle()));
                out.addData("自动应用", vision.isAutoApply());
                addPose(out, drive.getPose());
                vision.addTelemetry(out);
                out.update();
            }
        } finally {
            vision.stop();
            aim.disable();
            drive.stop();
        }
    }

    private static void addPose(Telemetry out, Pose p) {
        out.addData("里程计", "(%.2f, %.2f, %.1f°)", p.x(), p.y(), Math.toDegrees(p.heading()));
    }

    private static Pose startPose() {
        return Alliance.get().fromRed(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
    }
}
