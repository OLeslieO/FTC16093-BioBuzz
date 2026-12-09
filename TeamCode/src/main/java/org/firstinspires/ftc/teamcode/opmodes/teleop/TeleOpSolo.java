package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.opmodes.CommandOpModeEx;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.GateSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.PPDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.autoaim.AutoAimConfig;
import org.firstinspires.ftc.teamcode.subsystem.autoaim.AutoAimSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.vision.LimelightConfig;
import org.firstinspires.ftc.teamcode.subsystem.vision.LimelightLocalizer;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldConstants;


@TeleOp(name = "TeleOp Solo Test", group = "main")
@Configurable
public class TeleOpSolo extends CommandOpModeEx {

    public static double START_X = 55.6;
    public static double START_Y = 6.7;
    public static double START_HEADING_DEG = 90.0;

    public static double RESET_X = 7.07;
    public static double RESET_Y = 59.47;
    public static double RESET_HEADING_DEG = 0.0;

    public static double SLOW_SCALE = 0.35;
    public static double TRIGGER_THRESHOLD = 0.5;
    public static double BRAKE_STICK_THRESHOLD = 0.05;

    public static boolean REQUIRE_READY_TO_SHOOT = false;
    public static double GATE_TO_FEED_DELAY = 0.2;
    public static double TURRET_NUDGE_DEG = 5.0;
    public static double SHOOTER_VEL = 1120;

    private Telemetry out;
    private Follower follower;
    private PPDriveSubsystem drive;
    private AutoAimSubsystem aim;
    private ShooterSubsystem shooter;
    private TransferSubsystem transfer;
    private GateSubsystem gate;
    private FlowerSubsystem flower;
    private LimelightLocalizer vision;

    private boolean poseRestored = false;

    private boolean lastDpadLeft, lastDpadRight, lastY, lastA, lastBack, lastTouchpad, lastB, lastDpadUp;
    private boolean lastReady = false;
    private double lastTime;
    private double gateOpenTime = Double.NaN;

    @Override
    public void initialize() {
        out = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        if (fixedAlliance() != null) {
            Alliance.set(fixedAlliance());
        } else if (!Alliance.isSet()) {
            Alliance.set(Alliance.DEFAULT);
        }

        follower = Constants.create(hardwareMap);
        drive = new PPDriveSubsystem(follower, out);
        drive.setRobotCentric(true);
        poseRestored = drive.restorePose();
        if (!poseRestored) {
            drive.setPose(startPose());
        }

        shooter = new ShooterSubsystem(hardwareMap);
        transfer = new TransferSubsystem(hardwareMap);
        gate = new GateSubsystem(hardwareMap);
        flower = new FlowerSubsystem(hardwareMap);
        shooter.stop();
        transfer.stop();
        gate.stop();
        flower.retract();
        register(shooter, transfer, gate, flower);


        aim = new AutoAimSubsystem(hardwareMap, out, drive::getPose, drive::getVelocity, !poseRestored);
        shooter.setDistanceSupplier(aim::getShotDistance);

        // Limelight 纠偏：APPLY_IN_TELEOP=false 时只显示，不改坐标
        vision = new LimelightLocalizer(hardwareMap, drive,
                aim::getTurretAngle, aim::getTurretVelocity, aim::resetAfterPoseJump);
    }

    @Override
    public void functionalButtons() {
    }

    @Override
    public void initLoop() {
        Alliance previous = Alliance.get();
        if (fixedAlliance() == null) {
            Alliance.selectWithGamepad(gamepad1);
        }
        // 换了联盟且不是 auto 传来的位姿 → 起点跟着镜像
        if (!poseRestored && Alliance.get() != previous) {
            drive.setPose(startPose());
        }
        follower.update();

        Pose p = drive.getPose();
        telemetry.addData("Alliance", "%s%s", Alliance.get(),
                fixedAlliance() != null ? "（固定）" : "（X 蓝 / B 红）");
        telemetry.addData("Pose", "(%.2f, %.2f, %.1f°)", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.update();
    }

    @Override
    public void onStart() {
        drive.startTeleOp();
        FieldConstants.AIM_POINT_INDEX = FieldConstants.aimPointIndexForY(drive.getPose().y());
        aim.enable();
        shooter.setVelocity(SHOOTER_VEL);
        lastTime = getRuntime();
    }

    @Override
    public void run() {
        double now = getRuntime();
        double loopMs = (now - lastTime) * 1000.0;
        lastTime = now;

        // ---- 按键（上升沿）----
        // 云台 0 点微调：改的是瞄准方向的整体偏移（逆时针为正），舵机和编码器读数保持一致，不影响锁定判断
        if (gamepad1.dpad_right && !lastDpadRight) {
            AutoAimConfig.YAW_TRIM_DEG -= TURRET_NUDGE_DEG;
        }
        if (gamepad1.dpad_left && !lastDpadLeft) {
            AutoAimConfig.YAW_TRIM_DEG += TURRET_NUDGE_DEG;
        }
        if (gamepad1.y && !lastY) {
            aim.setShootOnTheMove(!aim.isShootOnTheMove());
        }
        if (gamepad1.a && !lastA) {
            flower.toggle();
        }
        if (gamepad1.back && !lastBack) {
            drive.setPose(startPose());
        }
        if (gamepad1.touchpad && !lastTouchpad) {
            drive.setPose(resetPose());
        }
        if (gamepad1.dpad_up && !lastDpadUp) {
            vision.requestForcedCorrection();
        }
        lastDpadUp = gamepad1.dpad_up;
        if(gamepad1.b && !lastB){
            aim.holdAngle(Math.toRadians(90));
        }
        lastTouchpad = gamepad1.touchpad;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;
        lastY = gamepad1.y;
        lastA = gamepad1.a;
        lastBack = gamepad1.back;

        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x; // PPDrive：+turn = 逆时针
        drive.setPowerScale(gamepad1.left_trigger > TRIGGER_THRESHOLD ? SLOW_SCALE : 1.0);
        drive.drive(forward, strafe, turn);
        aim.setBraking(Math.abs(forward) < BRAKE_STICK_THRESHOLD
                && Math.abs(strafe) < BRAKE_STICK_THRESHOLD
                && Math.abs(turn) < BRAKE_STICK_THRESHOLD);

        boolean ready = aim.isLocked() && shooter.isReady();
        boolean shootHeld = gamepad1.right_trigger > TRIGGER_THRESHOLD;
        boolean gateOpen = shootHeld && (!REQUIRE_READY_TO_SHOOT || ready) && !gamepad1.left_bumper;

        if (gateOpen) {
            if (Double.isNaN(gateOpenTime)) {
                gateOpenTime = now;
            }
            gate.shoot();
        } else {
            gateOpenTime = Double.NaN;
            gate.stop();
        }
        boolean feed = gateOpen && now - gateOpenTime >= GATE_TO_FEED_DELAY;

        if (gamepad1.left_bumper) {
            transfer.setState(TransferSubsystem.State.OUTAKE);
        } else if (feed || (gamepad1.right_bumper && !shootHeld)) {
            transfer.setState(TransferSubsystem.State.INTAKE);
        } else {
            transfer.stop();
        }


        lastReady = ready;

        drive.update();
        vision.setAutoApply(LimelightConfig.APPLY_IN_TELEOP);
        vision.setPaused(shootHeld);
        vision.update();
        FieldConstants.updateAimPointForY(drive.getPose().y());
        aim.update();
        super.run();


        out.addData("Shooter", "%s  %.0f / %.0f", shooter.getState(),
                shooter.getVelocity(), shooter.getTargetVelocity());
        out.addData("Shot Distance", "%.1f in", aim.getShotDistance());

        vision.addTelemetry(out);
        Pose mt2 = vision.getMt2Pose();
        if (mt2 != null) {
            out.addData("LL MT2", "(%.2f, %.2f, %.1f°)", mt2.x(), mt2.y(), Math.toDegrees(mt2.heading()));
        } else {
            out.addData("LL MT2", vision.getMt2Status());
        }
        out.addData("loop_ms", "%.1f", loopMs);
        out.update();
    }

    @Override
    public void end() {
        if (vision != null) {
            vision.stop();
        }
        if (aim != null) {
            aim.disable();
        }
        if (drive != null) {
            drive.stop();
        }
    }

    /** 子类固定联盟时返回 RED / BLUE；返回 null 表示 init 阶段用手柄选 */
    protected Alliance fixedAlliance() {
        return null;
    }

    private static Pose startPose() {
        Pose red = new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
        return Alliance.get().fromRed(red);
    }

    private static Pose resetPose() {
        Pose red = new Pose(RESET_X, RESET_Y, Math.toRadians(RESET_HEADING_DEG));
        return Alliance.get().fromRed(red);
    }
}
