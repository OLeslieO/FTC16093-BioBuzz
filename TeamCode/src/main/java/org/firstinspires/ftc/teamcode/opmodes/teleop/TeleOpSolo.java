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
import org.firstinspires.ftc.teamcode.subsystem.autoaim.TurretAimCalculator;
import org.firstinspires.ftc.teamcode.util.FieldConstants;


@TeleOp(name = "TeleOp Solo", group = "main")
@Configurable
public class TeleOpSolo extends CommandOpModeEx {

    public static double START_X = 54.9;
    public static double START_Y = 6.7;
    public static double START_HEADING_DEG = 90.0;

    // D-pad 上复位点。
    public static double RESET_X = 8.25;
    public static double RESET_Y = 131;
    public static double RESET_HEADING_DEG = 90;

    public static double RESET_DOWN_X = 7.2;
    public static double RESET_DOWN_Y = 58.35;
    public static double RESET_DOWN_HEADING_DEG = 0.0;

    public static double SLOW_SCALE = 0.35;
    public static double TRIGGER_THRESHOLD = 0.5;
    public static double BRAKE_STICK_THRESHOLD = 0.05;

    public static boolean REQUIRE_READY_TO_SHOOT = false;
    public static double GATE_TO_FEED_DELAY = 0.2;
    public static double X_NUDGE_IN = 1.5;

    private Telemetry out;
    private Follower follower;
    private PPDriveSubsystem drive;
    private AutoAimSubsystem aim;
    private ShooterSubsystem shooter;
    private TransferSubsystem transfer;
    private GateSubsystem gate;
    private FlowerSubsystem flower;


    private boolean lastDpadUp, lastDpadDown, lastDpadLeft, lastDpadRight;
    private boolean lastY, lastA, lastBack, lastB;
    private boolean lastReady = false;
    private double lastTime;
    private double gateOpenTime = Double.NaN;

    @Override
    public void initialize() {
        out = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }


        follower = Constants.create(hardwareMap);
        drive = new PPDriveSubsystem(follower, out);
        drive.setRobotCentric(true);
        boolean poseRestored = drive.restorePose();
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
        // 固定云台角度时没有预测弹道，改用当前云台轴心到目标的距离。
        shooter.setDistanceSupplier(() -> aim.isHolding()
                ? FieldConstants.distanceToAim(TurretAimCalculator.pivotPose(drive.getPose(),
                        AutoAimConfig.PIVOT_OFFSET_FORWARD_IN, AutoAimConfig.PIVOT_OFFSET_LEFT_IN))
                : aim.getShotDistance());
    }

    @Override
    public void functionalButtons() {
    }

    @Override
    public void initLoop() {
        follower.update();

        Pose p = drive.getPose();
        telemetry.addData("Pose", "(%.2f, %.2f, %.1f°)", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.update();
    }

    @Override
    public void onStart() {
        drive.startTeleOp();
        FieldConstants.AIM_POINT_INDEX = FieldConstants.aimPointIndexForY(drive.getPose().y());
        aim.enable();
        shooter.accelerate();
        lastTime = getRuntime();
    }

    @Override
    public void run() {
        double now = getRuntime();
        double loopMs = (now - lastTime) * 1000.0;
        lastTime = now;

        boolean nudgeRight = gamepad1.dpad_right && !lastDpadRight;
        boolean nudgeLeft = gamepad1.dpad_left && !lastDpadLeft;
        if (gamepad1.y && !lastY) {
            aim.setShootOnTheMove(!aim.isShootOnTheMove());
        }
        if (gamepad1.a && !lastA) {
            flower.toggle();
        }
        if (gamepad1.back && !lastBack) {
            drive.setPose(startPose());
        }
        if (gamepad1.dpad_up && !lastDpadUp) {
            drive.setPose(resetPose());
        } else if (gamepad1.dpad_down && !lastDpadDown) {
            drive.setPose(new Pose(RESET_DOWN_X, RESET_DOWN_Y, Math.toRadians(RESET_DOWN_HEADING_DEG)));
        }
        if (gamepad1.b && !lastB) {
            if (aim.isHolding()) {
                aim.releaseHold();
            } else {
                aim.holdAngle(Math.toRadians(90));
            }
        }
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;
        lastY = gamepad1.y;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastBack = gamepad1.back;

        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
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
        } else if (feed) {
            transfer.setState(TransferSubsystem.State.SHOOT);
        } else if (gamepad1.right_bumper && !shootHeld) {
            transfer.setState(TransferSubsystem.State.INTAKE);
        } else {
            transfer.stop();
        }


        lastReady = ready;

        drive.update();
        if (nudgeRight != nudgeLeft && !gamepad1.back
                && !gamepad1.dpad_up && !gamepad1.dpad_down) {
            Pose pose = drive.getPose();
            double dx = nudgeRight ? X_NUDGE_IN : -X_NUDGE_IN;
            drive.setPose(new Pose(pose.x() + dx, pose.y(), pose.heading()));
        }
        FieldConstants.updateAimPointForY(drive.getPose().y());
        aim.update();
        super.run();


        out.addData("Shooter", "%s  %.0f / %.0f", shooter.getState(),
                shooter.getVelocity(), shooter.getTargetVelocity());
        out.addData("Shot Distance", "%.2f in", shooter.getDistance());
        out.addData("Hood", "%.3f", shooter.getHoodPosition());

        out.addData("loop_ms", "%.1f", loopMs);
        out.update();
    }

    @Override
    public void end() {
        if (aim != null) {
            aim.disable();
        }
        if (drive != null) {
            drive.stop();
        }
    }

    private static Pose startPose() {
        return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
    }

    private static Pose resetPose() {
        return new Pose(RESET_X, RESET_Y, Math.toRadians(RESET_HEADING_DEG));
    }
}
