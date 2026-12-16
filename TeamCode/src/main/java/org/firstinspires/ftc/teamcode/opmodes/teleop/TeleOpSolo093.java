package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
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

//底盘自瞄
@TeleOp(name = "TeleOp Solo 093", group = "main")
@Configurable
public class TeleOpSolo093 extends CommandOpModeEx {

    public static double START_X = 55.6;
    public static double START_Y = 6.7;
    public static double START_HEADING_DEG = 90.0;

    public static double RESET_X = 7.07;
    public static double RESET_Y = 59.47;
    public static double RESET_HEADING_DEG = 0.0;

    public static double SLOW_SCALE = 0.35;
    public static double TRIGGER_THRESHOLD = 0.5;

    public static boolean REQUIRE_READY_TO_SHOOT = false;
    public static double GATE_TO_FEED_DELAY = 0.2;
    public static double TURRET_NUDGE_DEG = 5.0;
    public static double SHOOTER_VEL = 1120;


    public static double TURRET_FIXED_DEG = 0.0;
    public static double TURN_OVERRIDE_THRESHOLD = 0.15;
    public static double AIM_TOLERANCE_DEG = 2.0;
    public static boolean CHASSIS_AIM_DEFAULT_ON = true;

    private Telemetry out;
    private Follower follower;
    private PPDriveSubsystem drive;
    private AutoAimSubsystem aim;
    private ShooterSubsystem shooter;
    private TransferSubsystem transfer;
    private GateSubsystem gate;
    private FlowerSubsystem flower;

    private boolean chassisAim = true;
    private double aimHeading = 0.0;
    private double aimError = 0.0;

    private boolean lastDpadLeft, lastDpadRight, lastA, lastBack, lastTouchpad, lastB;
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
        shooter.setDistanceSupplier(() -> FieldConstants.distanceToAim(pivotPose(drive.getPose())));
    }

    @Override
    public void functionalButtons() {
    }

    @Override
    public void initLoop() {
        follower.update();

        telemetry.update();
    }

    @Override
    public void onStart() {
        drive.startTeleOp();
        FieldConstants.AIM_POINT_INDEX = FieldConstants.aimPointIndexForY(drive.getPose().y());
        aim.holdAngle(Math.toRadians(TURRET_FIXED_DEG));
        shooter.setVelocity(SHOOTER_VEL);
        chassisAim = CHASSIS_AIM_DEFAULT_ON;
        lastTime = getRuntime();
    }

    @Override
    public void run() {
        double now = getRuntime();
        double loopMs = (now - lastTime) * 1000.0;
        lastTime = now;

        if (gamepad1.dpad_right && !lastDpadRight) {
            AutoAimConfig.YAW_TRIM_DEG -= TURRET_NUDGE_DEG;
        }
        if (gamepad1.dpad_left && !lastDpadLeft) {
            AutoAimConfig.YAW_TRIM_DEG += TURRET_NUDGE_DEG;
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
        if (gamepad1.b && !lastB) {
            chassisAim = !chassisAim;
        }
        lastTouchpad = gamepad1.touchpad;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;
        lastA = gamepad1.a;
        lastBack = gamepad1.back;
        lastB = gamepad1.b;

        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;

        FieldConstants.updateAimPointForY(drive.getPose().y());
        aimHeading = computeAimHeading(drive.getPose());
        aimError = Angle.normalizeSigned(aimHeading - drive.getPose().heading());

        boolean manualTurn = Math.abs(turn) > TURN_OVERRIDE_THRESHOLD;
        if (chassisAim && !manualTurn) {
            drive.setHeadingTarget(aimHeading);
            turn = 0.0;
        } else if (drive.isHeadingLocked()) {
            drive.unlockHeading();
        }

        drive.setPowerScale(gamepad1.left_trigger > TRIGGER_THRESHOLD ? SLOW_SCALE : 1.0);
        drive.drive(forward, strafe, turn);

        boolean aimed = chassisAim && drive.isHeadingLocked()
                && Math.abs(aimError) <= Math.toRadians(AIM_TOLERANCE_DEG);
        boolean ready = aimed && shooter.isReady();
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

        drive.update();
        aim.holdAngle(Math.toRadians(TURRET_FIXED_DEG));
        aim.update();
        super.run();

        out.addData("Chassis Aim", chassisAim ? (manualTurn ? "MANUAL OVERRIDE" : (aimed ? "AIMED" : "TURNING")) : "OFF");
        out.addData("Aim Heading", "%.1f°", Math.toDegrees(aimHeading));
        out.addData("Aim Error", "%.1f°", Math.toDegrees(aimError));
        out.addData("Aim Point", "#%d (%.1f, %.1f)", FieldConstants.AIM_POINT_INDEX,
                FieldConstants.getAimX(), FieldConstants.getAimY());
        out.addData("Shooter", "%s  %.0f / %.0f", shooter.getState(),
                shooter.getVelocity(), shooter.getTargetVelocity());
        out.addData("Shot Distance", "%.1f in",
                FieldConstants.distanceToAim(pivotPose(drive.getPose())));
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


    private static double computeAimHeading(Pose robot) {
        double turretOffset = Math.toRadians(TURRET_FIXED_DEG);
        double trim = Math.toRadians(AutoAimConfig.YAW_TRIM_DEG);
        double heading = robot.heading();
        for (int i = 0; i < 3; i++) {
            Pose pivot = pivotPose(new Pose(robot.x(), robot.y(), heading));
            double fieldAngle = FieldConstants.aimHeadingTo(pivot) + trim;
            heading = fieldAngle - turretOffset;
        }
        return Angle.normalizeSigned(heading);
    }

    private static Pose pivotPose(Pose robot) {
        return TurretAimCalculator.pivotPose(robot,
                AutoAimConfig.PIVOT_OFFSET_FORWARD_IN, AutoAimConfig.PIVOT_OFFSET_LEFT_IN);
    }

    private static Pose startPose() {
        return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
    }

    private static Pose resetPose() {
        return new Pose(RESET_X, RESET_Y, Math.toRadians(RESET_HEADING_DEG));
    }
}
