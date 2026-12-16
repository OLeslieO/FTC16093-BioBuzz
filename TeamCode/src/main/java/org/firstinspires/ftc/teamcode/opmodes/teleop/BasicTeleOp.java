package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.OctoQuadLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.opmodes.CommandOpModeEx;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.GateSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.autoaim.AutoAimSubsystem;


@TeleOp(name = "Basic TeleOp", group = "main")
@Configurable
public class BasicTeleOp extends CommandOpModeEx {

    public static double SHOOTER_VEL = 1700;
    public static double DRIVE_POWER = 1.0;
    public static double GATE_TRIGGER_THRESHOLD = 0.5;

    private DriveSubsystem drive;
    private OctoQuadLocalizer localizer;
    private boolean fieldCentric = true;
    private boolean lastTouchpad;
    private TransferSubsystem transfer;
    private GateSubsystem gate;
    private ShooterSubsystem shooter;
    private Telemetry out;
    private AutoAimSubsystem autoAimSubsystem;


    @Override
    public void initialize() {
        out = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        drive = new DriveSubsystem(hardwareMap);
        localizer = new OctoQuadLocalizer(hardwareMap, Constants.localizerConfig);
        transfer = new TransferSubsystem(hardwareMap);
        gate = new GateSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);
        autoAimSubsystem = new AutoAimSubsystem(hardwareMap, out, Pose::zero, Velocity::zero, true);
        transfer.stop();
        gate.stop();
        shooter.stop();
        register(drive, transfer, gate, shooter);
    }

    @Override
    public void functionalButtons() {
    }

    @Override
    public void onStart() {
        localizer.setPose(Pose.zero());
        lastTouchpad = gamepad1.touchpad;
        shooter.setVelocity(SHOOTER_VEL);
        autoAimSubsystem.holdAngle(0);
    }

    @Override
    public void run() {
        boolean touchpad = gamepad1.touchpad;
        if (touchpad && !lastTouchpad) {
            fieldCentric = !fieldCentric;
        }
        lastTouchpad = touchpad;

        localizer.update();
        double heading = localizer.pose().heading();
        double y = gamepad1.left_stick_y;
        double x = -gamepad1.left_stick_x;
        double rx = -gamepad1.right_stick_x;
        if (fieldCentric) {
            // 将场地平移向量旋转 -heading 到车体坐标系。
            double cos = Math.cos(heading);
            double sin = Math.sin(heading);
            drive.setBotCentric(x * cos + y * sin, y * cos - x * sin, rx, DRIVE_POWER);
        } else {
            drive.setBotCentric(x, y, rx, DRIVE_POWER);
        }

        if (gamepad1.right_bumper) {
            transfer.setState(TransferSubsystem.State.INTAKE);
        } else if (gamepad1.left_bumper) {
            transfer.setState(TransferSubsystem.State.OUTAKE);
        } else {
            transfer.stop();
        }

        if (gamepad1.right_trigger > GATE_TRIGGER_THRESHOLD) {
            gate.shoot();
        } else {
            gate.stop();
        }

        shooter.setVelocity(SHOOTER_VEL);
        super.run();
        autoAimSubsystem.update();
        autoAimSubsystem.holdAngle(0);

        out.addData("Drive Mode", fieldCentric ? "Field-centric" : "Bot-centric");
        out.addData("Shooter Target", "%.0f", shooter.getTargetVelocity());
        out.addData("Shooter Vel", "%.0f", shooter.getVelocity());
        out.addData("Shooter Ready", shooter.isReady());
        out.update();
    }

    @Override
    public void end() {
        drive.stop();
    }
}
