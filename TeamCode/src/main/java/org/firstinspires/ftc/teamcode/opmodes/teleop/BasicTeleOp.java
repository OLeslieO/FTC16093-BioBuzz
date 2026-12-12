package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.opmodes.CommandOpModeEx;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.GateSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.autoaim.AutoAimSubsystem;


@TeleOp(name = "Basic TeleOp", group = "main")
@Configurable
public class BasicTeleOp extends CommandOpModeEx {

    public static double SHOOTER_VEL = 1610;
    public static double DRIVE_POWER = 1.0;
    public static double GATE_TRIGGER_THRESHOLD = 0.5;

    private DriveSubsystem drive;
    private TransferSubsystem transfer;
    private GateSubsystem gate;
    private ShooterSubsystem shooter;
    private Telemetry out;
    private AutoAimSubsystem autoAimSubsystem;


    @Override
    public void initialize() {
        out = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        drive = new DriveSubsystem(hardwareMap);
        transfer = new TransferSubsystem(hardwareMap);
        gate = new GateSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);
        // BasicTeleOp 没有定位，只用来把炮塔锁在固定角度，位姿给零即可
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
        shooter.setVelocity(SHOOTER_VEL);
        autoAimSubsystem.holdAngle(-0.28);
    }

    @Override
    public void run() {
        double y = gamepad1.left_stick_y;
        double x = -gamepad1.left_stick_x;
        double rx = -gamepad1.right_stick_x;
        drive.setBotCentric(x, y, rx, DRIVE_POWER);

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

        out.addData("Shooter Target", "%.0f", shooter.getTargetVelocity());
        out.addData("Shooter Vel", "%.0f", shooter.getVelocity());
        out.addData("Shooter Ready", shooter.isReady());
        out.addData("Transfer", transfer.getState());
        out.addData("Gate", gate.getState());
        out.update();
    }

    @Override
    public void end() {
        autoAimSubsystem.disable();
        drive.stop();
    }
}
