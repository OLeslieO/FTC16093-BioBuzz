package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "servo test 2", group = "test")
@Configurable
public class ServoTest2 extends LinearOpMode {
    private static final PwmControl.PwmRange AXON_RANGE = new PwmControl.PwmRange(500, 2500);

    // Set hardware names and servo count before INIT.
    public static boolean dualServo = true;
    public static String servo_name_0 = "lalaL";
    public static String servo_name_1 = "lalaR";

    // Linked by default because both servos drive the same gear.
    public static boolean link_servos = true;
    public static double servo_position_0 = 0.5;
    public static double servo_position_1 = 0.5;
    public static boolean reverse_0 = false;
    public static boolean reverse_1 = false;

    @Override
    public void runOpMode() {
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        ServoImplEx servo0 = hardwareMap.get(ServoImplEx.class, servo_name_0);
        ServoImplEx servo1 = dualServo ? hardwareMap.get(ServoImplEx.class, servo_name_1) : null;

        servo0.setPwmDisable();
        servo0.setPwmRange(AXON_RANGE);
        if (servo1 != null) {
            servo1.setPwmDisable();
            servo1.setPwmRange(AXON_RANGE);
        }

        waitForStart();
        try {
            while (opModeIsActive()) {
                double position0 = servo_position_0;
                command(servo0, position0, reverse_0);
                if (servo1 != null) {
                    command(servo1, link_servos ? position0 : servo_position_1, reverse_1);
                }

                panels.addData("PWM range (us)", AXON_RANGE.usPulseLower + " - " + AXON_RANGE.usPulseUpper);
                panels.addData("linked", servo1 != null && link_servos);
                report(panels, servo0, 0);
                if (servo1 != null) {
                    report(panels, servo1, 1);
                }
                panels.update(telemetry);
                idle();
            }
        } finally {
            servo0.setPwmDisable();
            if (servo1 != null) {
                servo1.setPwmDisable();
            }
        }
    }

    private static void command(ServoImplEx servo, double position, boolean reversed) {
        servo.setDirection(reversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        servo.setPosition(Range.clip(position, 0.0, 1.0));
    }

    private static void report(TelemetryManager panels, ServoImplEx servo, int index) {
        // The SDK can cache both values. Neither measures shaft angle.
        panels.addData("servo_position_" + index, servo.getPosition());
        panels.addData("sdk_pulse_us_" + index, servo.getPulseWidth());
    }
}
