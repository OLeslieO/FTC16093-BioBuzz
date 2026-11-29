package org.firstinspires.ftc.teamcode.subsystem;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.SubsystemBase;


@Configurable
public class FlowerSubsystem extends SubsystemBase {

    public enum State {
        RETRACTED,
        EXTENDED
    }

    public static String FLOWER_R_SERVO_NAME = "flowerR";
    public static String FLOWER_L_SERVO_NAME = "flowerL";

    public static double R_RETRACTED_POSITION = 0.0;
    public static double R_EXTENDED_POSITION = 0.35;
    public static double L_RETRACTED_POSITION = 0.0;
    public static double L_EXTENDED_POSITION = 0.67;

    private final Servo flowerR;
    private final Servo flowerL;

    private State state = State.RETRACTED;

    public FlowerSubsystem(HardwareMap hardwareMap) {
        flowerR = hardwareMap.get(Servo.class, FLOWER_R_SERVO_NAME);
        flowerL = hardwareMap.get(Servo.class, FLOWER_L_SERVO_NAME);
    }

    public void setState(State state) {
        this.state = state;
    }

    public State getState() {
        return state;
    }

    public void retract() {
        setState(State.RETRACTED);
    }

    public void extend() {
        setState(State.EXTENDED);
    }

    public void toggle() {
        setState(state == State.EXTENDED ? State.RETRACTED : State.EXTENDED);
    }

    public boolean isExtended() {
        return state == State.EXTENDED;
    }

    public double getRightTargetPosition() {
        return state == State.EXTENDED ? R_EXTENDED_POSITION : R_RETRACTED_POSITION;
    }

    public double getLeftTargetPosition() {
        return state == State.EXTENDED ? L_EXTENDED_POSITION : L_RETRACTED_POSITION;
    }

    @Override
    public void periodic() {
        flowerR.setPosition(Range.clip(getRightTargetPosition(), 0.0, 1.0));
        flowerL.setPosition(Range.clip(getLeftTargetPosition(), 0.0, 1.0));
    }
}
