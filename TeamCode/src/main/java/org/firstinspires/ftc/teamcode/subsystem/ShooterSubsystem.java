package org.firstinspires.ftc.teamcode.subsystem;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.subsystem.autoaim.TurretAimCalculator;

import java.util.function.DoubleSupplier;


@Configurable
public class ShooterSubsystem extends SubsystemBase {

    public enum State {
        ACCELERATE,
        IDLE,
        STOP,
        CUSTOM
    }

    public static String SHOOTER_L_NAME = "shooterL";
    public static String SHOOTER_R_NAME = "shooterR";
    public static String HOOD_NAME = "hood";

    public static double HOOD_POSITION = 0.4;

    public static double ACCELERATE_VEL = 1650;
    public static double IDLE_VEL = 800.0;
    public static double STOP_VEL = 0.0;

    public static boolean USE_DISTANCE_TABLE = true;
    // 静止标定，瞄准点 (57.7, 53.0)。同一列为距离 (in)、飞轮速度 (ticks/s) 和 Hood 舵机位置。
    // 重测区间优先使用新数据，约 42 in 的两组相同参数合并为一个点。超出范围时取端点。
    public static double[] SHOT_DIST_IN = {
            23.00, 25.00, 27.06, 29.00, 30.77, 36.07, 41.98,
            46.38, 48.00, 50.00, 52.80, 55.00, 60.21, 66.62
    };
    public static double[] SHOT_VEL = {
             1570,  1570,  1590,  1610,  1600,  1620,  1640,
             1650,  1670,  1680,  1700,  1720,  1740,  1760
    };
    public static double[] SHOT_HOOD = {
             0.71,  0.66,  0.60,  0.55,  0.51,  0.46,  0.44,
             0.40,  0.34,  0.32,  0.29,  0.26,  0.24,  0.21
    };
    public static double MIN_SHOT_VEL = 1000.0;
    public static double MAX_SHOT_VEL = 1760.0;

    // PIDF controller
    public static boolean USE_PID = true;
    public static double VELOCITY_P = 0.0071;
    public static double VELOCITY_I = 0;
    public static double VELOCITY_D = 0;
    public static boolean USE_F = true;
    public static double VELOCITY_F = 0.0004;

    public static double RESET_THRESHOLD = 100;
    public static double READY_TOLERANCE = 60;

    private final DcMotorEx shooterL;
    private final DcMotorEx shooterR;
    private final Servo hood;
    private final ElapsedTime loopTimer = new ElapsedTime();

    private State state = State.ACCELERATE;
    private double customVel = 0.0;
    private DoubleSupplier distanceSupplier = null;
    private double lastDistance = Double.NaN;

    private double commandedVel;
    private double measuredVel;
    private double integral;
    private double previousError;
    private boolean hasPreviousError;
    private boolean usingPid;
    private boolean usingF;
    private State lastState = null;

    private double error, feedforward, pTerm, iTerm, dTerm, output;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        shooterL = hardwareMap.get(DcMotorEx.class, SHOOTER_L_NAME);
        shooterL.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterL.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterR = hardwareMap.get(DcMotorEx.class, SHOOTER_R_NAME);
        shooterR.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterR.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        hood = hardwareMap.get(Servo.class, HOOD_NAME);
        hood.setPosition(Range.clip(HOOD_POSITION, 0.0, 1.0));
        usingPid = USE_PID;
        usingF = USE_F;
        shooterL.setMode(runMode());
        shooterR.setMode(runMode());
        stopMotor();
    }

    public void setState(State state) {
        this.state = state;
    }

    public State getState() {
        return state;
    }

    public void accelerate() {
        setState(State.ACCELERATE);
    }

    public void idle() {
        setState(State.IDLE);
    }

    public void stop() {
        setState(State.STOP);
    }

    public void setVelocity(double velocity) {
        customVel = velocity;
        setState(State.CUSTOM);
    }


    public void setDistanceSupplier(DoubleSupplier distanceSupplier) {
        this.distanceSupplier = distanceSupplier;
    }

    public double getDistance() {
        return lastDistance;
    }

    public static double velocityForDistance(double distance) {
        double v = TurretAimCalculator.interpolate(SHOT_DIST_IN, SHOT_VEL, distance, ACCELERATE_VEL);
        return Range.clip(v, MIN_SHOT_VEL, MAX_SHOT_VEL);
    }

    public static double hoodForDistance(double distance) {
        return TurretAimCalculator.interpolate(SHOT_DIST_IN, SHOT_HOOD, distance, HOOD_POSITION);
    }

    public double getTargetVelocity() {
        switch (state) {
            case ACCELERATE:
                return Double.isNaN(lastDistance) ? ACCELERATE_VEL : velocityForDistance(lastDistance);
            case IDLE:
                return IDLE_VEL;
            case STOP:
                return STOP_VEL;
            case CUSTOM:
                return customVel;
            default:
                return ACCELERATE_VEL;
        }
    }

    private double readShotDistance() {
        if (state != State.ACCELERATE || !USE_DISTANCE_TABLE || distanceSupplier == null
                || SHOT_DIST_IN == null || SHOT_VEL == null || SHOT_HOOD == null
                || SHOT_DIST_IN.length == 0 || SHOT_DIST_IN.length != SHOT_VEL.length
                || SHOT_DIST_IN.length != SHOT_HOOD.length) {
            return Double.NaN;
        }
        double d = distanceSupplier.getAsDouble();
        return d > 0 && Double.isFinite(d) ? d : Double.NaN;
    }

    public double getVelocity() {
        return measuredVel;
    }

    public double getError() {
        return error;
    }

    public double getPower() {
        return output;
    }

    public double getFeedforward() {
        return feedforward;
    }

    public double getPTerm() {
        return pTerm;
    }

    public double getITerm() {
        return iTerm;
    }

    public double getDTerm() {
        return dTerm;
    }

    public double getHoodPosition() {
        return hood.getPosition();
    }

    public boolean isReady() {
        return commandedVel > 0 && Math.abs(commandedVel - measuredVel) < READY_TOLERANCE;
    }

    @Override
    public void periodic() {
        lastDistance = readShotDistance();
        double hoodTarget = Double.isNaN(lastDistance) ? HOOD_POSITION : hoodForDistance(lastDistance);
        hood.setPosition(Range.clip(hoodTarget, 0.0, 1.0));
        updateControlMode();
        measuredVel = shooterL.getVelocity();

        double target = getTargetVelocity();
        if (target <= 0) {
            if (commandedVel != 0 || lastState != state) {
                stopMotor();
            }
            lastState = state;
            error = -measuredVel;
            return;
        }

        if (state != lastState || commandedVel == 0
                || Math.abs(target - commandedVel) > RESET_THRESHOLD) {
            resetController();
        }
        lastState = state;
        commandedVel = target;

        if (!usingPid) {
            error = commandedVel - measuredVel;
            shooterL.setVelocity(commandedVel);
            return;
        }
        if (usingF != USE_F) {
            usingF = USE_F;
            resetController();
        }

        double dt = Math.max(loopTimer.seconds(), 0.001);
        loopTimer.reset();
        error = commandedVel - measuredVel;
        double slope = hasPreviousError ? (error - previousError) / dt : 0.0;
        feedforward = usingF ? VELOCITY_F * commandedVel : 0.0;
        pTerm = VELOCITY_P * error;
        dTerm = VELOCITY_D * slope;
        double base = feedforward + pTerm + dTerm;
        double candidateIntegral = integral + error * dt;
        double trial = base + VELOCITY_I * candidateIntegral;

        if ((trial >= -1.0 && trial <= 1.0)
                || (trial > 1.0 && error < 0.0)
                || (trial < -1.0 && error > 0.0)) {
            integral = candidateIntegral;
        }
        if (VELOCITY_I == 0.0) {
            integral = 0.0;
        }
        iTerm = VELOCITY_I * integral;
        output = Range.clip(base + iTerm, -1.0, 1.0);
        previousError = error;
        hasPreviousError = true;

        shooterL.setPower(output);
        shooterR.setPower(output);
    }

    private DcMotor.RunMode runMode() {
        return usingPid ? DcMotor.RunMode.RUN_WITHOUT_ENCODER : DcMotor.RunMode.RUN_USING_ENCODER;
    }

    private void stopMotor() {
        if (usingPid) {
            shooterL.setPower(0.0);
            shooterR.setPower(0.0);
        } else {
            shooterL.setVelocity(0.0);
            shooterR.setVelocity(0.0);
        }
        commandedVel = 0.0;
        feedforward = pTerm = iTerm = dTerm = output = 0.0;
        resetController();
    }

    private void updateControlMode() {
        if (usingPid == USE_PID) {
            return;
        }
        stopMotor();
        usingPid = USE_PID;
        shooterL.setMode(runMode());
        shooterR.setMode(runMode());
        resetController();
    }

    private void resetController() {
        integral = 0.0;
        previousError = 0.0;
        hasPreviousError = false;
        loopTimer.reset();
    }
}
