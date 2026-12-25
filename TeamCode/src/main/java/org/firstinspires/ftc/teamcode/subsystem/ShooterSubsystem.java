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
    // 默认对实测速度和 Hood 位置做分段线性插值。旧版拟合曲线仅覆盖至 68.69 in。
    public static boolean USE_FITTED_CURVES = false;

    // 新飞轮静止标定，23 个实测点按到瞄准点 (58, 54) 的距离 (in) 升序排列。
    // 飞轮速度 (ticks/s) 和 Hood 位置按相同下标对应，两种模式超出范围均取端点。
    public static double[] SHOT_DIST_IN = {
            23.25, 26.56, 29.19, 32.36, 33.41, 35.00, 37.06,
            38.59, 40.38, 43.54, 43.75, 45.23, 47.00,
            49.24, 55.00, 57.43, 60.71, 63.33, 64.69, 68.69,
            76.74, 82.94, 88.36,
    };
    public static double[] SHOT_VEL = {
             1530,  1550,  1560,  1570,  1565,  1580,  1590,
             1580,  1610,  1600,  1610,  1630,  1600,
             1610,  1650,  1695,  1710,  1725,  1730,  1750,
             1770,  1800,  1820,
    };
    public static double[] SHOT_HOOD = {
             0.64,  0.62,  0.59,  0.54,  0.50,  0.52,  0.50,
             0.47,  0.47,  0.40,  0.39,  0.34,  0.36,
             0.37,  0.31,  0.28,  0.26,  0.23,  0.21,  0.19,
             0.18,  0.16,  0.14,
    };
    public static double MIN_SHOT_VEL = 1000.0;
    public static double MAX_SHOT_VEL = 1870.0;

    // PIDF controller
    public static boolean USE_PID = true;
    public static double VELOCITY_P = 0.0078;
    public static double VELOCITY_I = 0;
    public static double VELOCITY_D = 0;
    public static boolean USE_F = true;
    public static double VELOCITY_F = 0.00038;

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

    // 保留旧版 23 点拟合系数，与当前分段线性插值表独立。
    // Hood 使用 SciPy make_smoothing_spline(lam=10.5)，每行存放区间左端点及局部三次多项式系数。
    // t = 距离 - 左端点，Hood = c0 + c1*t + c2*t² + c3*t³。
    private static final double[][] HOOD_SPLINE = {
            {23.25,  0.644291441709, -0.008207950564, -0.000000000000, -0.000068118122},
            {26.56,  0.614652842682, -0.010446877445, -0.000676412955,  0.000016757391},
            {29.19,  0.582803715415, -0.013657082004, -0.000544197143,  0.000130984130},
            {32.36,  0.538214683958, -0.013158552617,  0.000701461934,  0.000159322480},
            {33.41,  0.525356001178, -0.011158523454,  0.001203327746, -0.000243153729},
            {35.00,  0.509678681821, -0.009176092052,  0.000043484457, -0.000079323282},
            {37.06,  0.490267033301, -0.010006784927, -0.000446733425,  0.000075168253},
            {38.59,  0.474180114973, -0.010845905119, -0.000101711144,  0.000008817222},
            {40.38,  0.454490621888, -0.011125277237, -0.000054362664,  0.000254997827},
            {43.54,  0.426838229898, -0.003829930384,  0.002363016732, -0.000171005823},
            {43.75,  0.426136569871, -0.002860087427,  0.002255283063, -0.000744602170},
            {44.29,  0.425132515165, -0.001075759696,  0.001049027548, -0.000349880188},
            {46.59,  0.423950631345, -0.001802831561, -0.001365145750, -0.000095128305},
            {47.22,  0.422249234566, -0.003636184479, -0.001544938247,  0.000027899718},
            {50.39,  0.396086345700, -0.012590008535, -0.001279611929,  0.000090021215},
            {51.82,  0.375729195727, -0.015697445506, -0.000893420918,  0.000157811759},
            {53.45,  0.348452072317, -0.017352127511, -0.000121721417,  0.000182382039},
            {55.09,  0.320471678238, -0.016279769560,  0.000775598217,  0.000016164925},
            {57.43,  0.286831002692, -0.012384431921,  0.000889075988, -0.000092263690},
            {60.71,  0.252519341353, -0.009529922476, -0.000018798718,  0.000026476924},
            {63.33,  0.227898082820, -0.009083183170,  0.000189309904,  0.000059840689},
            {64.69,  0.216045627926, -0.008236216219,  0.000433459913, -0.000036121659},
    };
    private static final double FIT_MAX_DIST_IN = 68.69;

    private static double fittedDistance(double distance) {
        return Range.clip(distance, HOOD_SPLINE[0][0], FIT_MAX_DIST_IN);
    }

    public static double velocityForDistance(double distance) {
        if (!Double.isFinite(distance)) return ACCELERATE_VEL;
        double v = USE_FITTED_CURVES
                ? 1407.4221277820 + 4.9477842366 * fittedDistance(distance)
                : TurretAimCalculator.interpolate(SHOT_DIST_IN, SHOT_VEL, distance, ACCELERATE_VEL);
        return Range.clip(v, MIN_SHOT_VEL, MAX_SHOT_VEL);
    }

    public static double hoodForDistance(double distance) {
        if (!Double.isFinite(distance)) return HOOD_POSITION;
        if (!USE_FITTED_CURVES) {
            return TurretAimCalculator.interpolate(SHOT_DIST_IN, SHOT_HOOD, distance, HOOD_POSITION);
        }
        double d = fittedDistance(distance);
        int i = 0;
        while (i + 1 < HOOD_SPLINE.length && d >= HOOD_SPLINE[i + 1][0]) {
            i++;
        }
        double[] c = HOOD_SPLINE[i];
        double t = d - c[0];
        return ((c[4] * t + c[3]) * t + c[2]) * t + c[1];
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
        if (state != State.ACCELERATE || !USE_DISTANCE_TABLE || distanceSupplier == null) {
            return Double.NaN;
        }
        if (!USE_FITTED_CURVES && (SHOT_DIST_IN == null || SHOT_VEL == null || SHOT_HOOD == null
                || SHOT_DIST_IN.length == 0 || SHOT_DIST_IN.length != SHOT_VEL.length
                || SHOT_DIST_IN.length != SHOT_HOOD.length)) {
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
