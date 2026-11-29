package org.firstinspires.ftc.teamcode.subsystem.autoaim;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;


public class ChassisMotionPredictor {

    static final class Prediction {
        final double x;
        final double y;
        final double heading;
        final double vx;
        final double vy;
        final double omega;

        Prediction(double x, double y, double heading, double vx, double vy, double omega) {
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.vx = vx;
            this.vy = vy;
            this.omega = omega;
        }
    }

    private boolean initialized = false;

    private double forward = 0.0;
    private double lateral = 0.0;
    private double forwardAccel = 0.0;
    private double lateralAccel = 0.0;
    private double omega = 0.0;

    void reset() {
        initialized = false;
    }


    void update(Pose pose, Velocity fieldVelocity, double dt) {
        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());
        double rawForward = fieldVelocity.vx * cos + fieldVelocity.vy * sin;
        double rawLateral = -fieldVelocity.vx * sin + fieldVelocity.vy * cos;

        if (!initialized || dt <= 0.0) {
            forward = rawForward;
            lateral = rawLateral;
            forwardAccel = 0.0;
            lateralAccel = 0.0;
            omega = fieldVelocity.omega;
            initialized = true;
            return;
        }

        double lastForward = forward;
        double lastLateral = lateral;
        forward += AutoAimConfig.CHASSIS_VEL_FILTER_ALPHA * (rawForward - forward);
        lateral += AutoAimConfig.CHASSIS_VEL_FILTER_ALPHA * (rawLateral - lateral);

        double accelAlpha = AutoAimConfig.CHASSIS_ACCEL_FILTER_ALPHA;
        forwardAccel += accelAlpha * ((forward - lastForward) / dt - forwardAccel);
        lateralAccel += accelAlpha * ((lateral - lastLateral) / dt - lateralAccel);

        omega += AutoAimConfig.OMEGA_FILTER_ALPHA * (fieldVelocity.omega - omega);
    }

    Prediction current(Pose pose) {
        return predict(pose, 0.0, false);
    }


    Prediction predict(Pose pose, double horizon, boolean braking) {
        double predictedForwardAccel = predictAxisAccel(
                forward, forwardAccel, braking, AutoAimConfig.FORWARD_BRAKE_DECEL);
        double predictedLateralAccel = predictAxisAccel(
                lateral, lateralAccel, braking, AutoAimConfig.LATERAL_BRAKE_DECEL);

        double[] forwardMotion = integrateAxis(forward, predictedForwardAccel, horizon, braking);
        double[] lateralMotion = integrateAxis(lateral, predictedLateralAccel, horizon, braking);

        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());
        return new Prediction(
                pose.x() + forwardMotion[0] * cos - lateralMotion[0] * sin,
                pose.y() + forwardMotion[0] * sin + lateralMotion[0] * cos,
                pose.heading() + omega * horizon,
                forwardMotion[1] * cos - lateralMotion[1] * sin,
                forwardMotion[1] * sin + lateralMotion[1] * cos,
                omega
        );
    }

    double speed() {
        return Math.hypot(forward, lateral);
    }

    private static double predictAxisAccel(
            double velocity, double measuredAccel, boolean braking, double brakeDecel) {
        if (!braking || Math.abs(velocity) < 1e-4) {
            return measuredAccel;
        }
        double brakeAccel = -Math.signum(velocity) * brakeDecel;
        double w = AutoAimConfig.BRAKE_PREDICTION_WEIGHT;
        return measuredAccel * (1.0 - w) + brakeAccel * w;
    }


    static double[] integrateAxis(double v0, double accel, double horizon, boolean braking) {
        double vEnd = v0 + accel * horizon;
        boolean crossesZero = (v0 > 0.0 && vEnd < 0.0) || (v0 < 0.0 && vEnd > 0.0);
        if (braking && crossesZero) {
            double stopTime = -v0 / accel;
            return new double[]{0.5 * v0 * stopTime, 0.0};
        }
        return new double[]{v0 * horizon + 0.5 * accel * horizon * horizon, vEnd};
    }
}
