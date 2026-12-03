package org.firstinspires.ftc.teamcode.subsystem.vision;

public final class HiveMath {

    private static final double COINCIDENT_TOLERANCE = 1e-4;
    private static final double TILT_NUMERIC_TOLERANCE_DEG = 0.01;

    private HiveMath() {
    }

    public static final class Solve {
        public boolean ok;
        public String status = "";
        public double x = Double.NaN;
        public double y = Double.NaN;
        public double heading = Double.NaN;
        public double relativeTiltDeg = Double.NaN;
        public double levelErrorDeg = Double.NaN;
        public int usableCandidates;
        public final double[] candidatePhiDeg = {Double.NaN, Double.NaN};
        public final double[] candidateLevelErrorDeg = {Double.NaN, Double.NaN};
    }


    public static Solve solveFlat(double x, double y, double z,
                                  double yaw, double pitch, double roll,
                                  double pivotHeight, double maxTiltDeg, double levelToleranceDeg) {
        Solve result = new Solve();
        if (!(Double.isFinite(pivotHeight) && pivotHeight > 0
                && Double.isFinite(maxTiltDeg) && maxTiltDeg > 0 && maxTiltDeg < 90
                && Double.isFinite(levelToleranceDeg) && levelToleranceDeg >= 0 && levelToleranceDeg < 90)) {
            result.status = "HIVE 参数无效";
            return result;
        }
        if (!(Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(z)
                && Double.isFinite(yaw) && Double.isFinite(pitch) && Double.isFinite(roll))) {
            result.status = "MT1 位姿含 NaN";
            return result;
        }
        double radius = Math.hypot(x, z - pivotHeight);
        if (radius < pivotHeight - 1e-9) {
            result.status = "倾角无实数解";
            return result;
        }
        double alpha = Math.asin(Math.max(-1.0, -pivotHeight / radius));
        double base = Math.atan2(z - pivotHeight, x);
        double[] roots = {alpha - base, Math.PI - alpha - base};

        // 姿态旋转矩阵需要的元素（ZYX：yaw-pitch-roll）
        double r00 = Math.cos(yaw) * Math.cos(pitch);
        double r10 = Math.sin(yaw) * Math.cos(pitch);
        double r20 = -Math.sin(pitch);
        double r02 = Math.cos(yaw) * Math.sin(pitch) * Math.cos(roll) + Math.sin(yaw) * Math.sin(roll);
        double r22 = Math.cos(pitch) * Math.cos(roll);

        int withinTilt = 0;
        for (int i = 0; i < roots.length; i++) {
            double phi = Math.atan2(Math.sin(roots[i]), Math.cos(roots[i]));
            double cos = Math.cos(phi);
            double sin = Math.sin(phi);
            double upZ = sin * r02 + cos * r22;
            double levelError = Math.toDegrees(Math.acos(Math.max(-1.0, Math.min(1.0, upZ))));
            result.candidatePhiDeg[i] = Math.toDegrees(phi);
            result.candidateLevelErrorDeg[i] = levelError;
            if (Math.abs(Math.toDegrees(phi)) > maxTiltDeg + TILT_NUMERIC_TOLERANCE_DEG) continue;
            withinTilt++;
            if (levelError > levelToleranceDeg) continue;

            double fx = x * cos - z * sin + pivotHeight * sin;
            if (Math.abs(fx) <= COINCIDENT_TOLERANCE) fx = 0.0;
            double heading = Math.atan2(r10, cos * r00 - sin * r20);
            if (!Double.isFinite(fx) || !Double.isFinite(heading)) continue;

            result.usableCandidates++;
            if (!result.ok || levelError < result.levelErrorDeg) {
                result.ok = true;
                result.x = fx;
                result.y = y;
                result.heading = heading;
                result.relativeTiltDeg = -Math.toDegrees(phi);
                result.levelErrorDeg = levelError;
            }
        }
        result.status = result.ok ? "HIVE 修正成功"
                : withinTilt == 0 ? "HIVE 倾角超过上限" : "机器人水平检查失败";
        return result;
    }


    public static double[] ftcToPedro(double xF, double yF, double headingF, double rotationDeg, double half) {
        double r = Math.toRadians(rotationDeg);
        double c = Math.cos(r);
        double s = Math.sin(r);
        return new double[]{
                half + c * xF - s * yF,
                half + s * xF + c * yF,
                normalizeSigned(headingF + r)
        };
    }

    public static double[] turretBaseToRobot(double pivotX, double pivotY, double turretFieldHeading,
                                             double turretAngle, double pivotForward, double pivotLeft) {
        double h = normalizeSigned(turretFieldHeading - turretAngle);
        double c = Math.cos(h);
        double s = Math.sin(h);
        return new double[]{
                pivotX - (pivotForward * c - pivotLeft * s),
                pivotY - (pivotForward * s + pivotLeft * c),
                h
        };
    }


    public static int cellOf(int id) {
        return id >= 30 && id <= 45 ? (id - 30) / 4 : -1;
    }


    public static double cellMapTiltDeg(int cell, double upTiltDeg) {
        return cell == 1 || cell == 2 ? upTiltDeg : -upTiltDeg;
    }


    public static double[] toLevelMap(double x, double y, double z,
                                      double yaw, double pitch, double roll,
                                      double theta, double pivotHeight) {
        if (theta == 0.0) return new double[]{x, y, z, yaw, pitch, roll};
        double c = Math.cos(theta);
        double s = Math.sin(theta);
        double dz = z - pivotHeight;
        double nx = c * x + s * dz;
        double nz = -s * x + c * dz + pivotHeight;

        // R = Rz(yaw) Ry(pitch) Rx(roll)
        double cy = Math.cos(yaw), sy = Math.sin(yaw);
        double cp = Math.cos(pitch), sp = Math.sin(pitch);
        double cr = Math.cos(roll), sr = Math.sin(roll);
        double[][] r = {
                {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
                {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
                {-sp, cp * sr, cp * cr}
        };
        // R' = Ry(theta) R
        double[][] q = new double[3][3];
        for (int j = 0; j < 3; j++) {
            q[0][j] = c * r[0][j] + s * r[2][j];
            q[1][j] = r[1][j];
            q[2][j] = -s * r[0][j] + c * r[2][j];
        }
        return new double[]{
                nx, y, nz,
                Math.atan2(q[1][0], q[0][0]),
                -Math.asin(Math.max(-1.0, Math.min(1.0, q[2][0]))),
                Math.atan2(q[2][1], q[2][2])
        };
    }

    public static double normalizeSigned(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }
}
