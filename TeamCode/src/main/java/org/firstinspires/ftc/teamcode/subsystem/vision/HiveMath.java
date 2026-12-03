package org.firstinspires.ftc.teamcode.subsystem.vision;

/**
 * 纯数学工具（不依赖 FTC / Pedro 类，可以在电脑上直接单测）。
 *
 * 1. solveFlat：HIVE 倾斜修正（移植自 16095 VisionMath.solveHiveFlatPose）。
 *    Limelight field map 按 HIVE 水平放 tag，HIVE 实际绕转轴（平行于 FTC y 轴，x=0，z=转轴高度）
 *    转了 φ，MT1 解出来的位姿等于真实位姿绕同一根轴转了 φ。
 *    利用"机器人在地面 z=0"解出 φ 的两个根，再用"机器人水平"挑出正确的那个。
 * 2. ftcToPedro：FTC 场地坐标（中心原点）→ Pedro 坐标（角落原点）。
 * 3. turretBaseToRobot：云台底座坐标系 → 底盘中心。
 *
 * 单位：长度 inch，角度 rad（除非名字带 Deg）。
 */
public final class HiveMath {

    private static final double COINCIDENT_TOLERANCE = 1e-4;
    private static final double TILT_NUMERIC_TOLERANCE_DEG = 0.01;

    private HiveMath() {
    }

    public static final class Solve {
        public boolean ok;
        public String status = "";
        /** 修正后云台底座在 FTC 场地坐标中的位置和朝向 */
        public double x = Double.NaN;
        public double y = Double.NaN;
        public double heading = Double.NaN;
        /** 相对 field map 的 HIVE 倾角（16095 的 hiveAngleDegrees = -φ） */
        public double relativeTiltDeg = Double.NaN;
        public double levelErrorDeg = Double.NaN;
        public int usableCandidates;
        public final double[] candidatePhiDeg = {Double.NaN, Double.NaN};
        public final double[] candidateLevelErrorDeg = {Double.NaN, Double.NaN};
    }

    /**
     * @param x,y,z            MT1 botpose 位置（inch，FTC 场地坐标）
     * @param yaw,pitch,roll   MT1 botpose 姿态（rad）
     * @param pivotHeight      HIVE 转轴高度（inch）
     * @param maxTiltDeg       允许的最大相对倾角
     * @param levelToleranceDeg 机器人"水平"判定容差
     */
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

    /**
     * FTC 场地坐标 → Pedro 坐标：先绕原点转 rotationDeg，再平移 half（半场宽）。
     * 默认 -90°：x_p = half + y_f，y_p = half - x_f，h_p = h_f - 90°。
     * @return {x, y, heading}
     */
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

    /**
     * 云台底座位姿 → 底盘中心位姿（TurretAimCalculator.pivotPose 的逆运算）。
     * 云台角度逆时针为正、相对车头：turretFieldHeading = robotHeading + turretAngle。
     * @return {x, y, heading}
     */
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

    /**
     * tag 所在 CELL：0 = 30-33（红，远离观众），1 = 34-37（红，观众侧），
     * 2 = 38-41（蓝，观众侧），3 = 42-45（蓝，远离观众）；不是 HIVE tag 返回 -1。
     */
    public static int cellOf(int id) {
        return id >= 30 && id <= 45 ? (id - 30) / 4 : -1;
    }

    /**
     * "每个 CELL 都按自己朝上画"的 field map 里，该 CELL 相对水平 HIVE 的倾角（度）。
     * 观众侧 CELL（FTC x>0，cell 1/2）朝 +x 倾，远离观众侧（cell 0/3）朝 -x 倾。
     */
    public static double cellMapTiltDeg(int cell, double upTiltDeg) {
        return cell == 1 || cell == 2 ? upTiltDeg : -upTiltDeg;
    }

    /**
     * 把"用朝上地图解出的 MT1 位姿"换成"用水平地图会解出的 MT1 位姿"。
     * 朝上地图 = 水平地图绕 HIVE 转轴转了 Ry(-θ)，所以 MT1 结果要绕同一根轴转 Ry(+θ) 回来，
     * 之后 solveFlat 照常用。θ = cellMapTiltDeg（弧度）；θ = 0 时原样返回。
     * @return {x, y, z, yaw, pitch, roll}
     */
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
