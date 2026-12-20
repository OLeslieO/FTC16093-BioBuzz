package org.firstinspires.ftc.teamcode.subsystem.vision;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.subsystem.PPDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.autoaim.AutoAimConfig;
import org.firstinspires.ftc.teamcode.subsystem.autoaim.TurretAimCalculator;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldConstants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.DoubleSupplier;


public class LimelightLocalizer {

    private static final int HISTORY_SIZE = 64;

    private static final class Delta {
        final double x, y, heading;

        Delta(double x, double y, double heading) {
            this.x = x;
            this.y = y;
            this.heading = heading;
        }
    }

    private final Limelight3A limelight;
    private final PPDriveSubsystem drive;
    private final DoubleSupplier turretAngle;
    private final DoubleSupplier turretRate;
    private final Runnable onPoseCorrected;
    private final long startedAtMs;

    private final long[] historyNanos = new long[HISTORY_SIZE];
    private final double[] historyAngle = new double[HISTORY_SIZE];
    private final double[] historyRate = new double[HISTORY_SIZE];
    private int historyCount;
    private int historyHead;

    private int pipeline = -1;
    private boolean autoApply;
    private boolean paused;
    private boolean forceRequested;
    private boolean stopped;

    private boolean slow;
    private long slowSinceNanos;

    private double lastPhysicalTimestamp = Double.NaN;
    private long lastPhysicalSeenNanos;
    private double lastProcessedTimestamp = Double.NaN;
    private long lastProcessedNanos;

    private String status = "初始化";
    private String correctionStatus = "等待视觉";
    private Alliance seenHive;
    private int seenCell = -1;
    private int tagCount;
    private long resultAgeMs = -1;
    private double captureAgeMs = Double.NaN;
    private double tagDistanceM = Double.NaN;
    private HiveMath.Solve solve;
    private double turretAtCaptureDeg = Double.NaN;
    private double turretRateAtCaptureDeg = Double.NaN;
    private Pose turretBasePose;
    private Pose visionPose;
    private double positionErrorIn = Double.NaN;
    private double headingErrorDeg = Double.NaN;
    private double aimErrorDeg = Double.NaN;
    private double spreadIn, spreadDeg;

    private final List<Delta> deltas = new ArrayList<>();
    private boolean hasCorrected;
    private long lastCorrectionNanos;
    private int correctionCount;
    private Pose lastCorrectionShift;

    private double lastHiveTiltDeg = Double.NaN;
    private Alliance lastHive;

    public LimelightLocalizer(HardwareMap hardwareMap, PPDriveSubsystem drive,
                              DoubleSupplier turretAngle, DoubleSupplier turretRate,
                              Runnable onPoseCorrected) {
        this.drive = drive;
        this.turretAngle = turretAngle;
        this.turretRate = turretRate;
        this.onPoseCorrected = onPoseCorrected != null ? onPoseCorrected : () -> { };
        limelight = hardwareMap.tryGet(Limelight3A.class, LimelightConfig.LIMELIGHT_NAME);
        if (limelight == null) {
            startedAtMs = 0;
            status = "Limelight 未在配置中找到: " + LimelightConfig.LIMELIGHT_NAME;
            return;
        }
        limelight.setPollRateHz(LimelightConfig.POLL_RATE_HZ);
        switchPipelineIfNeeded();
        startedAtMs = System.currentTimeMillis();
        limelight.start();
    }


    public void setAutoApply(boolean autoApply) {
        this.autoApply = autoApply;
    }

    public boolean isAutoApply() {
        return autoApply;
    }

    public void setPaused(boolean paused) {
        if (paused && !this.paused) deltas.clear();
        this.paused = paused;
    }

    public void requestForcedCorrection() {
        forceRequested = true;
        deltas.clear();
    }

    public void stop() {
        if (stopped) return;
        stopped = true;
        if (limelight != null) limelight.stop();
        status = "Limelight 已停止";
    }


    public void update() {
        long now = System.nanoTime();
        double angle = turretAngle.getAsDouble();
        double rate = turretRate.getAsDouble();
        recordTurret(now, angle, rate);
        updateSlowState(now, rate);
        clearFrame();
        if (stopped) return;
        if (limelight == null) return;

        switchPipelineIfNeeded();
        updateMt2(angle);
        LLResult result = readFrame(now);
        if (result == null) {
            deltas.clear();
            return;
        }

        double captureLatency = result.getCaptureLatency();
        double targetingLatency = result.getTargetingLatency();
        if (captureLatency < 0 || targetingLatency < 0) {
            status = "延迟数据无效";
            return;
        }
        captureAgeMs = resultAgeMs + captureLatency + targetingLatency;
        if (!Double.isFinite(captureAgeMs) || captureAgeMs > LimelightConfig.MAX_RESULT_AGE_MS) {
            status = String.format(Locale.US, "拍摄时间过旧 %.0f ms", captureAgeMs);
            return;
        }
        long captureNanos = now - (long) (captureAgeMs * 1e6);

        Pose3D botpose = result.getBotpose();
        if (botpose == null || botpose.getPosition() == null || botpose.getOrientation() == null) {
            status = "缺少 MT1 位姿";
            return;
        }
        Position p = botpose.getPosition().toUnit(DistanceUnit.INCH);
        if (p.x == 0.0 && p.y == 0.0 && p.z == 0.0) {
            status = "MT1 全 0：field map 未覆盖这些 tag ID";
            return;
        }
        double[] level = HiveMath.toLevelMap(p.x, p.y, p.z,
                botpose.getOrientation().getYaw(AngleUnit.RADIANS),
                botpose.getOrientation().getPitch(AngleUnit.RADIANS),
                botpose.getOrientation().getRoll(AngleUnit.RADIANS),
                Math.toRadians(HiveMath.cellMapTiltDeg(seenCell, LimelightConfig.MAP_CELL_UP_TILT_DEG)),
                LimelightConfig.HIVE_PIVOT_HEIGHT_IN);
        solve = HiveMath.solveFlat(level[0], level[1], level[2], level[3], level[4], level[5],
                LimelightConfig.HIVE_PIVOT_HEIGHT_IN,
                LimelightConfig.MAX_SOLVE_TILT_DEG,
                LimelightConfig.LEVEL_TOLERANCE_DEG);
        if (!solve.ok) {
            status = solve.status;
            deltas.clear();
            return;
        }
        lastHiveTiltDeg = solve.relativeTiltDeg;
        lastHive = seenHive;

        double[] turret = turretAt(captureNanos);
        if (turret == null) {
            status = "云台角度历史不足";
            return;
        }
        turretAtCaptureDeg = Math.toDegrees(turret[0]);
        turretRateAtCaptureDeg = Math.toDegrees(turret[1]);

        double[] base = HiveMath.ftcToPedro(solve.x, solve.y, solve.heading,
                LimelightConfig.FTC_TO_PEDRO_ROTATION_DEG, FieldConstants.FIELD_SIZE / 2.0);
        turretBasePose = new Pose(base[0], base[1], base[2]);
        double[] robot = HiveMath.turretBaseToRobot(base[0], base[1], base[2], turret[0],
                AutoAimConfig.PIVOT_OFFSET_FORWARD_IN, AutoAimConfig.PIVOT_OFFSET_LEFT_IN);
        visionPose = new Pose(robot[0], robot[1], robot[2]);
        status = "视觉位姿有效";

        updateCorrection(now, captureNanos, result.getTimestamp());
    }


    private LLResult readFrame(long now) {
        if (!limelight.isConnected()) {
            status = "Limelight 未连接";
            return null;
        }
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            status = "没有结果";
            return null;
        }
        if (!result.isValid()) {
            status = "结果无效（没看到 tag）";
            return null;
        }
        if (result.getPipelineIndex() != pipeline) {
            status = "等待 pipeline " + pipeline + "，当前 " + result.getPipelineIndex();
            return null;
        }
        resultAgeMs = result.getStaleness();
        if (resultAgeMs < 0 || resultAgeMs > LimelightConfig.MAX_RESULT_AGE_MS) {
            status = "结果过期 " + resultAgeMs + " ms";
            return null;
        }
        if (result.getControlHubTimeStamp() < startedAtMs) {
            status = "等待本 OpMode 的新帧";
            return null;
        }
        double timestamp = result.getTimestamp();
        if (!Double.isFinite(timestamp) || timestamp <= 0) {
            status = "帧时间戳无效";
            return null;
        }
        if (timestamp != lastPhysicalTimestamp) {
            lastPhysicalTimestamp = timestamp;
            lastPhysicalSeenNanos = now;
        }
        long frozenMs = (now - lastPhysicalSeenNanos) / 1_000_000L;
        if (frozenMs > LimelightConfig.MAX_RESULT_AGE_MS) {
            status = "相机卡帧 " + frozenMs + " ms";
            return null;
        }

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) {
            status = "没有 AprilTag";
            return null;
        }
        Alliance hive = null;
        int cell = -1;
        int usable = 0;
        for (LLResultTypes.FiducialResult f : fiducials) {
            Alliance owner = hiveOf(f.getFiducialId());
            if (owner == null) {
                status = "非 HIVE tag: " + f.getFiducialId();
                return null;
            }
            if (LimelightConfig.ONLY_OWN_HIVE && owner != Alliance.get()) {
                // MT1 已经把这个 tag 算进 botpose 了，只能整帧丢弃；在 pipeline 里设 ID 过滤可从源头避免
                status = "看到对方 HIVE tag " + f.getFiducialId() + "，整帧忽略";
                return null;
            }
            if (hive != null && hive != owner) {
                status = "同时看到两个 HIVE 的 tag（倾角不同，无法解算）";
                return null;
            }
            hive = owner;
            int c = HiveMath.cellOf(f.getFiducialId());
            if (cell >= 0 && c != cell && LimelightConfig.MAP_CELL_UP_TILT_DEG != 0.0) {
                status = "同一帧看到同一 HIVE 两端的 CELL（朝上地图里两端状态不同，无法一起解算）";
                return null;
            }
            cell = c;
            double area = f.getTargetArea() * 100.0;
            if (Double.isFinite(area) && area >= LimelightConfig.MIN_TAG_AREA) usable++;
        }
        seenHive = hive;
        seenCell = cell;
        tagCount = result.getBotposeTagCount();
        int required = Math.max(1, LimelightConfig.MIN_TAGS);
        if (tagCount < required || usable < required) {
            status = "tag 数量不足: MT1 " + tagCount + " / 可用 " + usable;
            return null;
        }
        tagDistanceM = result.getBotposeAvgDist();
        if (Double.isFinite(tagDistanceM) && tagDistanceM > LimelightConfig.MAX_TAG_DISTANCE_M) {
            status = String.format(Locale.US, "tag 太远 %.2f m", tagDistanceM);
            return null;
        }
        return result;
    }

    private static Alliance hiveOf(int id) {
        if (id >= 30 && id <= 37) return Alliance.RED;
        if (id >= 38 && id <= 45) return Alliance.BLUE;
        return null;
    }

    private void switchPipelineIfNeeded() {
        int wanted = Alliance.get() == Alliance.BLUE
                ? LimelightConfig.BLUE_PIPELINE : LimelightConfig.RED_PIPELINE;
        if (wanted != pipeline && limelight != null) {
            limelight.pipelineSwitch(wanted);
            pipeline = wanted;
            deltas.clear();
        }
    }


    private void updateCorrection(long now, long captureNanos, double frameTimestamp) {
        boolean newFrame = frameTimestamp != lastProcessedTimestamp;
        if (!newFrame) return;
        if (frameTimestamp < lastProcessedTimestamp
                || now - lastProcessedNanos > LimelightConfig.MAX_RESULT_AGE_MS * 1_000_000L) {
            deltas.clear();
        }
        lastProcessedTimestamp = frameTimestamp;
        lastProcessedNanos = now;

        Pose odom = drive.getPose();
        Delta delta = new Delta(
                visionPose.x() - odom.x(),
                visionPose.y() - odom.y(),
                HiveMath.normalizeSigned(visionPose.heading() - odom.heading()));
        positionErrorIn = Math.hypot(delta.x, delta.y);
        headingErrorDeg = Math.toDegrees(delta.heading);
        aimErrorDeg = aimDifferenceDeg(odom, visionPose);

        if (paused) {
            deltas.clear();
            correctionStatus = "已暂停（射击中）";
            return;
        }
        if (!slow || captureNanos < slowSinceNanos) {
            deltas.clear();
            correctionStatus = "等待底盘和云台静止";
            return;
        }

        boolean needed = forceRequested
                || positionErrorIn > LimelightConfig.POSITION_TRIGGER_IN
                || Math.abs(headingErrorDeg) > LimelightConfig.HEADING_TRIGGER_DEG
                || (Double.isFinite(aimErrorDeg) && aimErrorDeg > LimelightConfig.AIM_TRIGGER_DEG);
        if (!needed) {
            deltas.clear();
            correctionStatus = "视觉与里程计一致，无需纠正";
            return;
        }

        int frames = Math.max(1, LimelightConfig.CONFIRM_FRAMES);
        if (deltas.size() >= frames) deltas.remove(0);
        deltas.add(delta);
        computeSpread();
        if (spreadIn > LimelightConfig.MAX_SPREAD_IN || spreadDeg > LimelightConfig.MAX_SPREAD_DEG) {
            deltas.clear();
            deltas.add(delta);
            correctionStatus = "帧间不一致，重新确认";
            return;
        }
        if (deltas.size() < frames) {
            correctionStatus = "确认中 " + deltas.size() + "/" + frames;
            return;
        }
        boolean coolingDown = hasCorrected
                && now - lastCorrectionNanos < LimelightConfig.COOLDOWN_MS * 1_000_000L;
        if (coolingDown && !forceRequested) {
            correctionStatus = "冷却中";
            return;
        }

        double sx = 0, sy = 0, sh = 0;
        for (Delta d : deltas) {
            sx += d.x;
            sy += d.y;
            sh += HiveMath.normalizeSigned(d.heading - delta.heading);
        }
        int n = deltas.size();
        double meanHeading = HiveMath.normalizeSigned(delta.heading + sh / n);
        boolean correctHeading = LimelightConfig.ALWAYS_CORRECT_HEADING || forceRequested
                || Math.abs(Math.toDegrees(meanHeading)) > LimelightConfig.HEADING_TRIGGER_DEG;
        Pose corrected = new Pose(
                odom.x() + sx / n,
                odom.y() + sy / n,
                correctHeading ? HiveMath.normalizeSigned(odom.heading() + meanHeading) : odom.heading());
        deltas.clear();

        if (!autoApply) {
            correctionStatus = String.format(Locale.US,
                    "【仅显示】会纠正 Δ(%.1f, %.1f) in %s", sx / n, sy / n,
                    correctHeading ? String.format(Locale.US, "%.1f°", Math.toDegrees(meanHeading)) : "heading 不变");
            return;
        }
        drive.setPose(corrected);
        onPoseCorrected.run();
        hasCorrected = true;
        lastCorrectionNanos = now;
        correctionCount++;
        lastCorrectionShift = new Pose(sx / n, sy / n, correctHeading ? meanHeading : 0.0);
        forceRequested = false;
        correctionStatus = "已纠正 #" + correctionCount;
    }

    private void computeSpread() {
        spreadIn = 0;
        spreadDeg = 0;
        for (int i = 0; i < deltas.size(); i++) {
            for (int j = 0; j < i; j++) {
                Delta a = deltas.get(i);
                Delta b = deltas.get(j);
                spreadIn = Math.max(spreadIn, Math.hypot(a.x - b.x, a.y - b.y));
                spreadDeg = Math.max(spreadDeg,
                        Math.abs(Math.toDegrees(HiveMath.normalizeSigned(a.heading - b.heading))));
            }
        }
    }

    private static double aimDifferenceDeg(Pose odom, Pose vision) {
        Pose aim = FieldConstants.getAimPose();
        Pose a = TurretAimCalculator.pivotPose(odom,
                AutoAimConfig.PIVOT_OFFSET_FORWARD_IN, AutoAimConfig.PIVOT_OFFSET_LEFT_IN);
        Pose b = TurretAimCalculator.pivotPose(vision,
                AutoAimConfig.PIVOT_OFFSET_FORWARD_IN, AutoAimConfig.PIVOT_OFFSET_LEFT_IN);
        double ea = TurretAimCalculator.fieldAngleToAim(a, aim) - odom.heading();
        double eb = TurretAimCalculator.fieldAngleToAim(b, aim) - vision.heading();
        return Math.abs(Math.toDegrees(HiveMath.normalizeSigned(eb - ea)));
    }


    private void updateSlowState(long now, double turretRateRad) {
        Velocity v = drive.getVelocity();
        boolean isSlow = v != null
                && Math.hypot(v.vx, v.vy) <= LimelightConfig.MAX_CHASSIS_SPEED_IN_S
                && Math.abs(Math.toDegrees(v.omega)) <= LimelightConfig.MAX_CHASSIS_TURN_DEG_S
                && Math.abs(Math.toDegrees(turretRateRad)) <= LimelightConfig.MAX_TURRET_RATE_DEG_S;
        if (isSlow && !slow) slowSinceNanos = now;
        slow = isSlow;
    }

    private void recordTurret(long now, double angle, double rate) {
        historyNanos[historyHead] = now;
        historyAngle[historyHead] = angle;
        historyRate[historyHead] = rate;
        historyHead = (historyHead + 1) % HISTORY_SIZE;
        if (historyCount < HISTORY_SIZE) historyCount++;
    }

    private double[] turretAt(long t) {
        if (historyCount == 0) return null;
        int newest = (historyHead - 1 + HISTORY_SIZE) % HISTORY_SIZE;
        if (t >= historyNanos[newest]) {
            return new double[]{historyAngle[newest], historyRate[newest]};
        }
        int later = newest;
        for (int k = 1; k < historyCount; k++) {
            int earlier = (newest - k + HISTORY_SIZE) % HISTORY_SIZE;
            if (historyNanos[earlier] <= t) {
                double span = historyNanos[later] - historyNanos[earlier];
                double f = span > 0 ? (t - historyNanos[earlier]) / span : 1.0;
                return new double[]{
                        historyAngle[earlier] + f * (historyAngle[later] - historyAngle[earlier]),
                        historyRate[earlier] + f * (historyRate[later] - historyRate[earlier])
                };
            }
            later = earlier;
        }
        return null;
    }

    private void clearFrame() {
        seenHive = null;
        seenCell = -1;
        tagCount = 0;
        resultAgeMs = -1;
        captureAgeMs = Double.NaN;
        tagDistanceM = Double.NaN;
        solve = null;
        turretAtCaptureDeg = Double.NaN;
        turretRateAtCaptureDeg = Double.NaN;
        turretBasePose = null;
        visionPose = null;
        positionErrorIn = Double.NaN;
        headingErrorDeg = Double.NaN;
        aimErrorDeg = Double.NaN;
    }

    public Pose getVisionPose() {
        return visionPose;
    }

    public String getStatus() {
        return status;
    }

    public String getCorrectionStatus() {
        return correctionStatus;
    }

    public int getCorrectionCount() {
        return correctionCount;
    }

    public double getHiveTiltDeg() {
        return lastHiveTiltDeg;
    }

    public int getUpCellSide() {
        if (!Double.isFinite(lastHiveTiltDeg)
                || Math.abs(lastHiveTiltDeg) <= LimelightConfig.HIGH_TILT_THRESHOLD_DEG) return 0;
        return -Math.sin(Math.toRadians(lastHiveTiltDeg)) > 0 ? 1 : -1;
    }

    // ---------------- MegaTag2（仅显示，不参与纠偏）----------------

    private Pose mt2Pose;
    private String mt2Status = "无";

    /**
     * MT2 需要每帧告诉 Limelight 相机 yaw（FTC 场地坐标，度）。
     * 相机装在云台上：yaw = 底盘 heading + 云台角。
     * 注意：MT2 不知道 HIVE 倾斜，且 heading 来自里程计，只能当参考看。
     */
    private void updateMt2(double turretAngleRad) {
        Pose odom = drive.getPose();
        double baseHeadingFtc = odom.heading() + turretAngleRad
                - Math.toRadians(LimelightConfig.FTC_TO_PEDRO_ROTATION_DEG);
        limelight.updateRobotOrientation(Math.toDegrees(HiveMath.normalizeSigned(baseHeadingFtc)));

        mt2Pose = null;
        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid()) {
            mt2Status = "没有有效帧";
            return;
        }
        if (LimelightConfig.ONLY_OWN_HIVE && r.getFiducialResults() != null) {
            for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
                if (hiveOf(f.getFiducialId()) != Alliance.get()) {
                    mt2Status = "看到非本方 tag " + f.getFiducialId() + "，忽略";
                    return;
                }
            }
        }
        Pose3D mt2 = r.getBotpose_MT2();
        if (mt2 == null || mt2.getPosition() == null) {
            mt2Status = "没有 MT2 输出";
            return;
        }
        Position q = mt2.getPosition().toUnit(DistanceUnit.INCH);
        if (q.x == 0.0 && q.y == 0.0) {
            mt2Status = "MT2 全 0";
            return;
        }
        double[] base = HiveMath.ftcToPedro(q.x, q.y, mt2.getOrientation().getYaw(AngleUnit.RADIANS),
                LimelightConfig.FTC_TO_PEDRO_ROTATION_DEG, FieldConstants.FIELD_SIZE / 2.0);
        double[] robot = HiveMath.turretBaseToRobot(base[0], base[1], base[2], turretAngleRad,
                AutoAimConfig.PIVOT_OFFSET_FORWARD_IN, AutoAimConfig.PIVOT_OFFSET_LEFT_IN);
        mt2Pose = new Pose(robot[0], robot[1], robot[2]);
        mt2Status = "有效";
    }

    /** MT2 解出的底盘位姿（Pedro 坐标），无效时为 null */
    public Pose getMt2Pose() {
        return mt2Pose;
    }

    public String getMt2Status() {
        return mt2Status;
    }

    public void addTelemetry(Telemetry t) {
        t.addData("LL 状态", status);
        t.addData("LL 纠偏", "%s%s%s", correctionStatus,
                autoApply ? "" : "（未开启自动应用）", paused ? " [暂停]" : "");
        t.addData("LL 帧", "HIVE %s  tags %d  距离 %.2f m  拍摄延迟 %.0f ms",
                seenHive, tagCount, tagDistanceM, captureAgeMs);
        if (solve != null) {
            t.addData("LL HIVE", "CELL %d  倾角 %.1f°  水平误差 %.1f°  候选 φ %.1f/%.1f",
                    seenCell, solve.relativeTiltDeg, solve.levelErrorDeg,
                    solve.candidatePhiDeg[0], solve.candidatePhiDeg[1]);
        }
        int up = getUpCellSide();
        t.addData("LL 朝上 CELL", "%s HIVE: %s", lastHive,
                up > 0 ? "观众侧" : up < 0 ? "远离观众侧" : "未知");
        t.addData("LL 云台@拍摄", "%.1f°  %.1f°/s  静止=%b", turretAtCaptureDeg, turretRateAtCaptureDeg, slow);
        if (turretBasePose != null) {
            t.addData("LL 云台底座", "(%.2f, %.2f, %.1f°)",
                    turretBasePose.x(), turretBasePose.y(), Math.toDegrees(turretBasePose.heading()));
        }
        if (visionPose != null) {
            t.addData("LL 视觉底盘", "(%.2f, %.2f, %.1f°)",
                    visionPose.x(), visionPose.y(), Math.toDegrees(visionPose.heading()));
            t.addData("LL 偏差", "位置 %.2f in  heading %.1f°  瞄准 %.2f°  一致性 %.2f in / %.1f°",
                    positionErrorIn, headingErrorDeg, aimErrorDeg, spreadIn, spreadDeg);
        }
        if (lastCorrectionShift != null) {
            t.addData("LL 上次纠正", "#%d  Δ(%.2f, %.2f) in  %.1f°  %.1f s 前", correctionCount,
                    lastCorrectionShift.x(), lastCorrectionShift.y(),
                    Math.toDegrees(lastCorrectionShift.heading()),
                    (System.nanoTime() - lastCorrectionNanos) / 1e9);
        }
    }
}
