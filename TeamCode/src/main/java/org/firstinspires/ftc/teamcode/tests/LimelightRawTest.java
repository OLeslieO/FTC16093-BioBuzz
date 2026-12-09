package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.subsystem.autoaim.AutoAimConfig;
import org.firstinspires.ftc.teamcode.subsystem.vision.HiveMath;
import org.firstinspires.ftc.teamcode.subsystem.vision.LimelightConfig;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldConstants;

import java.util.List;
import java.util.Locale;


@TeleOp(name = "Limelight Raw Test", group = "test")
@Configurable
public class LimelightRawTest extends LinearOpMode {

    public static double MANUAL_TURRET_DEG = 0.0;
    public static boolean SHOW_MT2 = false;
    public static int MAX_TAGS_SHOWN = 6;
    /** true：读云台编码器（启动时云台必须摆在 0°，会清零编码器）；false：用 dpad 手动角度 */
    public static boolean USE_TURRET_ENCODER = true;

    @Override
    public void runOpMode() {
        Telemetry out = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        Limelight3A ll = hardwareMap.tryGet(Limelight3A.class, LimelightConfig.LIMELIGHT_NAME);
        int pipeline = LimelightConfig.RED_PIPELINE;
        DcMotorEx turretEncoder = USE_TURRET_ENCODER
                ? hardwareMap.tryGet(DcMotorEx.class, AutoAimConfig.ENCODER_NAME) : null;
        if (turretEncoder != null) {
            turretEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turretEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            turretEncoder.setPower(0.0);
        }
        if (ll != null) {
            ll.setPollRateHz(LimelightConfig.POLL_RATE_HZ);
            ll.pipelineSwitch(pipeline);
            ll.start();
        }

        while (opModeInInit()) {
            out.addLine("Limelight Raw Test");
            out.addData("相机", ll == null
                    ? "未配置，检查 Robot Configuration 里的名字: " + LimelightConfig.LIMELIGHT_NAME
                    : "已找到 " + LimelightConfig.LIMELIGHT_NAME);
            out.addData("控制", "A 换 pipeline / X 红蓝 / B 记录参考 / dpad 调手动云台角 / Y 显示 MT2");
            out.addData("云台角来源", turretEncoder != null
                    ? "编码器 " + AutoAimConfig.ENCODER_NAME + "（现在把云台摆到 0° 再按开始）" : "dpad 手动");
            if (ll != null) {
                out.addData("连接", ll.isConnected() ? "已连接" : "未连接");
            }
            out.update();
        }
        if (isStopRequested()) {
            if (ll != null) ll.stop();
            return;
        }

        boolean lastA = false, lastX = false, lastY = false, lastB = false;
        boolean lastUp = false, lastLeft = false, lastRight = false;
        boolean requestReference = false;
        double[] reference = null; // {底座 x, y, heading(FTC), 云台角}
        double lastFrameTimestamp = Double.NaN;
        long framesInWindow = 0;
        long windowStartNanos = System.nanoTime();
        double fps = 0.0;

        try {
            while (opModeIsActive()) {
                if (ll == null) {
                    out.addLine("Limelight 未配置");
                    out.update();
                    continue;
                }

                if (gamepad1.a && !lastA) {
                    pipeline = (pipeline + 1) % 3;
                    ll.pipelineSwitch(pipeline);
                }
                if (gamepad1.x && !lastX) {
                    Alliance.set(Alliance.isRed() ? Alliance.BLUE : Alliance.RED);
                    pipeline = Alliance.isRed() ? LimelightConfig.RED_PIPELINE : LimelightConfig.BLUE_PIPELINE;
                    ll.pipelineSwitch(pipeline);
                }
                if (gamepad1.b && !lastB) requestReference = true;
                lastB = gamepad1.b;
                if (gamepad1.y && !lastY) {
                    SHOW_MT2 = !SHOW_MT2;
                }
                if (gamepad1.dpad_right && !lastRight) MANUAL_TURRET_DEG -= 5.0;
                if (gamepad1.dpad_left && !lastLeft) MANUAL_TURRET_DEG += 5.0;
                if (gamepad1.dpad_up && !lastUp) MANUAL_TURRET_DEG = 0.0;
                lastA = gamepad1.a;
                lastX = gamepad1.x;
                lastY = gamepad1.y;
                lastUp = gamepad1.dpad_up;
                lastLeft = gamepad1.dpad_left;
                lastRight = gamepad1.dpad_right;

                // ---- 帧率 ----
                LLResult result = ll.getLatestResult();
                if (result != null && result.getTimestamp() != lastFrameTimestamp) {
                    lastFrameTimestamp = result.getTimestamp();
                    framesInWindow++;
                }
                long nowNanos = System.nanoTime();
                if (nowNanos - windowStartNanos >= 1_000_000_000L) {
                    fps = framesInWindow * 1e9 / (nowNanos - windowStartNanos);
                    framesInWindow = 0;
                    windowStartNanos = nowNanos;
                }

                out.addData("相机", "连接=%b  运行=%b  上次更新 %d ms  %.0f fps",
                        ll.isConnected(), ll.isRunning(), ll.getTimeSinceLastUpdate(), fps);
                out.addData("Pipeline", "目标 %d  实际 %s", pipeline,
                        result == null ? "无" : String.valueOf(result.getPipelineIndex()));
                out.addData("Pipeline 类型", "%s  %s", ll.getStatus().getPipelineType(), ll.getStatus().getName());
                double turretDeg = turretEncoder != null ? turretEncoderDeg(turretEncoder) : MANUAL_TURRET_DEG;
                out.addData("联盟 / 云台角", "%s  %.1f°（%s）", Alliance.get(), turretDeg,
                        turretEncoder != null ? "编码器" : "手动");

                if (result == null) {
                    out.addLine("没有 LLResult");
                    out.update();
                    continue;
                }

                out.addData("帧", "有效=%b  过期 %d ms  拍摄延迟 %.0f + %.0f ms  parse %.1f",
                        result.isValid(), result.getStaleness(),
                        result.getCaptureLatency(), result.getTargetingLatency(), result.getParseLatency());
                out.addData("帧", "时间戳 %.3f  控制中心时间 %d", result.getTimestamp(), result.getControlHubTimeStamp());

                List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
                out.addData("Tag 数量", "%d", tags == null ? 0 : tags.size());
                if (tags != null) {
                    int shown = 0;
                    for (LLResultTypes.FiducialResult tag : tags) {
                        if (shown++ >= MAX_TAGS_SHOWN) break;
                        Pose3D cam = tag.getTargetPoseCameraSpace();
                        String dist = cam == null ? "?" : String.format(Locale.US, "%.2f m",
                                cam.getPosition().toUnit(DistanceUnit.METER).z);
                        out.addData("Tag " + tag.getFiducialId(),
                                "%s  ta %.2f%%  tx %.1f ty %.1f  skew %.1f  距离 %s",
                                tag.getFamily(), tag.getTargetArea() * 100.0,
                                tag.getTargetXDegrees(), tag.getTargetYDegrees(),
                                tag.getSkew(), dist);
                    }
                }

                Pose3D botpose = result.getBotpose();
                out.addData("MT1 tags", "数量 %d  平均距离 %.2f m  span %.2f  平均面积 %.3f",
                        result.getBotposeTagCount(), result.getBotposeAvgDist(),
                        result.getBotposeSpan(), result.getBotposeAvgArea());
                boolean botposeValid = botpose != null && botpose.getPosition() != null
                        && result.getBotposeTagCount() > 0;
                Position p = botposeValid ? botpose.getPosition().toUnit(DistanceUnit.INCH) : null;
                if (!botposeValid) {
                    out.addLine("MT1 未输出：tag 数量 0，说明没有做场地解算");
                    out.addLine("检查 Advanced 里 Full 3D = Yes，以及 field map 里有没有这些 ID");
                } else if (p.x == 0.0 && p.y == 0.0 && p.z == 0.0) {
                    out.addLine("MT1 输出全 0，按无效处理");
                } else {
                    out.addData("MT1 botpose", "(%.2f, %.2f, %.2f) in  ypr %.1f / %.1f / %.1f",
                            p.x, p.y, p.z,
                            botpose.getOrientation().getYaw(AngleUnit.DEGREES),
                            botpose.getOrientation().getPitch(AngleUnit.DEGREES),
                            botpose.getOrientation().getRoll(AngleUnit.DEGREES));
                    if (SHOW_MT2) {
                        Pose3D mt2 = result.getBotpose_MT2();
                        if (mt2 == null || mt2.getPosition() == null) {
                            out.addLine("MT2: 无");
                        } else {
                            Position q = mt2.getPosition().toUnit(DistanceUnit.INCH);
                            out.addData("MT2 botpose", "(%.2f, %.2f, %.2f) in  yaw %.1f",
                                    q.x, q.y, q.z, mt2.getOrientation().getYaw(AngleUnit.DEGREES));
                        }
                    }

                    int cell = -1;
                    boolean mixedCells = false;
                    if (tags != null) {
                        for (LLResultTypes.FiducialResult tag : tags) {
                            int c = HiveMath.cellOf(tag.getFiducialId());
                            if (cell >= 0 && c != cell) mixedCells = true;
                            cell = c;
                        }
                    }
                    double cellTilt = HiveMath.cellMapTiltDeg(cell, LimelightConfig.MAP_CELL_UP_TILT_DEG);
                    out.addData("CELL", "%d  地图倾角 %.0f°%s", cell, cellTilt,
                            mixedCells ? "  ⚠ 同一帧有多个 CELL，结果不可信" : "");
                    double[] level = HiveMath.toLevelMap(p.x, p.y, p.z,
                            botpose.getOrientation().getYaw(AngleUnit.RADIANS),
                            botpose.getOrientation().getPitch(AngleUnit.RADIANS),
                            botpose.getOrientation().getRoll(AngleUnit.RADIANS),
                            Math.toRadians(cellTilt), LimelightConfig.HIVE_PIVOT_HEIGHT_IN);
                    HiveMath.Solve solve = HiveMath.solveFlat(level[0], level[1], level[2],
                            level[3], level[4], level[5],
                            LimelightConfig.HIVE_PIVOT_HEIGHT_IN,
                            LimelightConfig.MAX_SOLVE_TILT_DEG,
                            LimelightConfig.LEVEL_TOLERANCE_DEG);
                    out.addData("HIVE 解算", "%s  候选 φ %.1f° / %.1f°  水平误差 %.1f° / %.1f°",
                            solve.status,
                            solve.candidatePhiDeg[0], solve.candidatePhiDeg[1],
                            solve.candidateLevelErrorDeg[0], solve.candidateLevelErrorDeg[1]);
                    if (solve.ok) {
                        double tilt = solve.relativeTiltDeg;
                        out.addData("HIVE", "倾角 %.1f°  水平误差 %.1f°  可用解 %d",
                                tilt, solve.levelErrorDeg, solve.usableCandidates);
                        double[] pedro = HiveMath.ftcToPedro(solve.x, solve.y, solve.heading,
                                LimelightConfig.FTC_TO_PEDRO_ROTATION_DEG, FieldConstants.FIELD_SIZE / 2.0);
                        out.addData("云台底座(FTC)", "(%.2f, %.2f, %.1f°)",
                                solve.x, solve.y, Math.toDegrees(solve.heading));
                        out.addData("云台底座(Pedro)", "(%.2f, %.2f, %.1f°)",
                                pedro[0], pedro[1], Math.toDegrees(pedro[2]));
                        double[] robot = HiveMath.turretBaseToRobot(pedro[0], pedro[1], pedro[2],
                                Math.toRadians(turretDeg),
                                // 离线测试时不知道底盘偏移，按 0 处理，只验证云台角度效果
                                0.0, 0.0);
                        out.addData("换算后底盘(Pedro)", "(%.2f, %.2f, %.1f°)",
                                robot[0], robot[1], Math.toDegrees(robot[2]));
                        out.addData("提示", "转云台时 '换算后底盘' 应基本不变；按 B 记录参考后看下面的诊断");

                        if (requestReference) {
                            reference = new double[]{solve.x, solve.y, solve.heading, turretDeg};
                            requestReference = false;
                        }
                        if (reference != null) {
                            double dPos = Math.hypot(solve.x - reference[0], solve.y - reference[1]);
                            double dYaw = Math.toDegrees(HiveMath.normalizeSigned(solve.heading - reference[2]));
                            double dTurret = turretDeg - reference[3];
                            out.addData("诊断 底座位移", "%.2f in（应 < 1；大说明 LL Forward/Right 没量到云台转轴）", dPos);
                            out.addData("诊断 yaw 变化", "botpose %.1f°  云台 %.1f°（应相等）", dYaw, dTurret);
                            String verdict;
                            if (Math.abs(dTurret) < 10) verdict = "把云台转 30° 以上再看";
                            else if (Math.abs(dYaw - dTurret) < 3) verdict = "云台角方向正确";
                            else if (Math.abs(dYaw + dTurret) < 3) verdict = "云台角方向反了：AutoAimConfig.ENCODER_REVERSED 取反";
                            else verdict = String.format(Locale.US, "比例不对：实际/编码器 = %.3f，检查 ENCODER_TO_TURRET", dYaw / dTurret);
                            out.addData("诊断 结论", verdict);
                        }
                    }
                }
                out.update();
            }
        } finally {
            ll.stop();
        }
    }

    /** 与 AutoAimSubsystem.getTurretAngle() 同一公式，单位度 */
    private static double turretEncoderDeg(DcMotorEx encoder) {
        double motorSign = encoder.getDirection() == DcMotor.Direction.REVERSE ? -1.0 : 1.0;
        double sign = (AutoAimConfig.ENCODER_REVERSED ? -1.0 : 1.0) * motorSign;
        return sign * encoder.getCurrentPosition() / AutoAimConfig.ticksPerTurretRev() * 360.0
                + AutoAimConfig.ZERO_OFFSET_DEG;
    }
}
