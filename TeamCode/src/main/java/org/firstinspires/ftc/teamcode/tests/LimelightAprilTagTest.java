package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystem.vision.LimelightConfig;

@TeleOp(name = "Limelight AprilTag Test", group = "test")
public class LimelightAprilTagTest extends OpMode {
    private Limelight3A limelight;
    private int pipeline;
    private long switchedAtMs;

    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(100);
        limelight = hardwareMap.tryGet(Limelight3A.class, LimelightConfig.LIMELIGHT_NAME);
        if (limelight == null) return;

        limelight.setPollRateHz(LimelightConfig.POLL_RATE_HZ);
        selectPipeline(LimelightConfig.RED_PIPELINE);
        limelight.start();
    }

    private void selectPipeline(int index) {
        pipeline = index;
        limelight.pipelineSwitch(index);
        switchedAtMs = System.currentTimeMillis();
    }

    @Override
    public void init_loop() {
        loop();
    }

    @Override
    public void loop() {
        if (limelight == null) {
            telemetry.addData("Missing hardware", LimelightConfig.LIMELIGHT_NAME);
            return;
        }

        if (gamepad1.xWasPressed()) selectPipeline(LimelightConfig.BLUE_PIPELINE);
        if (gamepad1.bWasPressed()) selectPipeline(LimelightConfig.RED_PIPELINE);

        telemetry.addLine("X = Blue | B = Red");
        telemetry.addData("Requested pipeline", pipeline);
        LLResult result = limelight.getLatestResult();
        if (!limelight.isConnected()) {
            telemetry.addData("Limelight", "Disconnected");
        } else if (result == null || result.getControlHubTimeStamp() < switchedAtMs) {
            telemetry.addData("Limelight", "Waiting for frame");
        } else {
            telemetry.addData("Active pipeline", result.getPipelineIndex());
            long ageMs = result.getStaleness();
            if (result.getPipelineIndex() != pipeline) {
                telemetry.addData("Limelight", "Waiting for pipeline switch");
            } else if (ageMs < 0 || ageMs > LimelightConfig.MAX_RESULT_AGE_MS) {
                telemetry.addData("Limelight", "Stale frame (%d ms)", ageMs);
            } else {
                StringBuilder ids = new StringBuilder();
                for (FiducialResult tag : result.getFiducialResults()) {
                    if (ids.length() > 0) ids.append(", ");
                    ids.append(tag.getFiducialId());
                }
                telemetry.addData("AprilTag IDs", ids.length() == 0 ? "None" : ids.toString());
            }
        }
    }

    @Override
    public void stop() {
        if (limelight != null) limelight.stop();
    }
}
