package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.AutoCommandBase;

@Autonomous(name = "Leave To Park", group = "main")
public class LeaveToPark extends AutoCommandBase {
    private static final PoseFactory POSE = PoseFactory.degrees();
    private static final Pose START = POSE.of(9.292, 134.8819, -90);
    private static final Pose PARK = POSE.of(9.4108, 123.5173, -90);

    @Override
    public Pose getStartPose() {
        return START;
    }

    @Override
    public Command runAutoCommand() {
        return driveTo(START, PARK);
    }

    @Override
    public void onAutoStopped() {
        if (follower != null) follower.stop();
    }
}
