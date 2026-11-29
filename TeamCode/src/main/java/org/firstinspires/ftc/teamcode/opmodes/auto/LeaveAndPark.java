package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.AutoCommandBase;

@Autonomous(name = "Leave and Park", group = "main")
public class LeaveAndPark extends AutoCommandBase {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(9.292, 134.8819, -90);
    private final Pose leavepark = poseFactory.of(9.4108, 123.5173, -90);

    @Override
    public Pose getStartPose() {
        return start;
    }

    @Override
    public Command runAutoCommand() {
        return sequential(
                follow(leavepark()),
                stopAll()
        );
    }

    public Path leavepark() {
        return Paths.line(start, leavepark).linear(start, leavepark);
    }
}
