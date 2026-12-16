package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.opmodes.auto.AutoConstants.*;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.AutoCommandBase;

@Autonomous(name = "TopPreloadPark", group = "main")
@Configurable
public class TopPreloadPark extends AutoCommandBase {

    public static double SPIN_UP_MS = 1000;
    public static double PRELOAD_GATE_MS = 1000;

    @Override
    public Pose getStartPose() {
        return START_TOP.pose();
    }

    @Override
    public Command runAutoCommand() {
        return sequential(
                startAuto(),
                waitMs(SPIN_UP_MS),
                shoot(PRELOAD_GATE_MS),

                follow(shoottoppreloadToPark()),
                intake(),
                stopAll()
        );
    }

    public Path shoottoppreloadToPark() {
        Pose a = START_TOP.pose(), b = PARK_TOP_PRELOAD.pose();
        return Paths.curve(a, CTRL_START_TOP_TO_PARK.pose(), b).linear(a, b);
    }
}
