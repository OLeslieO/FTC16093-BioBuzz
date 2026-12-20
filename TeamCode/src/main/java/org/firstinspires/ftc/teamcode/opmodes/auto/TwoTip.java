package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.opmodes.auto.AutoConstants.*;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "2tip", group = "main")
public class TwoTip extends TipAutoBase {
    @Override
    public Command runAutoCommand() {
        Pose prepMid = PREP_MID.pose();
        Pose afterMid = SHOOT_TOP_AFTER_MID.pose();
        Command returnToTop = sequential(
                driveTo(FLOWER_MID.pose(), prepMid),
                follow(curve(prepMid, CTRL_MID_TO_TOP.pose(), afterMid))
        );

        return sequential(
                preloadAndCollectTop(CTRL_LOAD_TO_TOP_1.pose()),
                collectMidAndShoot(SHOOT_TOP_AFTER_FLOWER.pose(), CTRL_TOP_TO_PREP_MID.pose(), returnToTop),
                follow(curve(afterMid, TWO_CTRL_TOP_TO_PARK.pose(), TWO_PARK_SIDE.pose())),
                stopAll()
        );
    }
}
