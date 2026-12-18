package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.opmodes.auto.AutoConstants.*;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "2tip", group = "main")
public class TwoTip extends TipAutoBase {
    @Override
    public Pose getStartPose() {
        return TWO_START.pose();
    }

    @Override
    public Command runAutoCommand() {
        Pose prepMid = TWO_PREP_MID.pose();
        Pose flowerMid = TWO_FLOWER_MID.pose();
        Pose shootTop = TWO_SHOOT_TOP_AFTER_MID.pose();

        return sequential(
                preloadAndCollectTop(TWO_FLOWER_TOP.pose()),
                follow(curve(SHOOT_TOP_AFTER_FLOWER.pose(), TWO_CTRL_TOP_TO_PREP_MID.pose(), prepMid)),
                collectMidAndShoot(prepMid, flowerMid, curve(flowerMid, TWO_CTRL_MID_TO_TOP.pose(), shootTop)),
                follow(curve(shootTop, TWO_CTRL_TOP_TO_PARK.pose(), TWO_PARK_SIDE.pose())),
                stopAll()
        );
    }
}
