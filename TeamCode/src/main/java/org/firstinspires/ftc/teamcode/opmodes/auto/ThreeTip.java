package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.opmodes.auto.AutoConstants.*;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "3tip", group = "main")
public class ThreeTip extends TipAutoBase {
    @Override
    public Pose getStartPose() {
        return THREE_START.pose();
    }

    @Override
    public Command runAutoCommand() {
        Pose shootTop = SHOOT_TOP_AFTER_FLOWER.pose();
        Pose partner = THREE_PARTNER.pose();
        Pose shootBot = THREE_SHOOT_BOT.pose();
        Pose prepMid = THREE_PREP_MID.pose();
        Pose flowerMid = THREE_FLOWER_MID.pose();
        Pose shootBotAfterMid = THREE_SHOOT_BOT_AFTER_MID.pose();
        Pose prePark = THREE_PRE_PARK.pose();
        Path topToPartner = Paths.curve(shootTop, THREE_CTRL_TOP_TO_PARTNER_1.pose(),
                THREE_CTRL_TOP_TO_PARTNER_2.pose(), partner).linear(shootTop, partner);

        return sequential(
                preloadAndCollectTop(THREE_FLOWER_TOP.pose()),

                // partner 只吸球，保持翻花机构收起。
                intake(),
                follow(topToPartner),
                waitMs(PARTNER_MS),
                driveTo(partner, shootBot),
                settleAndShoot(),

                follow(curve(shootBot, THREE_CTRL_BOT_TO_PREP_MID.pose(), prepMid)),
                collectMidAndShoot(prepMid, flowerMid, line(flowerMid, shootBotAfterMid)),
                driveTo(shootBotAfterMid, prePark),
                driveTo(prePark, THREE_PARK.pose()),
                stopAll()
        );
    }
}
