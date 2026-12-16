package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.opmodes.auto.AutoConstants.*;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.AutoCommandBase;
//最后吸角落预置
@Autonomous(name = "Full2Tip", group = "main")
@Configurable
public class Full2Tip extends AutoCommandBase {

    public static double SPIN_UP_MS = 800;
    public static double PRELOAD_GATE_MS = 1500;
    public static double FLOWER_DOWN_MS = 400;
    public static double FLOWER_MID_MS = 500;
    public static double FLOWER_TOP_MS = 500;
    public static double LOAD_BOT_MS = 700;
    public static double PREPBOT_TO_LOADBOT_TIMEOUT_MS = 2500;
    public static double SETTLE_MS = 300;
    public static double SHOOT_TOP_GATE_MS = 1500;
    public static double SHOOT_TOP_2_GATE_MS = 1300;

    @Override
    public Pose getStartPose() {
        return START_BOT_VER.pose();
    }

    @Override
    public Command runAutoCommand() {
        return sequential(
                startAuto(),
                waitMs(SPIN_UP_MS),
                shoot(PRELOAD_GATE_MS),

                intake(),

                follow(startToPrepmid()),
                flowerDown(),
                waitMs(FLOWER_DOWN_MS),
                follow(prepmidToFlowermid()),
                follow(flowermidToFlowermidshake()),
                follow(flowermidshakeToFlowermid()),
                follow(flowermidToFlowermidshake()),
                follow(flowermidshakeToFlowermid()),
                follow(flowermidToFlowermidshake()),
                follow(flowermidshakeToFlowermid()),
                waitMs(FLOWER_MID_MS),
                follow(flowermidToPrepmid()),
                flowerUp(),
                follow(prepmidToShoottop()),
                stopTransfer(),
                waitMs(SETTLE_MS),
                shoot(SHOOT_TOP_GATE_MS),

                intake(),

                flowerDown(),
                waitMs(FLOWER_DOWN_MS),
                follow(preptopToFlowertop()),
                follow(preptopToFlowertopshake()),
                follow(FlowertopshakeToFlowertop()),
                follow(preptopToFlowertopshake()),
                follow(FlowertopshakeToFlowertop()),
                follow(preptopToFlowertopshake()),
                follow(FlowertopshakeToFlowertop()),



                waitMs(FLOWER_TOP_MS),
                follow(FlowertopToShoottop()),
                shoot(1000),
                flowerUp(),
                intake(),

                follow(shoottopToPrepbot()),

                follow(prepbotToLoadbot()).raceWith(waitMs(PREPBOT_TO_LOADBOT_TIMEOUT_MS)),
                waitMs(LOAD_BOT_MS),
                follow(loadbotToShoottop()),
                stopTransfer(),
                waitMs(SETTLE_MS),
                shoot(SHOOT_TOP_2_GATE_MS),

                follow(shoottopToPark()),
                stopAll()
        );
    }


    public Path startToPrepmid() {
        Pose a = START_BOT_VER.pose(), b = PREP_MID.pose();
        return Paths.line(a, b).linear(a, b);
    }

    public Path prepmidToFlowermid() {
        Pose a = PREP_MID.pose(), b = FLOWER_MID.pose();
        return Paths.line(a, b).linear(a, b);
    }
    public Path flowermidToFlowermidshake() {
        Pose a = FLOWER_MID.pose(), b = FLOWER_MID_SHAKE.pose();
        return Paths.line(a, b).linear(a, b);
    }
    public Path flowermidshakeToFlowermid() {
        Pose a = FLOWER_MID_SHAKE.pose(), b = FLOWER_MID.pose();
        return Paths.line(a, b).linear(a, b);
    }

    public Path flowermidToPrepmid() {
        Pose a = FLOWER_MID.pose(), b = PREP_MID_2.pose();
        return Paths.line(a, b).linear(a, b);
    }

    public Path prepmidToShoottop() {
        Pose a = PREP_MID_2.pose(), b = SHOOT_TOP.pose();
        return Paths.curve(a, CTRL_PREP_MID_TO_SHOOT_TOP.pose(), b).linear(a, b);
    }

    public Path preptopToFlowertop() {
        Pose a = SHOOT_TOP.pose(), b = FLOWER_TOP.pose();
        return Paths.line(a, b).linear(a, b);
    }
    public Path preptopToFlowertopshake() {
        Pose a = FLOWER_TOP.pose(), b = FLOWER_TOP_SHAKE.pose();
        return Paths.line(a, b).linear(a, b);
    }
    public Path FlowertopshakeToFlowertop() {
        Pose a = FLOWER_TOP_SHAKE.pose(), b = FLOWER_TOP.pose();
        return Paths.line(a, b).linear(a, b);
    }
    public Path FlowertopToShoottop() {
        Pose a = FLOWER_TOP.pose(), b = SHOOT_TOP.pose();
        return Paths.line(a, b).linear(a, b);
    }



    public Path shoottopToPrepbot() {
    Pose a = SHOOT_TOP.pose(), b = PREP_BOT.pose();
        // 前 15% 保持 90°，之后从 90° 转到 -90°
    Pose hold = SHOOT_TOP.pose(75), turnEnd = PREP_BOT.pose(-90);
        return Paths.curve(a, CTRL_FLOWERTOP_PREPBOT_1.pose(), CTRL_FLOWERTOP_PREPBOT_2.pose(), b)
                .heading(Interpolator.piecewise()
                        .until(FLOWERTOP_PREPBOT_HOLD_T, Interpolator.linear(hold, hold))
                        .until(1, Interpolator.linear(hold, turnEnd)));
    }

    public Path prepbotToLoadbot() {
        Pose a = PREP_BOT.pose(), b = LOAD_BOT.pose();
        return Paths.line(a, b).tangent();
    }

    public Path loadbotToShoottop() {
        Pose a = LOAD_BOT.pose(), b = SHOOT_TOP_2.pose();
        return Paths.curve(a,CTRL_LOAD_SHOOT.pose(),CTRL_FLOWERTOP_PREPBOT_1.pose(), b).linear(a, b);
    }

    public Path shoottopToPark() {
        Pose a = SHOOT_TOP_2.pose(), b = PARK.pose();
        return Paths.line(a, b).linear(a, b);
    }
}
