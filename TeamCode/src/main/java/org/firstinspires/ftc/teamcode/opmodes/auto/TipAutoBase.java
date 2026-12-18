package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static org.firstinspires.ftc.teamcode.opmodes.auto.AutoConstants.*;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.opmodes.AutoCommandBase;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public abstract class TipAutoBase extends AutoCommandBase {
    protected Command preloadAndCollectTop(Pose flowerTop) {
        Pose load = LOAD.pose();
        Pose shootTop = SHOOT_TOP.pose();
        Path loadToTop = Paths.curve(load, CTRL_LOAD_TO_TOP_1.pose(), CTRL_LOAD_TO_TOP_2.pose(), shootTop)
                .linear(load, shootTop);

        return sequential(
                startAuto(),
                waitMs(SPIN_UP_MS),
                shoot(PRELOAD_GATE_MS),

                intake(),
                driveTo(getStartPose(), load),
                waitMs(LOAD_BOT_MS),
                follow(loadToTop),
                settleAndShoot(),

                intake(),
                flowerDown(),
                waitMs(500),
                driveToFlowerTop(shootTop, flowerTop, SHOOT_TOP_TO_FLOWER_TOP_TIMEOUT_MS),
                driveTo(flowerTop, SHOOT_TOP_AFTER_FLOWER.pose()),
                flowerUp(),
                settleAndShoot()
        );
    }

    private Command driveToFlowerTop(Pose shootTop, Pose flowerTop, double timeoutMs) {
        // Pedro 的 timeoutConstraint 只在终点保持阶段计时，raceWith 从出发开始计时。
        Path path = line(shootTop, flowerTop)
                .with(Constants.foresightConfig.timeoutConstraint.at(timeoutMs));
        return PedroCommands.follow(follower, path)
                .setEnd(reason -> {
                    if (reason == EndCondition.INTERRUPTED) {
                        follower.stop();
                    }
                })
                .raceWith(waitMs(timeoutMs));
    }

    @Override
    public void onAutoStopped() {
        // 中途停止 OpMode 时也要释放路径上的临时约束。
        if (follower != null) {
            follower.stop();
        }
    }

    protected Command collectMidAndShoot(Pose prepMid, Pose flowerMid, Path returnPath) {
        return sequential(
                intake(),
                flowerDown(),
                waitMs(FLOWER_DOWN_MS),
                driveTo(prepMid, flowerMid),
                waitMs(FLOWER_MID_MS),
                follow(returnPath),
                flowerUp(),
                settleAndShoot()
        );
    }

    protected Command settleAndShoot() {
        return sequential(stopTransfer(), waitMs(SETTLE_MS), shoot(SHOOT_GATE_MS));
    }

    protected static Path curve(Pose from, Pose control, Pose to) {
        return Paths.curve(from, control, to).linear(from, to);
    }
}
