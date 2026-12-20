package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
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
    @Override
    public Pose getStartPose() {
        return START.pose();
    }

    protected Command preloadAndLoad(Pose load) {
        Path startToLoad = line(getStartPose(), load)
                .with(Constants.foresightConfig.maxPathSpeed.at(START_TO_LOAD_SPEED_SCALE));
        return sequential(
                startAuto(),
                waitMs(SPIN_UP_MS),
                shoot(PRELOAD_GATE_MS),
                intake(),
                followWithTimeout(startToLoad, START_TO_LOAD_TIMEOUT_MS),
                waitMs(LOAD_BOT_MS)
        );
    }

    protected Command preloadAndCollectTop(Pose loadToTopControl1) {
        Pose load = LOAD.pose();
        Pose shootTop = SHOOT_TOP.pose();
        Pose flowerTop = FLOWER_TOP.pose();
        Path loadToTop = Paths.curve(load, loadToTopControl1, CTRL_LOAD_TO_TOP_2.pose(), shootTop)
                .linear(load, shootTop);
        Path toFlowerTop = curve(shootTop, CTRL_TOP_TO_FLOWER.pose(), flowerTop);
        Path fromFlowerTop = curve(flowerTop, CTRL_FLOWER_TO_TOP.pose(), SHOOT_TOP_AFTER_FLOWER.pose());

        return sequential(
                preloadAndLoad(load),
                parallel(
                        follow(loadToTop),
                        sequential(
                                waitUntil(() -> follower.completion() >= LOAD_TO_TOP_FLOWER_DOWN_PROGRESS
                                        || follower.atParametricEnd()),
                                flowerDown()
                        )
                ),
                stopTransfer(),
                settleAndShoot(),
                intake(),
                waitMs(600),
                followWithTimeout(toFlowerTop, SHOOT_TOP_TO_FLOWER_TOP_TIMEOUT_MS),
                waitMs(FLOWER_TOP_WAIT_MS),
                follow(fromFlowerTop),
                flowerUp(),
                settleAndShoot()
        );
    }

    protected Command followWithTimeout(Path route, double timeoutMs) {
        // Pedro 的 timeoutConstraint 只在终点保持阶段计时，raceWith 从出发开始计时。
        Path path = route.with(Constants.foresightConfig.timeoutConstraint.at(timeoutMs));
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

    protected Command collectMidAndShoot(Pose from, Pose controlToMid, Command returnToShoot) {
        Pose prepMid = PREP_MID.pose();
        Path toFlowerMid = line(prepMid, FLOWER_MID.pose());
        return sequential(
                follow(curve(from, controlToMid, prepMid)),
                intake(),
                flowerDown(),
                waitMs(FLOWER_DOWN_MS),
                followWithTimeout(toFlowerMid, PREP_MID_TO_FLOWER_MID_TIMEOUT_MS),
                waitMs(FLOWER_MID_MS),
                returnToShoot,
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
