package org.firstinspires.ftc.teamcode.Autos;

import static org.firstinspires.ftc.teamcode.WattageLib.pedroHelpers.PedroFollow.follow;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.WattageLib.lib.ALLIANCE_COLOR;

public class R_TwoTip extends AutoOpModeBase {

    public R_TwoTip() {
        super.assetPath = "pathfiles/R_TwoTip.pp.json";
        super.SetRobotToThisColor = ALLIANCE_COLOR.ALLIANCE_RED;
    }

    @Override
    public Command autoRoutine() {
        return new SequentialCommandGroup(
                // Drive to initial shooting position
                follow(robot.follower, pp.path("shootStart")),
                // Spin intake and shoot preload
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(2800)

                ),
                autoShootReverseBlip().withTimeout(1200),
                // Lower ramp and drive to first flower
                rampDown(),
                follow(robot.follower, pp.path("goToFlower")),
                // Collect first flower
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        follow(robot.follower, pp.path("getFlowerOne")).withTimeout(2500)
                ),
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        forwardBump(true).withTimeout(1000)
                ),
                // Raise ramp and traverse to scoring side
                new ParallelCommandGroup(
                        follow(robot.follower, pp.path("shootTraverse"))
                ),
                rampUp(),
                robot.intake.stopCmd(),
                // Shoot collected balls
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(2800)

                ),
                autoShootReverseBlip().withTimeout(1200),
                robot.intake.stopCmd(),
                // Lower ramp and collect second flower
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        rampDown(),
                        follow(robot.follower, pp.path("getFlowerTwo")).withTimeout(2500)
                ),
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        forwardBump(true).withTimeout(1000)
                ),
                robot.intake.stopCmd(),
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(2800)

                ),
                autoShootReverseBlip().withTimeout(1200),
                // Drive to final shoot/park position
                new ParallelCommandGroup(
                    follow(robot.follower, pp.path("shootPark")),
                    rampUp(),
                    robot.intake.stopCmd()
                ),
                // Final shot and stop intake
                robot.intake.stopCmd()
        );
    }
}
