package org.firstinspires.ftc.teamcode.Autos;

import static org.firstinspires.ftc.teamcode.WattageLib.pedroHelpers.PedroFollow.follow;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.WattageLib.lib.ALLIANCE_COLOR;

public class L_ThreeTip extends AutoOpModeBase {

    public L_ThreeTip() {
        super.assetPath = "pathfiles/LThreeTip.pp.json";
        super.SetRobotToThisColor = ALLIANCE_COLOR.ALLIANCE_RED;
    }

    @Override
    public Command autoRoutine() {
        return new SequentialCommandGroup(
                // Move to first shooting position
                follow(robot.follower, pp.path("start")),
                // Shoot preload
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(2800)
                ),
                autoShootReverseBlip().withTimeout(1200),
                // Lower ramp and collect first flower
                rampDown(),
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        follow(robot.follower, pp.path("collectFlowerOne")).withTimeout(2200)
                ),
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        forwardBump(true).withTimeout(1300)
                ),
                // Raise ramp and stop intake before passing under hive
                rampUp(),
                robot.intake.stopCmd(),
                // Transition to shooting spot under hive
                follow(robot.follower, pp.path("underHive")),
                // Shoot first flower load
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(3300)
                ),
                autoShootReverseBlip().withTimeout(1200),
                robot.intake.stopCmd(),
                // Cross under the hive to the garden side
                follow(robot.follower, pp.path("traverseHive")),
                follow(robot.follower, pp.path("goToGarden")),
                // Collect from the garden
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        follow(robot.follower, pp.path("collectGarden")).withTimeout(3500)
                ),
                robot.intake.stopCmd(),
                // Move into position to shoot and line up for second flower
                follow(robot.follower, pp.path("setFlowerShoot")),
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(2800)
                ),
                autoShootReverseBlip().withTimeout(1200),
                robot.intake.stopCmd(),
                // Lower ramp and collect second flower
                rampDown(),
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        follow(robot.follower, pp.path("collectFlowerTwo")).withTimeout(2200)
                ),
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        forwardBump(true).withTimeout(1300)
                ),
                // Move to shooting spot, shoot, and park
                follow(robot.follower, pp.path("positionShoot")),
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(2800)
                ),
                autoShootReverseBlip().withTimeout(1200),
                follow(robot.follower, pp.path("park"))
        );
    }
}
