package org.firstinspires.ftc.teamcode.Autos;

import static org.firstinspires.ftc.teamcode.WattageLib.pedroHelpers.PedroFollow.follow;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.WattageLib.lib.ALLIANCE_COLOR;

//@Autonomous(name = "ZDiagnostics", group = "Autos")
public class RAssistedThreeTip extends AutoOpModeBase {

    // ---- Compile-time configurable delays & durations (ms) ----

    public RAssistedThreeTip() {
        super.assetPath = "pathfiles/RAssistedThreeTip.pp.json";
        super.SetRobotToThisColor = ALLIANCE_COLOR.ALLIANCE_RED;
    }

    @Override
    public Command autoRoutine() {
        return new SequentialCommandGroup(
                //start path
                follow(robot.follower, pp.path("startStart")),
                //shoot
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(2300)
                ),
                autoShootReverseBlip().withTimeout(1200),
                //stop intake
                robot.intake.stopCmd(),
                //lower ramp
                rampDown(),
                new ParallelCommandGroup(
                        //start intake
                        robot.intake.runCmd(),
                        //collect flower
                        follow(robot.follower, pp.path("collectFlower")).withTimeout(1700)
                ),
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        forwardBump(true).withTimeout(1300)
                ),
                //stop intake
                new WaitCommand(10000),
                robot.intake.stopCmd(),
                //go to shoot position
                follow(robot.follower, pp.path("shoot")),
                //ramp up
                rampUp(),
                //shoot
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(2150)
                ),
                autoShootReverseBlip().withTimeout(1200),
                //stop intake
                robot.intake.stopCmd(),
                new ParallelCommandGroup(
                        //start intake
                        robot.intake.runCmd(),
                        //go into garden
                        follow(robot.follower, pp.path("collectGarden"))
                ),

                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(2300)
                ),
                //stop intake
                robot.intake.stopCmd(),
                //park
                follow(robot.follower, pp.path("park"))

        );
    }


}
