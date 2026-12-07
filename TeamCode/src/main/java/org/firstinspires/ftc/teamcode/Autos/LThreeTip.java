package org.firstinspires.ftc.teamcode.Autos;

import static org.firstinspires.ftc.teamcode.WattageLib.pedroHelpers.PedroFollow.follow;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.WattageLib.lib.ALLIANCE_COLOR;

//@Autonomous(name = "ZDiagnostics", group = "Autos")
public class LThreeTip extends AutoOpModeBase {

    // ---- Compile-time configurable delays & durations (ms) ----
    private static final long STEP_DELAY_MS = 500;

    private static final long RESERVOIR_RUN_MS = 4000;
    private static final long INTAKE_RUN_MS = 4000;
    private static final long RAMP_WAIT_MS = 3000;

    public LThreeTip() {
        super.assetPath = "pathfiles/LThreeTip.pp.json";
        super.SetRobotToThisColor = ALLIANCE_COLOR.ALLIANCE_RED;
    }

    @Override
    public Command autoRoutine() {
        return new SequentialCommandGroup(




                //get to easier flower collection
                follow(robot.follower, pp.path("start")),
                //shoot
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(4000)
                ),
                //lower flower collecting ramp
                rampDown(),
                new ParallelCommandGroup(
                        //run intake
                        robot.intake.runCmd(),
                        //collect first flower
                        follow(robot.follower, pp.path("collectFlowerOne")).withTimeout(3500)
                ),
                //bring ramp back
                rampUp(),
                //stop intake
                robot.intake.stopCmd(),
                //go to hive to go under it
                follow(robot.follower, pp.path("underHive")),
                //shoot
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(4500)
                ),
                //stop intake
                robot.intake.stopCmd(),
                //go under the hive
                follow(robot.follower, pp.path("traverseHive")),
                //go to garden
                follow(robot.follower, pp.path("goToGarden")),
                //collect garden
                new ParallelCommandGroup(
                        //run intake
                        robot.intake.runCmd(),
                        //swoop in
                        follow(robot.follower, pp.path("collectGarden")).withTimeout(3500)
                ),
                //stop intake
                robot.intake.stopCmd(),
                //get in position to get the second flower
                follow(robot.follower, pp.path("setFlowerShoot")),
                //shoot
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(4000)
                ),
                //stop intake
                robot.intake.stopCmd(),
                //lower ramp
                rampDown(),
                //collect second flower
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        follow(robot.follower, pp.path("collectFlowerTwo")).withTimeout(3500)
                ),
                //position to shoot
                follow(robot.follower, pp.path("positionShoot")),
                //shoot
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(4000)
                ),
                //park
                follow(robot.follower, pp.path("park"))
        );
    }


}
