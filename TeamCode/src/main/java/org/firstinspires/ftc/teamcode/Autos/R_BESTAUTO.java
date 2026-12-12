package org.firstinspires.ftc.teamcode.Autos;

import static org.firstinspires.ftc.teamcode.WattageLib.pedroHelpers.PedroFollow.follow;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.WattageLib.lib.ALLIANCE_COLOR;

//@Autonomous(name = "ZDiagnostics", group = "Autos")
public class R_BESTAUTO extends AutoOpModeBase {


    public R_BESTAUTO() {
        super.assetPath = "pathfiles/R_BESTAUTO.pp.json";
        super.SetRobotToThisColor = ALLIANCE_COLOR.ALLIANCE_RED;
    }

    @Override
    public Command autoRoutine() {
        return new SequentialCommandGroup(
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(4000)
                ),
                //go to shooting spot
                new ParallelCommandGroup(
                        //start intake
                        robot.intake.runCmd(),
                        //go into garden
                        follow(robot.follower, pp.path("shootPauseGardenShoot")).withTimeout(4500)
                ),
                shaker().withTimeout(1000),
                robot.intake.stopCmd(),
                new WaitCommand(10000),
                new ParallelCommandGroup(
                        autoShoot().withTimeout(3000)
                ),

                //stop intake   `
                robot.intake.stopCmd(),
                //get flower
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        rampDown(),
                        follow(robot.follower, pp.path("collect flower")).withTimeout(2800)
                ),
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        forwardBump(true).withTimeout(1000)
                ),
                follow(robot.follower, pp.path("shoot")),
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(3000)
                ),
                new ParallelCommandGroup(
                        robot.intake.stopCmd(),
                        rampUp(),
                        follow(robot.follower, pp.path("park"))
                )
                //end

        );
    }


}
