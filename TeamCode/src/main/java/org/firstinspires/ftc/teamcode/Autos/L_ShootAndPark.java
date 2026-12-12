package org.firstinspires.ftc.teamcode.Autos;

import static org.firstinspires.ftc.teamcode.WattageLib.pedroHelpers.PedroFollow.follow;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.WattageLib.lib.ALLIANCE_COLOR;

//@Autonomous(name = "ZDiagnostics", group = "Autos")
public class L_ShootAndPark extends AutoOpModeBase {


    public L_ShootAndPark() {
        super.assetPath = "pathfiles/L_ShootAndPark.pp.json";
        super.SetRobotToThisColor = ALLIANCE_COLOR.ALLIANCE_RED;
    }

    @Override
    public Command autoRoutine() {
        return new SequentialCommandGroup(
                //go to shooting spot
                follow(robot.follower, pp.path("SHOOT")),
                //shoot preload
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(4000)
                ),
                //stop intake
                robot.intake.stopCmd(),
                //get flower
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        rampDown(),
                        follow(robot.follower, pp.path("collectFlowerThenShootRightAfter")).withTimeout(3500)
                ),
                //shoot flower pollen
                autoShoot().withTimeout(4000),
                //park
                new ParallelCommandGroup(
                        robot.intake.stopCmd(),
                        rampUp(),
                        follow(robot.follower, pp.path("park"))
                )
                //end

        );
    }


}
