package org.firstinspires.ftc.teamcode.Autos;

import static org.firstinspires.ftc.teamcode.WattageLib.pedroHelpers.PedroFollow.follow;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.Commands.CommandFactory;
import org.firstinspires.ftc.teamcode.Subsystems.Hood;
import org.firstinspires.ftc.teamcode.Subsystems.turret.TurretPivot;
import org.firstinspires.ftc.teamcode.WattageLib.lib.ALLIANCE_COLOR;

//@Autonomous(name = "ZDiagnostics", group = "Autos")
public class TwoTipThatWillSuckedAtMaking extends AutoOpModeBase {

    // ---- Compile-time configurable delays & durations (ms) ----
    private static final long STEP_DELAY_MS = 500;

    private static final long RESERVOIR_RUN_MS = 4000;
    private static final long INTAKE_RUN_MS = 4000;
    private static final long RAMP_WAIT_MS = 3000;

    public TwoTipThatWillSuckedAtMaking() {
        super.assetPath = "pathfiles/TwoTipThatWillSuckedAtMaking.pp.json";
        super.SetRobotToThisColor = ALLIANCE_COLOR.ALLIANCE_RED;
    }

    @Override
    public Command autoRoutine() {
        return new SequentialCommandGroup(




                //goto easier shot
                follow(robot.follower, pp.path("shootStart")),
                //fire or whatever.
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(4000)
                ),
                rampDown(),
                //goto next positons
                //line up with the garden
                follow(robot.follower, pp.path("goToFlower")),
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        follow(robot.follower, pp.path("getFlowerOne")).withTimeout(3500)
                ),
                new ParallelCommandGroup(
                        rampUp(),
                        //head to the other side
                        follow(robot.follower, pp.path("shootTraverse"))
                ),
                robot.intake.stopCmd(),
                //shoot
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(4500)
                ),
                robot.intake.stopCmd(),
                //collect flower pollen
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        rampDown(),
                        follow(robot.follower, pp.path("getFlowerTwo")).withTimeout(3500)
                ),
                //stop intake
                rampDown(),
                //go to parking spot
                follow(robot.follower, pp.path("shootPark")),
                robot.intake.stopCmd(),
                //shoot and end
                new ParallelCommandGroup(
                        robot.intake.runCmd(),
                        autoShoot().withTimeout(4500)
                ),
                robot.intake.stopCmd()
        );
    }


}
