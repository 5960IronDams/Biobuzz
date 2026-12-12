package org.firstinspires.ftc.teamcode.WattageLib.pedroHelpers;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.FunctionalCommand;
import com.seattlesolvers.solverslib.command.Subsystem;
import com.seattlesolvers.solverslib.command.SubsystemBase;

/**
 * SolversLib adapters for controlling Pedro Pathing's {@link Follower} in autonomous.
 *
 * <p>All commands here leave {@code follower.update()} to {@code RobotMain.RobotRunPeriodic()}
 * (calling it inside a command would double-step the follower).
 */
@Configurable
public final class PedroFollow {

    // ---- Shaker (rumble) tuning (Panels -> PedroFollow) ----
    /** Time (ms) pushed in one direction before reversing; smaller = faster rumble. */
    public static long SHAKER_HALF_PERIOD_MS = 100;
    /** Robot-centric turn power (0..1) for shaker left/right wiggle; higher = harder shake. */
    public static double SHAKER_TURN_POWER = 0.35;
    /** Robot-centric strafe power (0..1) added to shaker (0 = wiggle in place without drifting). */
    public static double SHAKER_STRAFE_POWER = 0.0;

    // ---- ForwardBump tuning (Panels -> PedroFollow) ----
    /** Target travel distance (inches) forward before pulling back to start. */
    public static double BUMP_DISTANCE_IN = 6.0;
    /** Robot-centric forward/reverse power (0..1) for each bump; higher = snappier pulse. */
    public static double BUMP_POWER = 0.35;
    /** Max time (ms) in one direction before reversing, in case a wall/flower blocks motion. */
    public static long BUMP_MAX_STEP_MS = 600;

    private PedroFollow() {}

    /** Follow the given path until the follower is no longer busy. */
    public static Command follow(Follower follower, Path path) {
        if (follower == null || path == null) {
            throw new IllegalArgumentException("PedroFollow.follow needs a non-null Follower and Path");
        }
        // SolversLib requirements must be Subsystem instances; the Follower is
        // wrapped in an anonymous adapter so only one follow command can own it.
        Subsystem requirement = new SubsystemBase() {};
        return new FunctionalCommand(
                () -> follower.follow(path),     // initialize: hand the path to the follower
                () -> {},                        // execute: RobotRunPeriodic() calls follower.update()
                (interrupted) -> {               // end: release the drivetrain if cancelled
                    if (interrupted) {
                        follower.stop();
                    }
                },
                () -> !follower.isBusy(),        // isFinished: path complete
                requirement);
    }

    /**
     * Wiggles the robot left and right (rumble) to agitate balls while intaking.
     * Runs until cancelled — pair with {@code .withTimeout(ms)}.
     */
    public static Command shaker(Follower follower) {
        if (follower == null) {
            throw new IllegalArgumentException("PedroFollow.shaker needs a non-null Follower");
        }
        Subsystem requirement = new SubsystemBase() {};
        final long[] startNs = {0L};
        return new FunctionalCommand(
                () -> startNs[0] = System.nanoTime(),
                () -> {
                    long elapsedMs = (System.nanoTime() - startNs[0]) / 1_000_000L;
                    long halfPeriod = Math.max(20L, SHAKER_HALF_PERIOD_MS);
                    double sign = ((elapsedMs / halfPeriod) % 2 == 0) ? 1.0 : -1.0;
                    follower.manual(0.0, sign * SHAKER_STRAFE_POWER, sign * SHAKER_TURN_POWER);
                },
                (interrupted) -> follower.stop(),
                () -> false,
                requirement);
    }

    /**
     * Repeatedly pulls the robot forward by {@link #BUMP_DISTANCE_IN} and back to its starting spot.
     * Runs until cancelled — pair with {@code .withTimeout(ms)}.
     */
    public static Command forwardBump(Follower follower) {
        return forwardBump(follower, false);
    }

    /**
     * Repeatedly bumps the robot forward and back by {@link #BUMP_DISTANCE_IN} to agitate balls.
     * Runs until cancelled — pair with {@code .withTimeout(ms)}.
     *
     * @param reverseFirst true = reverse first then pull back forward; false = forward first then reverse.
     */
    public static Command forwardBump(Follower follower, boolean reverseFirst) {
        if (follower == null) {
            throw new IllegalArgumentException("PedroFollow.forwardBump needs a non-null Follower");
        }
        Subsystem requirement = new SubsystemBase() {};
        final Pose[] startPose = {null};
        final boolean[] goingForward = {!reverseFirst};
        final long[] stepStartNs = {0L};
        return new FunctionalCommand(
                () -> {
                    startPose[0] = follower.pose();
                    goingForward[0] = !reverseFirst;
                    stepStartNs[0] = System.nanoTime();
                },
                () -> {
                    long nowNs = System.nanoTime();
                    long stepElapsedMs = (nowNs - stepStartNs[0]) / 1_000_000L;
                    Pose current = follower.pose();

                    boolean hasPose = startPose[0] != null && current != null;
                    double forwardMoved = hasPose
                            ? (current.x() - startPose[0].x()) * Math.cos(startPose[0].heading())
                                + (current.y() - startPose[0].y()) * Math.sin(startPose[0].heading())
                            : 0.0;

                    double forwardBound = reverseFirst ? 0.0 : BUMP_DISTANCE_IN;
                    double reverseBound = reverseFirst ? -BUMP_DISTANCE_IN : 0.0;
                    long maxStepMs = Math.max(20L, BUMP_MAX_STEP_MS);
                    if (goingForward[0]) {
                        if ((hasPose && forwardMoved >= forwardBound) || stepElapsedMs >= maxStepMs) {
                            goingForward[0] = false;
                            stepStartNs[0] = nowNs;
                        }
                    } else {
                        if ((hasPose && forwardMoved <= reverseBound) || stepElapsedMs >= maxStepMs) {
                            goingForward[0] = true;
                            stepStartNs[0] = nowNs;
                        }
                    }

                    follower.manual(goingForward[0] ? BUMP_POWER : -BUMP_POWER, 0.0, 0.0);
                },
                (interrupted) -> follower.stop(),
                () -> false,
                requirement);
    }
}
