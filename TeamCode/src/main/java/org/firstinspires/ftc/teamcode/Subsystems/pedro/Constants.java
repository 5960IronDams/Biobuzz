package org.firstinspires.ftc.teamcode.Subsystems.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.FusionLocalizer;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.IronConstants;

/**
 * Pedro Pathing 3 wiring: drivetrain + localizer + algorithm factories and the
 * tuned config holders. Paste AutoTune's generated code into the matching
 * block below (the page prints copy-pasteable Java per tuner).
 *
 * <p>Current status: UNCONFIGURED placeholders. Run AutoTune
 * ({@code http://<hub-ip>:10158}) first: Mecanum Tuner, then Pinpoint Tuner,
 * then paste results here and uncomment the Follower/Tests wiring in
 * {@link Tuning}.
 *
 * <p>Coordinate frame (Pedro = FIRST field frame, inches):
 * {@code Pose(x, y, heading)} with origin (0,0) at the field corner,
 * +X right/east, +Y forward/north, heading 0 = facing +X, CCW+ in radians.
 * Field is 0..144 on both axes; center is (72, 72). See
 * {@code PedroFieldBridge} for conversion to/from your center-origin
 * {@code FieldTracker} frame.
 */
public class Constants {

    // ================= Drivetrain (from Mecanum Tuner) =================
    // Paste the tuner's generated block here. Motor names MUST match your RC
    // config (yours: leftFront / leftBack / rightFront / rightBack).
    public static MecanumConfig drivetrainConfig =
        IronConstants.CompBot ?
            new MecanumConfig(c -> { //tune this to tune the comp bot
                c.frontLeftName.set(IronConstants.FLMotor);
                c.frontRightName.set(IronConstants.FRMotor);
                c.backLeftName.set(IronConstants.RLMotor);
                c.backRightName.set(IronConstants.RRMotor);
                c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
            })
        : //else -> decode test vehicle
            new MecanumConfig(c -> { // tune this to tune the Decode Test Bot
            c.frontLeftName.set(IronConstants.FLMotor);
            c.frontRightName.set(IronConstants.FRMotor);
            c.backLeftName.set(IronConstants.RLMotor);
            c.backRightName.set(IronConstants.RRMotor);
            c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
            c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
            c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
            c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
            });

    // ================= Localizer (from Pinpoint Tuner) =================
    // You have the goBILDA Pinpoint computer (RC name "odo"). Paste the tuner's
    // generated block here (pod type, offsets, directions).
    //• X-offset (Forward/Back Pod): Distance from the center of rotation to the pod. Moving toward the front of the robot is positive, moving toward the rear is negative.
    //• Y-offset (Strafe Pod): Distance from the center of rotation to the pod. Moving toward the left side of the robot is positive, moving toward the right side is negative.
    // pinpoint user guide says : Xpod offset measures how sideways the xpod is from the tracking point. +left -RIght
    // pinpoint user guide says : Ypod offset measures how far forward/backward Ypod is, + forward - backward
    public static PinpointConfig localizerConfig =
        IronConstants.CompBot ?
                new PinpointConfig(c -> {
                    c.name.set("odo");
                    c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
                    c.xPodOffset.set(-2.341024);
                    c.yPodOffset.set(-5.81252);
                    c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
                    c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
                    c.globalDistanceUnit.set(DistanceUnit.INCH);
                    c.offsetUnits.set(DistanceUnit.INCH);
                })

        : //else -> decode test vehicle
                new PinpointConfig(c -> {
                    c.name.set(IronConstants.PinpointOdometryName);
                    c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
                    c.xPodOffset.set(-1.98948819);
                    c.yPodOffset.set(-3.853);
                    c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
                    c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
                    c.globalDistanceUnit.set(DistanceUnit.INCH);
                    c.offsetUnits.set(DistanceUnit.INCH);
                });

    // ================= Foresight algorithm (from Foresight Tuner) =================
    // Paste the tuner's generated block here once drivetrain+localizer are set.
    public static ForesightConfig foresightConfig =
            IronConstants.CompBot ? new ForesightConfig(
                    c -> {
                        // Forward/backward error correction (power per inch of error).
                        // Primary applies above 2.5 in; secondary applies within 2.5 in when settling.
                        // Higher = snappier correction, too high = oscillation/wiggle; lower = softer settling.
                        Controller primaryTranslationalForward = Controller.proportional(0.50);
                        Controller secondaryTranslationalForward = Controller.proportional(0.185);
                        Controller primaryTranslationalLateral = Controller.proportional(0.803894739203935);
                        Controller secondaryTranslationalLateral = Controller.proportional(0.2970176256728111);

                        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                        c.coast.set(Controller.proportionalFeedforward(0.01598668252129768));
                        c.brake.set(Controller.proportionalFeedforward(0.013588680143103028));

                        c.headingFeedback.set(Controller.proportional(2.8612269772714125));
                        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05603824817829953, 0.005773510680826587));

                        c.linearBrakeCoefficients.set(Matrix.diag(0.1388638537415729, 0.07112109279285588));
                        c.quadraticBrakeCoefficients.set(Matrix.diag(4.232505873809394E-4, 0.0016554895716488112));

                        c.maxAchievableForwardVelocity.set(71.26069814339502);
                        c.maxAchievableStrafeVelocity.set(54.063979460087786);
                        c.naturalForwardDeceleration.set(42.406732301696714);
                        c.naturalStrafeDeceleration.set(87.56513795746206);

                        // Smooth approach deceleration & braking authority:
                        // maxDecelerationScale (0..1): fraction of natural deceleration used to taper speed near endpoints.
                        // maxBrakingPower (0..1): max reverse power allowed when braking or opposing motion.
                        // brakeAggression: scales remaining-distance braking threshold (lower = brakes later/closer to end).
                        c.maxDecelerationScale.set(0.9);
                        c.maxBrakingPower.set(0.6);
                        c.brakeAggression.set(0.8);
                    }
            )


            : //else -> decode test vehicle
                    new ForesightConfig(
                            c -> {
                                Controller primaryTranslationalForward = Controller.proportional(0.5117098215543424);
                                Controller secondaryTranslationalForward = Controller.proportional(0.18906310592607578);
                                Controller primaryTranslationalLateral = Controller.proportional(0.8084122301542681);
                                Controller secondaryTranslationalLateral = Controller.proportional(0.2986867178693779);

                                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                                c.coast.set(Controller.proportionalFeedforward(0.01480092227751572));
                                c.brake.set(Controller.proportionalFeedforward(0.012580783935888361));

                                c.headingFeedback.set(Controller.proportional(3.5)); // lowered from tuned 7.591622551435788 to eliminate heading wobble
                                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06900331351617185, 0.0055890709013631966));

                                c.linearBrakeCoefficients.set(Matrix.diag(0.12871355175085286, 0.09521706986011626));
                                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0012064453776527834, 0.0012003229226430641));

                                c.maxAchievableForwardVelocity.set(69.93440213104152);
                                c.maxAchievableStrafeVelocity.set(48.97094479690332);
                                c.naturalForwardDeceleration.set(33.04136448469188);
                                c.naturalStrafeDeceleration.set(84.38468368790873);

                                c.maxDecelerationScale.set(0.9);
                                c.maxBrakingPower.set(0.6);
                                c.brakeAggression.set(0.8);
                            });

    /** Hub orientation for the TwoWheel/ThreeWheel+IMU localizers (if ever used). */
    public static RevHubOrientationOnRobot imuOrientation() {
        if(IronConstants.CompBot)
        {
            return new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                    RevHubOrientationOnRobot.UsbFacingDirection.UP);
        }
        else // decode test vehicle
        {
            return new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.RIGHT);
        }

    }

    // ================= Fusion covariances (Pinpoint predictor + vision corrections) =================
    // FusionLocalizer(Localizer deadReckoning, Pose P0, Pose Q, Pose R, int bufferSize).
    // P/Q/R are digested as Matrix.diag(x, y, heading) VARIANCES (not stddevs):
    // larger == less trust. update() grows P by Q*|twist|*dt each loop; addMeasurement()
    // blends the vision pose with Kalman gain K = P/(P+R) and re-propagates history.
    // Heading units are radians^2, so 0.05 rad (~3deg stddev) -> 0.0025 variance.
    // Tune: raw Pinpoint in the tuners, Fusion in matches. Panels-tunable via FusionTune.
    /** Initial covariance P0 (in^2, in^2, rad^2). */
    public static Pose fusionInitialCovariance() {
        return new Pose(0.25, 0.25, Math.toRadians(3.0) * Math.toRadians(3.0));
    }

    /** Process noise Q: Pinpoint drift per unit twist (in^2, in^2, rad^2). */
    public static Pose fusionProcessNoise() {
        return new Pose(0.02, 0.02, Math.toRadians(0.5) * Math.toRadians(0.5));
    }

    /** Default measurement noise R for vision (in^2, in^2, rad^2); VisionFusion scales per-reading. */
    public static Pose fusionDefaultMeasurementNoise() {
        return new Pose(9.0, 9.0, Math.toRadians(6.0) * Math.toRadians(6.0));
    }

    /** History buffer: update() appends one entry per loop, oldest evicted past this. */
    public static int fusionBufferSize() {
        return 200;
    }

    // ================= Factories (used by Tuning Tests + future autos) =================
    // NOTE: getLocalizer() returns the Fusion wrapper so follower.update() fuses
    // automatically. Tuners (Foresight/Tests) call getPinpointLocalizer() for RAW
    // odometry; RobotMain/TeleOp/Auto get the fused pose via create().
     public static Drivetrain getDrivetrain(HardwareMap h) {
         return new Mecanum(h, drivetrainConfig);
     }
    //
    /**
     * RAW Pinpoint localizer. Use this in tuners (Foresight/Tests) so process
     * models are fit to odometry alone — vision corrections would corrupt them.
     * The tuner procedures in {@link Tuning} take this function.
     */
    public static Localizer getPinpointLocalizer(HardwareMap h) {
        return new PinpointLocalizer(h, localizerConfig);
    }

    /**
     * FUSED localizer: Pinpoint predictor wrapped in the Fusion Kalman filter.
     * This is what the follower drives on in TeleOp/Auto. Vision corrections
     * arrive via {@code ((FusionLocalizer) follower.localizer).addMeasurement(...)}.
     */
    public static Localizer getLocalizer(HardwareMap h) {
        return new FusionLocalizer(
                getPinpointLocalizer(h),
                fusionInitialCovariance(),
                fusionProcessNoise(),
                fusionDefaultMeasurementNoise(),
                fusionBufferSize());
    }

    public static Follower create(HardwareMap h) {
        return new Follower(getLocalizer(h), getDrivetrain(h), new Foresight(foresightConfig));
    }
}
