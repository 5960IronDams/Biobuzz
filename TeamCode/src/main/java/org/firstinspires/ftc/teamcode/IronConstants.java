package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

public class IronConstants {
    public static boolean CompBot = true;
    public static final Pose FieldXYMaxPoint = new Pose(141.0,141.0,0);
    public static final Pose FieldCenter = new Pose(FieldXYMaxPoint.x()/2,FieldXYMaxPoint.y()/2,0);

    public static final String FLMotor = CompBot? "em0" : "leftFront";
    public static final String FRMotor = CompBot? "m2" : "rightFront";
    public static final String RLMotor = CompBot? "em1" : "leftBack";
    public static final String RRMotor = CompBot? "m1" : "rightBack";
    public static final String PinpointOdometryName = "odo";


    public static final String IntakeMotorName = CompBot? "em2" :"intake";
    public static final String TransferMotorName = CompBot? "m3" :"transfer";
    public static final String FlywheelMotorName = CompBot? "m0" :"flywheel";
    public static final String FrontServoName = CompBot? "c0" :"shootgate";
    public static final String HoodServoName = CompBot? "c1" : "chservo2";
    public static final String TurretMotorName = CompBot? "em3" :"turret_motor";
    public static final String TurretOctoQuadName = CompBot? "octoquad" :"octoquad"; //octoquad MK1
    public static final String DriverSideServoName = CompBot? "es5" :"DSServo";
    public static final String PassengerSideServoName = CompBot? "c5" :"PSServo";
    public static final String UpperTransferSensorName = "uppersense";
    /** Control Hub servo port 4 ("c4"): left goBILDA RGB indicator light. */
    public static final String LeftRgbServoName = "c4";
    /** Expansion Hub servo port 4 ("es4"): right goBILDA RGB indicator light. */
    public static final String RightRgbServoName = "es4";
    // ---- Motor encoder constants ----
    /**
     * goBILDA 5203-series Yellow Jacket encoder: 28 ticks (PPR) per MOTOR-shaft
     * revolution (the 1:1/ungeared value - the encoder sits on the motor shaft,
     * before the planetary gearbox). Ticks per OUTPUT-shaft revolution = this
     * times the gear ratio - use {@link #gobilda5203TicksPerRev(double)}.
     */
    public static final double GOBILDA_5203_TICKS_PER_MOTOR_REV = 28.0;

    /**
     * Ticks per OUTPUT-shaft revolution for a goBILDA 5203 Yellow Jacket geared
     * {@code gearRatio}:1 - pass the ratio, get the TPR back. Feed the result
     * into RPM<->ticks conversions for {@code DcMotorEx.setVelocity()}
     * (e.g. 5.2 -> 145.6; 19.2 -> ~537.7, the classic 312 RPM value).
     */
    public static double gobilda5203TicksPerRev(double gearRatio) {
        return GOBILDA_5203_TICKS_PER_MOTOR_REV * gearRatio;
    }



    // Alliance reset poses for re-localizing from a known corner.
    public static final Pose RED_RESET_POSE = new Pose(8.0, 8.0, Math.toRadians(0));
    public static final Pose BLUE_RESET_POSE = new Pose(133.0, 133.0, Math.toRadians(180));
}
