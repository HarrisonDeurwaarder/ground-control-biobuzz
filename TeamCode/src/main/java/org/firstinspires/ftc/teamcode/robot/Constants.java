package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.robot.core.control.controllers.PID;
import org.firstinspires.ftc.teamcode.robot.core.control.filters.AlphaBeta;
import org.firstinspires.ftc.teamcode.robot.core.control.filters.Debouncer;
import org.firstinspires.ftc.teamcode.robot.core.control.filters.Hysteresis;
import org.firstinspires.ftc.teamcode.robot.core.control.filters.LowPassFilter;
import org.firstinspires.ftc.teamcode.robot.core.control.filters.VariableTimestampLPF;
import org.firstinspires.ftc.teamcode.robot.core.math.linalg.Point;
import org.firstinspires.ftc.teamcode.robot.core.models.LinearInterpolation;
import org.firstinspires.ftc.teamcode.robot.hardware.devices.AxonSV;
import org.firstinspires.ftc.teamcode.robot.hardware.devices.BeamBreak;
import org.firstinspires.ftc.teamcode.robot.hardware.devices.Motor;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.FlowerMechanism;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.Flywheel;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.Gate;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.Hood;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.IntakeStages;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.OctocanumDropPods;
import org.firstinspires.ftc.teamcode.robot.hardware.modules.Turret;

import java.util.OptionalDouble;
import java.util.concurrent.TimeUnit;

public class Constants {
    private Constants() { throw new AssertionError("No instances"); }

    public static class Pedro {
        private Pedro() { throw new AssertionError("No instances"); }

        /* MECANUM */

        public static MecanumConfig drivetrain = new MecanumConfig(
                c -> {
                    c.frontLeftName.set("left_front");
                    c.backLeftName.set("left_back");
                    c.frontRightName.set("right_front");
                    c.backRightName.set("right_back");

                    c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                    c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                    c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
                    c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
                }
        );

        /* ODOMETRY */
        public static PinpointConfig pinpoint = new PinpointConfig(c -> {
            // required: get() throws IllegalStateException if unset
            c.name.set("pinpoint");
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.xPodOffset.set(1.0);     // passed to Pinpoint setOffsets(x, y): was forwardPodY
            c.yPodOffset.set(-2.5);    // was strafePodX

            // optional, shown at defaults
            c.offsetUnits.set(DistanceUnit.INCH);
            c.globalDistanceUnit.set(DistanceUnit.INCH);           // unit for all poses Pedro reports
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            c.ticksPerUnit.set(OptionalDouble.empty());            // OptionalDouble.of(x) overrides podType
            c.encoderResolutionUnit.set(DistanceUnit.INCH);        // unit for ticksPerUnit
            c.resetMode.set(PinpointLocalizer.ResetMode.RECALIBRATE_IMU);  // or RESET_AND_RECALIBRATE_IMU, NONE
        });

        /* FORESIGHT */

        public static ForesightConfig foresight = new ForesightConfig(c -> {
            // end-of-path criteria (defaults shown)
            c.parametricTConstraint.set(0.025);     // fraction of path left
            c.velocityConstraint.set(0.1);          // units/s
            c.translationalConstraint.set(0.1);     // units
            c.headingConstraint.set(0.007);         // rad
            c.timeoutConstraint.set(100.0);         // ms

            // motion limits (default: ForesightConfig.Constraint.NONE = unlimited)
            c.maxVelocityConstraint.set(ForesightConfig.Constraint.NONE);      // units/s
            c.maxAccelerationConstraint.set(ForesightConfig.Constraint.NONE);  // units/s^2
            c.maxDecelerationConstraint.set(ForesightConfig.Constraint.NONE);   // can't exceed natural deceleration
            c.maxPathSpeed.set(0.8);                // fraction of max speed

            // braking behaviour (defaults)
            c.brakeAtEnd.set(true);
            c.brakeAggression.set(1.0);             // >1 allows overshoot, <1 undershoots
            c.maxBrakingPower.set(0.2);
            c.pathSkip.set(true);                   // carry momentum into the next path

            // required, values come from the tuning OpModes:
            // headingFeedback, forwardTranslational, strafeTranslational, brake, coast (Controllers),
            // linear/quadraticBrakeCoefficients, headingBrakeCoefficients,
            // maxAchievableForward/StrafeVelocity, naturalForward/StrafeDeceleration
        });
    }

    public static class MissionControl {
        private MissionControl() { throw new AssertionError("No instances"); }

        // runtime
        public static LowPassFilter.Parameters RUNTIME_FILTER_PARAMETERS = new LowPassFilter.Parameters(0.5);

        // DT
        public static long MIN_DT = 1_000_000L;
        public static long MAX_DT = 50_000_000L;

        // BATTERY
        public static LowPassFilter.Parameters VOLTAGE_FILTER_PARAMS = new LowPassFilter.Parameters(0.2);
        public static long VOLTAGE_REQUIRED_STALENESS = 200L;
    }

    public static class Hardware {
        private Hardware() { throw new AssertionError("No instances"); }

        // SCHEDULING
        public static long BEAMBREAK_UPDATE_PERIOD = 0L;
        public static long CURRENT_UPDATE_PERIOD   = 200L;

        // SERVOS
        public static double AXON_MIN_DEG = 0.0, AXON_MAX_DEG = 350.0;
        public static double AXON_MIN_UPDATE_DELTA = 0.005; // 0-1
        public static AlphaBeta.Parameters SV_AB_PARAMETERS = new AlphaBeta.Parameters(0.004);

        public static double CR_EXPECTED_MAX_DELTA = 175.0; // deg
        public static AlphaBeta.Parameters CR_AB_PARAMETERS = new AlphaBeta.Parameters(0.004);

        // MOTORS
        public static double MOTOR_MIN_UPDATE_DELTA = 0.005; // 0-1
        public static AlphaBeta.Parameters MOTOR_AB_PARAMETERS = new AlphaBeta.Parameters(0.004);

        // PRODUCT SPECS
        public static DCMotorSpec GOBILDA_YELLOWJACKET = new DCMotorSpec(
                12.0, // V
                0.1442, // N*m
                6000.0, // rpm
                9.2, // A
                0.25 // A
        );

        public static DCMotorSpec AXON_MAX_6V = new DCMotorSpec(
                6.0, // V
                3.334, // N*m
                498.015, // deg/sec
                4.0, // A
                0.32 // A
        );

        public static DCMotorSpec AXON_MINI_6V = new DCMotorSpec(
                6.0, // V
                2.452, // N*m
                665.77696, // deg/sec
                3.8, // A
                0.35 // A
        );

        public static class DCMotorSpec {
            public double nominalVoltage, stallTorque, freeSpeed, stallCurrent, freeCurrent;

            public DCMotorSpec(double nominalVoltage, double stallTorque, double freeSpeed, double stallCurrent, double freeCurrent) {
                this.nominalVoltage = nominalVoltage; this.stallTorque = stallTorque; this.freeSpeed = freeSpeed; this.stallCurrent = stallCurrent; this.freeCurrent = freeCurrent;
            }
        }
    }

    public static class Subsystems {
        private Subsystems() { throw new AssertionError("No instances"); }

        public static Motor.Parameters FLYWHEEL_MOTOR1 = new Motor.Parameters(
                "flywheel1", 1.0,
                DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.BRAKE
        );
        public static Motor.Parameters FLYWHEEL_MOTOR2 = new Motor.Parameters(
                "flywheel2", 1.0,
                DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.BRAKE
        );

        public static LinearInterpolation FLYWHEEL_INTERPOLATION = new LinearInterpolation( // distance to rpm
                Point.point(0.0, 0.0),
                Point.point(1.0, 1.0)
        );

        public static Motor.VelocityConfig COARSE_CONTROLLER = new Motor.VelocityConfig(
                new PID.Gains(0.0, 0.0, 0.0, 0.0, 0.0)
        );
        public static Motor.VelocityConfig FINE_CONTROLLER = new Motor.VelocityConfig(
                new PID.Gains(0.0, 0.0, 0.0, 0.0, 0.0)
        );

        public static Hysteresis.Parameters HYSTERESIS_PARAMETERS = new Hysteresis.Parameters(
                80.0, 30.0
        );

        public static Flywheel.ShotDetectionConfig SHOT_DETECTION_CONFIG = new Flywheel.ShotDetectionConfig(
            HYSTERESIS_PARAMETERS,
            0.2, 0.08, // ratio of the velocity error unexplained
            100L, // lockout duration, millis
            Math.pow(64.0 / 36.0, 2) * 5.51e-5, // rotational inertia, kg*m^2
            5e-5 // coefficient of kinetic friction, N*m*s/rad
        );

        public static Flywheel.Parameters FLYWHEEL_PARAMETERS = new Flywheel.Parameters(
                FLYWHEEL_MOTOR1, FLYWHEEL_MOTOR2,
                3600.0,
                FLYWHEEL_INTERPOLATION,
                0.03, // % of target speed to classify as READY
                0.05, // % of target speed to switch to FINE pid
                FINE_CONTROLLER, COARSE_CONTROLLER
        );

        public static AxonSV.Parameters TURRET_SERVO1 = new AxonSV.Parameters(
                "turret1", "turretEncoder1",
                AxonSV.ConstrainMethod.WRAP, Servo.Direction.FORWARD,
                0.0, 360.0, // hard limits, degrees
                1.2, 0.0 // gearing/offset, degrees
        );
        public static AxonSV.Parameters TURRET_SERVO2 = new AxonSV.Parameters(
                "turret2", "turretEncoder2",
                AxonSV.ConstrainMethod.WRAP, Servo.Direction.FORWARD,
                0.0, 360.0, // hard limits, degrees
                1.2, 0.0 // gearing/offset, degrees
        );

        public static Turret.Parameters TURRET_PARAMETERS = new Turret.Parameters(
                TURRET_SERVO1, TURRET_SERVO2,
                0.0, // homing angle, degrees
                2.0, // shooting tolerance, degrees
                0.0, 360.0 // angle hard limits, applied prior to servo-specific hard limits
        );

        public static AxonSV.Parameters HOOD_SERVO = new AxonSV.Parameters(
                "hood", "hoodEncoder",
                AxonSV.ConstrainMethod.CLAMP, Servo.Direction.FORWARD,
                60.0, 80.0, // hard stops, degrees
                42.0 / 180.0 // gearing
        );

        public static LinearInterpolation HOOD_INTERPOLATION = new LinearInterpolation(
                Point.point(0.0, 0.0),
                Point.point(1.0, 1.0)
        );

        public static Hood.Parameters HOOD_PARAMETERS = new Hood.Parameters(
            HOOD_SERVO, HOOD_INTERPOLATION,
            70.0, // homing angle, degrees
            2.0 // shooting tolerance, degrees
        );

        public static Motor.Parameters FRONT_INTAKE_MOTOR_PARAMETERS = new Motor.Parameters(
                "intakeFront",
                1.0 / 3.0, // gearing
                DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.FLOAT,
                0.8, // max power
                0.0
        );

        public static Motor.Parameters BACK_INTAKE_MOTOR_PARAMETERS = new Motor.Parameters(
                "intakeBack",
                1.0 / 3.0, // gearing
                DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.FLOAT,
                0.8, // max power
                0.0
        );

        public static IntakeStages.JamConfig JAM_CONFIG = new IntakeStages.JamConfig(
            4.5, // flagged current, amps
            600.0, // maximum velocity to flag, rpm
            100L, // required INTAKE mode staleness to flag, millis
            300L, // response duration, millis
            -0.25 // response torque, N*m
        );

        public static IntakeStages.Parameters FRONT_INTAKE_PARAMETERS = new IntakeStages.Parameters(
            FRONT_INTAKE_MOTOR_PARAMETERS,
            0.3, // intake torque, N*m
            -0.15 // outtake torque, N*m
        );

        public static IntakeStages.Parameters BACK_INTAKE_PARAMETERS = new IntakeStages.Parameters(
                BACK_INTAKE_MOTOR_PARAMETERS,
                0.3, // intake torque, N*m
                -0.15 // outtake torque, N*m
        );

        public static AxonSV.Parameters LEFT_OCTO_SERVO_PARAMETERS = new AxonSV.Parameters(
                "leftOcto", "leftOctoEncoder", AxonSV.ConstrainMethod.NONE,
                Servo.Direction.FORWARD,
                0.0, 360.0, // hard limits---unnecessary for binary-position servo
                60.0 / 40.0, // gearing
                0.0 // offset
        );
        public static AxonSV.Parameters RIGHT_OCTO_SERVO_PARAMETERS = new AxonSV.Parameters(
                "rightOcto", "rightOctoEncoder", AxonSV.ConstrainMethod.NONE,
                Servo.Direction.REVERSE,
                0.0, 360.0, // hard limits---unnecessary for binary-position servo
                60.0 / 40.0, // gearing
                0.0 // offset
        );

        public static OctocanumDropPods.Parameters OCTO_POD_PARAMETERS = new OctocanumDropPods.Parameters(
                LEFT_OCTO_SERVO_PARAMETERS, RIGHT_OCTO_SERVO_PARAMETERS,
                0.0, // mecanum degrees
                0.0, // traction degrees
                3.5, // ready-classification tolerance
                5.0, // asymmetry tolerance
                200.0 // target drop-pod speed, deg/sec
        );

        public static AxonSV.Parameters FLOWER_SERVO_PARAMETERS = new AxonSV.Parameters(
                "flower", "flowerEncoder", AxonSV.ConstrainMethod.NONE,
                Servo.Direction.FORWARD,
                0.0, 360.0, // hard limits---unnecessary for binary-position servo
                1.0, // gearing
                0.0 // offset
        );
        public static FlowerMechanism.Parameters FLOWER_PARAMETERS = new FlowerMechanism.Parameters(
                FLOWER_SERVO_PARAMETERS,
                0.0, // stowed position, degrees
                0.0 // deployed position, degrees
        );

        public static Debouncer.Parameters DEBOUNCER_PARAMETERS = new Debouncer.Parameters(
                10L, 40L, // rise/fall time, millis
                true
        );
        public static BeamBreak.Parameters FRONT_BEAM_BREAK_PARAMETERS = new BeamBreak.Parameters(
                "frontTransmitter", "frontReceiver",
                DEBOUNCER_PARAMETERS,
                true
        );
        public static BeamBreak.Parameters BACK_BEAM_BREAK_PARAMETERS = new BeamBreak.Parameters(
                "backTransmitter", "backReceiver",
                DEBOUNCER_PARAMETERS,
                true
        );

        public static AxonSV.Parameters GATE_SERVO_PARAMETERS = new AxonSV.Parameters(
                "gate", "gateEncoder", AxonSV.ConstrainMethod.NONE,
                Servo.Direction.FORWARD,
                0.0, 360.0, // hard limits---unnecessary for binary-position servo
                1.0, // gearing
                0.0 // offset
        );
        public static Gate.Parameters GATE_PARAMETERS = new Gate.Parameters(
                GATE_SERVO_PARAMETERS,
                0.0, // feed position, degrees
                0.0 // hold position, degrees
        );
    }

    public static class Vision {
        private Vision() { throw new AssertionError("No instances"); }

        public static VariableTimestampLPF.Parameters POSITION_FILTER_PARAMETERS = new VariableTimestampLPF.Parameters(1.0);
        public static VariableTimestampLPF.Parameters VELOCITY_FILTER_PARAMETERS = new VariableTimestampLPF.Parameters(1.0);
    }

    public static class Field {
        private Field() { throw new AssertionError("No instances"); }

        public static Pose RED_GOAL_A  = new Pose(0.0, 0.0);
        public static Pose RED_GOAL_B  = new Pose(0.0, 0.0);
        public static Pose BLUE_GOAL_A = new Pose(0.0, 0.0);
        public static Pose BLUE_GOAL_B = new Pose(0.0, 0.0);
    }
}
