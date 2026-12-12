package org.firstinspires.ftc.teamcode.robot.hardware.devices;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.robot.Constants;
import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.core.control.controllers.MITController;
import org.firstinspires.ftc.teamcode.robot.core.control.filters.AlphaBeta;
import org.firstinspires.ftc.teamcode.robot.core.math.Helpers;

public class Motor {
    private Parameters params;
    private DcMotorEx motor;
    private MITController mitController; // this will be instantiated only if needed

    private MissionControl misCtrl = MissionControl.instance();
    public enum Controller { IDLE, POSITION, VELOCITY, TORQUE, MIT }

    private Controller activeController = Controller.IDLE;

    // DEFAULT RPMS

    public static final double RPM6000 = 1.0, RPM1620 = 1.0 / 3.7, RPM1150 = 1.0 / 5.2, RPM435 = 1.0 / 13.7, RPM312 = 1.0 / 19.2;

    // --- PRODUCT SPECS ---
    private static final double STALL_TORQUE = 0.144, // N*m
            FREE_SPEED = 628.0 * Math.PI / 180.0, // deg/sec
            RESISTANCE = 1.30, // ohms
            TORQUE_CONSTANT = 0.259, // N*m / A
            BACK_EMF_CONSTANT = 0.367 * 180 / Math.PI; // V / deg/sec

    public Motor(Parameters params) {
        this.params = params;
        // instantiate devices
        motor = misCtrl.hardwareMap().get(DcMotorEx.class, params.name);
    }

    /* GETTERS & SETTERS */

    public double position() { motor.getCurrentPosition() } // getter---degrees

    public void position(double degrees) {
        // set the current controller to position---future updates will aim at position
        // fortunately, the onboard axon loop nullifies the need to manually update position
        activeController = Controller.POSITION;
        positionCmd(degrees);
    }

    public double velocity() { return abEstimator.rate(); }

    public void velocity(double degreesPerSecond) {
        // set the current controller to velocity
        activeController = Controller.VELOCITY;
        vt = degreesPerSecond;
        // recurring loop will then enforce this velocity
    }

    public void pointToPoint(double degrees, double maxDegreesPerSecond) {
        // set the current controller to ptp
        activeController = Controller.PTP;
        xt = degrees;
        // reuse the same vt
        vt = maxDegreesPerSecond;
        // update loop will enforce
    }

    /* FUNCTIONAL METHODS */

    // run every loop in MissionControl
    public void update() {
        // first update the velocity estimate, derived from the AB filter
        abEstimator.update(position());

        // APPLY CORRECT CONTROLLER */

        // IDLE requires no actions; position is handled by the Axon controller
        if (activeController == Controller.VELOCITY) {
            positionCmd(
                    position() + misCtrl.dt() * vt
            );
        }
        else if (activeController == Controller.PTP) {
            positionCmd(
                    position() + Helpers.clamp(xt - position(), -misCtrl.dt(), misCtrl.dt())
            );
        }
    }

    /* HELPER METHODS */

    public void torqueCmd(double torque) {
        // a
    }

    /* NESTED CLASSES */

    public static class Parameters {
        private String name;

        public double gearing, offset;
        public DcMotorSimple.Direction direction;
        public DcMotor.ZeroPowerBehavior zpb;
        public PositionConfig posCfg; public VelocityConfig velCfg; public PTPConfig ptpCfg;

        /* CONSTRUCTORS */

        public Parameters(String name, double gearing, DcMotorSimple.Direction direction, DcMotor.ZeroPowerBehavior zeroPowerBehavior, double offset) {
            this.name = name; this.direction = direction; zpb = zeroPowerBehavior; this.gearing = gearing; this.offset = offset;
        }

        public Parameters(String name, double gearing, DcMotorSimple.Direction direction, DcMotor.ZeroPowerBehavior zeroPowerBehavior) {
            this(name, gearing, direction, zeroPowerBehavior, 0.0);
        }

        public Parameters(String name, double gearing, DcMotorSimple.Direction direction) {
            this(name, gearing, direction, DcMotor.ZeroPowerBehavior.FLOAT, 0.0);
        }

        public Parameters(String name, double gearing) {
            this(name, gearing, DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.FLOAT, 0.0);
        }

        public Parameters(String name) {
            this(name, RPM6000, DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.FLOAT, 0.0);
        }

        /* FUNCTIONAL METHODS---CONTROLLER SETTERS */

        public void controller(PositionConfig cfg) { posCfg = cfg; }

        public void controller(VelocityConfig cfg) { velCfg = cfg; }

        public void controller(PTPConfig cfg) { ptpCfg = cfg; }
    }

    /* CONTROLLER CONFIGS */

    public static class PositionConfig {
        public PIDCoefficients coefs;

        public PositionConfig(PIDCoefficients pidCoefficients) { coefs = pidCoefficients; }
    }

    public static class VelocityConfig {
        public PIDCoefficients coefs;

        public VelocityConfig(PIDCoefficients pidCoefficients) { coefs = pidCoefficients; }
    }

    public static class PTPConfig {
        public ConstrainMethod constrain;

        public PTPConfig(ConstrainMethod constrain) { this.constrain = constrain; }
    }
}
