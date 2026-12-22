package org.firstinspires.ftc.teamcode.robot.hardware.devices;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.robot.Constants;
import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.core.control.controllers.MITController;
import org.firstinspires.ftc.teamcode.robot.core.control.controllers.PID;
import org.firstinspires.ftc.teamcode.robot.core.control.filters.AlphaBeta;
import org.firstinspires.ftc.teamcode.robot.core.math.Helpers;

public class Motor {
    private Parameters params;
    private DcMotorEx motor;
    private double ticksPerRev;
    private MissionControl.Readout<Double> current;
    private MITController mitController; // this will be instantiated only if needed
    private PID posPid, velPid;

    private MissionControl misCtrl = MissionControl.instance();

    public enum Controller { IDLE, POSITION, VELOCITY, TORQUE, MIT, MIRROR }
    private Controller activeController = Controller.IDLE;


    private PositionConfig posCfg; private VelocityConfig velCfg; private MITConfig mitCfg; private MirrorConfig mirrorCfg;
    private AlphaBeta abEstimator = new AlphaBeta(Constants.Hardware.MOTOR_AB_PARAMETERS);
    private double power, torque, vt, pt;
    private DcMotorSimple.Direction cachedDirection;

    // DEFAULT RPMS

    public static final double RPM6000 = 1.0, RPM1620 = 1.0 / 3.7, RPM1150 = 1.0 / 5.2, RPM435 = 1.0 / 13.7, RPM312 = 1.0 / 19.2;

    /* CONSTRUCTORS */

    public Motor(Parameters parameters, boolean autoBind) {
        this.params = parameters;
        // instantiate devices
        motor = misCtrl.hardwareMap().get(DcMotorEx.class, params.name);
        ticksPerRev = motor.getMotorType().getTicksPerRev();

        motor.setDirection(params.direction);
        cachedDirection = params.direction;

        // attach a periodic current getter
        current = misCtrl.new Readout<>(
                "motorCurrent",
                () -> motor.getCurrent(CurrentUnit.AMPS),
                0.0,
                Constants.Hardware.CURRENT_UPDATE_PERIOD,
                false
        );

        // tag update() for automatic calls
        if (autoBind) misCtrl.bind(this::update);
    }

    public Motor(Parameters parameters) { this(parameters, false); }

    /* GETTERS & SETTERS */

    public double current() { return current.get(); }

    public void idle() { activeController = Controller.IDLE; }

    public double position() { return motor.getCurrentPosition() / ticksPerRev + params.offset; } // getter---rotations

    public void position(double rotations) {
        // set the current controller to position---future updates will aim at position
        activeController = Controller.POSITION;
        // instantiate pos controller
        if (posPid == null) posPid = new PID(posCfg.gains, posCfg.params);
        // change setpoint
        pt = rotations;
        posPid.changeSetpoint(rotations);
    }

    public double velocity() { return abEstimator.rate(); }

    public void velocity(double rpm) {
        // set the current controller to velocity
        activeController = Controller.VELOCITY;
        // instantiate pos controller
        if (velPid == null) velPid = new PID(velCfg.gains, velCfg.params);
        // change setpoint
        vt = rpm;
        velPid.changeSetpoint(rpm);
    }

    public double torque() { return torque; }

    public void torque(double torque) {
        // set the current controller to torque
        activeController = Controller.TORQUE;
        // loop handles torque computation; just get setpoint
        this.torque = torque;
    }

    public void mit(double rotations, double rpm) {
        // set the current controller to ptp
        activeController = Controller.MIT;
        // instantiate pos controller
        if (mitController == null) mitController = new MITController(mitCfg.params);
        // change setpoints
        pt = rotations; vt = rpm;
        mitController.position(rotations); mitController.velocity(rpm);
    }

    /* FUNCTIONAL METHODS */

    // run every loop in MissionControl
    public void update() {
        // first update the velocity estimate, derived from the AB filter
        abEstimator.update(position());

        // FLIP DIRECTION ON PANELS CHANGE
        if (cachedDirection != params.direction) {
            motor.setDirection(params.direction);
            cachedDirection = params.direction;
        }

        // APPLY CORRECT CONTROLLER */

        // IDLE requires no actions
        if (activeController == Controller.POSITION) {
            // compute command from setpoint
            torque = posPid.compute(position());
            torqueCmd(torque);
        }
        else if (activeController == Controller.VELOCITY) {
            // compute command from setpoint
            torque = velPid.compute(velocity());
            torqueCmd(torque);
        }
        else if (activeController == Controller.TORQUE) {
            // torque depends on voltage/current; hence, power must be changed periodically
            torqueCmd(torque);
        }
        else if (activeController == Controller.MIT) {
            // compute command from setpoint
            torque = mitController.torque(position(), velocity());
            torqueCmd(torque);
        }
        else if (activeController == Controller.MIRROR) {
            // mirrors any mode of the subject motor since all modes use torqueCmd
            torque = mirrorCfg.motor.torque();
            torqueCmd(torque);
        }
    }

    public void torqueCmd(double torque) {
        double vRatio = misCtrl.voltage() / 12.0; // current voltage / max voltage
        double tauT = torque / (Constants.Hardware.GOBILDA_YELLOWJACKET.stallTorque * vRatio * params.gearing);
        double omegaT = (velocity() * 2.0 * Math.PI * params.gearing) / (60.0 * Constants.Hardware.GOBILDA_YELLOWJACKET.freeSpeed * vRatio);

        double p = tauT + omegaT;

        // clip
        p = Math.signum(p) * Math.min(Math.abs(p), params.maxPower);
        // only update on an endpoint or above the minimum increment
        if (Math.abs(power - p) >= Constants.Hardware.MOTOR_MIN_UPDATE_DELTA || p == 0.0 || p == 1.0) {
            power = p; motor.setPower(power);
        }
    }

    public void enable() { motor.setMotorEnable(); }

    public void disable() { motor.setMotorDisable(); }

    /* FUNCTIONAL METHODS---CONTROLLER SETTERS */

    public void controller(PositionConfig cfg) { posCfg = cfg; }

    public void controller(VelocityConfig cfg) { velCfg = cfg; }

    public void controller(MITConfig cfg) { mitCfg = cfg; }

    public void controller(MirrorConfig cfg) { mirrorCfg = cfg; }

    /* NESTED CLASSES */

    public static class Parameters {
        private String name;

        public double gearing, maxPower, offset;
        public DcMotorSimple.Direction direction;
        public DcMotor.ZeroPowerBehavior zpb;

        /* CONSTRUCTORS */

        public Parameters(String name, double gearing, DcMotorSimple.Direction direction, DcMotor.ZeroPowerBehavior zeroPowerBehavior, double maxPower, double offset) {
            this.name = name; this.direction = direction; zpb = zeroPowerBehavior; this.gearing = gearing; this.maxPower = maxPower; this.offset = offset;
        }

        public Parameters(String name, double gearing, DcMotorSimple.Direction direction, DcMotor.ZeroPowerBehavior zeroPowerBehavior, double maxPower) {
            this(name, gearing, direction, zeroPowerBehavior, maxPower, 0.0);
        }

        public Parameters(String name, double gearing, DcMotorSimple.Direction direction, DcMotor.ZeroPowerBehavior zeroPowerBehavior) {
            this(name, gearing, direction, zeroPowerBehavior, 1.0, 0.0);
        }

        public Parameters(String name, double gearing, DcMotorSimple.Direction direction) {
            this(name, gearing, direction, DcMotor.ZeroPowerBehavior.FLOAT, 1.0, 0.0);
        }

        public Parameters(String name, double gearing) {
            this(name, gearing, DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.FLOAT, 1.0, 0.0);
        }

        public Parameters(String name) {
            this(name, RPM6000, DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.FLOAT, 1.0, 0.0);
        }
    }

    /* CONTROLLER CONFIGS */

    public static class PositionConfig {
        public PID.Gains gains; PID.Parameters params;

        public PositionConfig(PID.Gains gains, PID.Parameters parameters) {
            this.gains = gains; params = parameters;
        }
    }

    public static class VelocityConfig {
        public PID.Gains gains; PID.Parameters params;

        public VelocityConfig(PID.Gains gains, PID.Parameters parameters) {
            this.gains = gains; params = parameters;
        }

        public VelocityConfig(PID.Gains gains) {
            this.gains = gains; params = new PID.Parameters();
        }
    }

    public static class MITConfig {
        public MITController.Parameters params;

        public MITConfig(MITController.Parameters parameters) { params = parameters; }
    }

    public static class MirrorConfig {
        public Motor motor;

        public MirrorConfig(Motor motor) { this.motor = motor; }
    }
}
