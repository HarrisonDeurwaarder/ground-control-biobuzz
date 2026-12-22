package org.firstinspires.ftc.teamcode.robot.hardware.devices;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.robot.Constants;
import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.core.control.controllers.MITController;
import org.firstinspires.ftc.teamcode.robot.core.control.controllers.PID;
import org.firstinspires.ftc.teamcode.robot.core.control.filters.AlphaBeta;
import org.firstinspires.ftc.teamcode.robot.core.math.Helpers;

public class AxonCR {
    private Parameters params;
    private CRServoImplEx servo;
    private AnalogInput encoder;
    private double maxVoltage;
    private Constants.Hardware.DCMotorSpec servoSpecs;

    private MissionControl.Readout<Double> current;
    private MITController mitController; // this will be instantiated only if needed
    private PID posPid, velPid;

    private MissionControl misCtrl = MissionControl.instance();
    public enum Controller { IDLE, POSITION, VELOCITY, TORQUE, MIT, MIRROR }
    public enum ServoType { MINI, MAX }

    private Controller activeController = Controller.IDLE;

    public PositionConfig posCfg; public VelocityConfig velCfg; public MITConfig mitCfg; public MirrorConfig mirrorCfg;

    // periodically-updated trackers
    private AlphaBeta abEstimator = new AlphaBeta(Constants.Hardware.CR_AB_PARAMETERS);
    private double encoderAngle = 0.0, power = 0.0, torque = 0.0, pt = 0.0, vt = 0.0;
    private int rotations = 0; // track full rotations

    /* CONSTRUCTORS */

    public AxonCR(Parameters parameters, boolean autoBind) {
        this.params = parameters;
        // instantiate devices
        servo = misCtrl.hardwareMap().get(CRServoImplEx.class, params.servoName);
        encoder = misCtrl.hardwareMap().get(AnalogInput.class, params.encoderName);
        maxVoltage = encoder.getMaxVoltage();
        servoSpecs = (params.servoType == ServoType.MAX) ? Constants.Hardware.AXON_MAX_6V : Constants.Hardware.AXON_MINI_6V;

        servo.setPwmRange(new PwmControl.PwmRange(1050, 1950));

        // tag update() for automatic calls
        if (autoBind) misCtrl.bind(this::update);
    }

    public AxonCR(Parameters parameters) { this(parameters, false); }

    /* GETTERS & SETTERS */

    public double current() { return current.get(); }

    public void idle() { activeController = Controller.IDLE; }

    public double position() { return (rotations * 360.0 + encoderDegrees()) * params.gearing + params.offset; } // getter---degrees

    public void position(double degrees) {
        // set the current controller to position---future updates will aim at position
        activeController = Controller.POSITION;
        // instantiate pos controller
        if (posPid == null) posPid = new PID(posCfg.gains, posCfg.params);
        // change setpoint
        pt = degrees;
        posPid.changeSetpoint(degrees);
    }

    public double velocity() { return abEstimator.rate(); }

    public void velocity(double degreesPerSecond) {
        // set the current controller to velocity---future updates will aim at position
        activeController = Controller.VELOCITY;
        // instantiate pos controller
        if (velPid == null) velPid = new PID(velCfg.gains, velCfg.params);
        // change setpoint
        vt = degreesPerSecond;
        velPid.changeSetpoint(degreesPerSecond);
    }

    public double torque() { return torque; }

    public void torque(double torque) {
        // set the current controller to torque
        activeController = Controller.TORQUE;
        this.torque = torque;
    }

    public void mit(double degrees, double degreesPerSecond) {
        // set the current controller to ptp
        activeController = Controller.MIT;
        // instantiate pos controller
        if (mitController == null) mitController = new MITController(mitCfg.params);
        // change setpoints
        pt = degrees; vt = degreesPerSecond;
        mitController.position(degrees); mitController.velocity(degreesPerSecond);
    }

    public void mirror() { activeController = Controller.MIRROR; }

    private double encoderDegrees() {  return encoder.getVoltage() / maxVoltage * 360.0; }

    /* FUNCTIONAL METHODS---CONTROLLER SETTERS */

    public void controller(PositionConfig cfg) { posCfg = cfg; }

    public void controller(VelocityConfig cfg) { velCfg = cfg; }

    public void controller(MITConfig cfg) { mitCfg = cfg; }

    public void controller(MirrorConfig cfg) { mirrorCfg = cfg; }

    /* FUNCTIONAL METHODS */

    // run every loop in MissionControl
    public void update() {
        // perform position update
        double d = encoderDegrees();
        updateRotations(d);
        // update the velocity estimate
        abEstimator.update(position());

        // APPLY CORRECT CONTROLLER */

        // IDLE requires no actions
        if (activeController == Controller.IDLE) {
            torque = 0.0;
        }
        else if (activeController == Controller.POSITION) {
            torque = posPid.compute(position());
        }
        else if (activeController == Controller.VELOCITY) {
            torque = velPid.compute(position());
        }
        else if (activeController == Controller.MIT) {
            torque = mitController.torque(position(), velocity());
        }

        // push computed torque to motors
        torqueCmd(torque);
    }

    public void torqueCmd(double torque) {
        double vRatio = misCtrl.voltage() / 12.0; // current voltage / max voltage
        double tauT = torque / (servoSpecs.stallTorque * vRatio * params.gearing);
        double omegaT = (velocity() * 2.0 * Math.PI * params.gearing) / (60.0 * servoSpecs.freeSpeed * vRatio);

        double p = tauT + omegaT;

        // clip
        p = Math.max(0.0, Math.min(p, 1.0));
        // only update on an endpoint or above the minimum increment
        if (Math.abs(power - p) >= Constants.Hardware.AXON_MIN_UPDATE_DELTA || p == 0.0 || p == 1.0) {
            power = p; servo.setPower(power);
        }
    }

    public void enable() { servo.setPwmEnable(); }

    public void disable() { servo.setPwmDisable(); }

    /* HELPER METHODS */

    private void updateRotations(double candidateAngle) {
        // conditionally wrap rotations based on large jumps in the reading
        double delta = candidateAngle - encoderAngle;
        // only when the delta exceeds expected traversal for one loop
        if (Math.abs(delta) > Constants.Hardware.AXON_MIN_UPDATE_DELTA) rotations += (delta > 0.0) ? -1 : 1;
    }

    /* NESTED CLASSES */

    public static class Parameters {
        private String servoName, encoderName;
        private ServoType servoType;

        public double gearing, offset, degMin, degMax;

        public Parameters(String servoName, String encoderName, ServoType servoType, double degMin, double degMax, double gearing, double offset) {
            this.servoName = servoName; this.servoType = servoType; this.encoderName = encoderName;
            this.gearing = gearing; this.offset = offset;
            this.degMin = degMin; this.degMax = degMax;
        }

        public Parameters(String servoName, String encoderName, ServoType servoType, double degMin, double degMax, double gearing) {
            this(servoName, encoderName, servoType, degMin, degMax, gearing, 0.0);
        }

        public Parameters(String servoName, String encoderName, ServoType servoType, double degMin, double degMax) {
            this(servoName, encoderName, servoType, degMin, degMax, 1.0, 0.0);
        }

        public Parameters(String servoName, String encoderName, ServoType servoType) {
            this(servoName, encoderName, servoType, 0.0, 350.0, 1.0, 0.0);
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
    }

    public static class MITConfig {
        public MITController.Parameters params;

        public MITConfig(MITController.Parameters parameters) { params = parameters; }
    }

    public static class MirrorConfig {
        public AxonCR servo;

        public MirrorConfig(AxonCR servo) { this.servo = servo; }
    }
}
