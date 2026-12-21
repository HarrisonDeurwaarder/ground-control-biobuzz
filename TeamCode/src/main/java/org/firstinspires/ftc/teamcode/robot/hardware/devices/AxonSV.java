package org.firstinspires.ftc.teamcode.robot.hardware.devices;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.robot.Constants;
import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.core.control.controllers.MITController;
import org.firstinspires.ftc.teamcode.robot.core.control.filters.AlphaBeta;
import org.firstinspires.ftc.teamcode.robot.core.math.Helpers;

public class AxonSV {
    private Parameters params;
    private ServoImplEx servo;
    private AnalogInput encoder;
    private double maxVoltage;

    private MissionControl misCtrl = MissionControl.instance();

    public enum ConstrainMethod { CLAMP, WRAP, NONE }
    public enum Controller { IDLE, POSITION, VELOCITY, PTP, MIRROR }

    private Controller activeController = Controller.IDLE;

    public PositionConfig posCfg; public VelocityConfig velCfg; public PTPConfig ptpCfg; public MirrorConfig mirrorCfg;

    // periodically-updated trackers
    private AlphaBeta abEstimator = new AlphaBeta(Constants.Hardware.SV_AB_PARAMETERS);
    private double position = 0.0, xt = 0.0, vt = 0.0;

    /* CONSTRUCTORS */

    public AxonSV(Parameters parameters, boolean autoBind) {
        this.params = parameters;
        // instantiate devices
        servo = misCtrl.hardwareMap().get(ServoImplEx.class, params.servoName);
        encoder = misCtrl.hardwareMap().get(AnalogInput.class, params.encoderName);
        maxVoltage = encoder.getMaxVoltage();

        servo.setDirection(params.direction);
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));

        // tag update() for automatic calls
        if (autoBind) misCtrl.bind(this::update);
    }

    public AxonSV(Parameters parameters) { this(parameters, false); }

    /* GETTERS & SETTERS */

    public void idle() { activeController = Controller.IDLE; }

    public double position() { return encoder.getVoltage() / maxVoltage * 350.0 * params.gearing + params.offset; } // getter---degrees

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

    public void mirror() { activeController = Controller.MIRROR; }

    /* FUNCTIONAL METHODS---CONTROLLER SETTERS */

    public void controller(PositionConfig cfg) { posCfg = cfg; }

    public void controller(VelocityConfig cfg) { velCfg = cfg; }

    public void controller(PTPConfig cfg) { ptpCfg = cfg; }

    public void controller(MirrorConfig cfg) { mirrorCfg = cfg; }

    /* FUNCTIONAL METHODS */

    // run every loop in MissionControl
    public void update() {
        // first update the velocity estimate, derived from the AB filter
        abEstimator.update(position());

        // APPLY CORRECT CONTROLLER */

        double d = 0.0;
        // IDLE disables the onboard PID
        if (activeController == Controller.IDLE) { servo.setPwmDisable(); }
        else { servo.setPwmEnable(); }

        if (activeController == Controller.VELOCITY) {
            d = position() + misCtrl.dt() * vt;
        }
        else if (activeController == Controller.PTP) {
            d = position() + Helpers.clamp(xt - position(), -misCtrl.dt(), misCtrl.dt());
        }
        else if (activeController == Controller.MIRROR) {
            // mirrors any mode of the subject servo since all modes use positionCmd
            d = mirrorCfg.servo.position();
        }

        positionCmd(d);
    }

    public void positionCmd(double degrees) {
        // apply external gearing
        double d = (degrees - params.offset) / params.gearing;
        d = applyConstrain(degrees, posCfg.constrain);
        double p = d / 350.0;
        // clip
        p = Math.max(0.0, Math.min(p, 1.0));
        // gate updates to a certain threshold OR to endpoints
        if (Math.abs(position - p) > Constants.Hardware.AXON_MIN_UPDATE_DELTA || p == 0.0 || p == 1.0) {
            position = p;
            servo.setPosition(p);
        }
    }

    /* HELPERS */

    private double applyConstrain(double degrees, ConstrainMethod constrain) {
        // bound min/max
        double min = Math.max(Constants.Hardware.AXON_MIN_DEG, params.degMin);
        double max = Math.min(params.degMax, Constants.Hardware.AXON_MAX_DEG);

        // apply constrain and return
        if     (constrain == ConstrainMethod.CLAMP) { return Helpers.clamp(degrees, min, max); } // pure clamp
        else if (constrain == ConstrainMethod.WRAP) { return Helpers.wrapAngle(degrees, min, max); } //
        else { return degrees; } // raw value
    }

    /* NESTED CLASSES */

    public static class Parameters {
        private String servoName;
        private String encoderName;
        public ConstrainMethod constrain;
        public Servo.Direction direction;
        public double gearing, offset, degMin, degMax;

        public Parameters(String servoName, String encoderName, ConstrainMethod constrain, Servo.Direction direction, double degMin, double degMax, double gearing, double offset) {
            this.servoName = servoName; this.encoderName = encoderName;
            this.constrain = constrain; this.direction = direction;
            this.gearing = gearing; this.offset = offset;
            this.degMin = degMin; this.degMax = degMax;
        }

        public Parameters(String servoName, String encoderName, ConstrainMethod constrain, Servo.Direction direction, double degMin, double degMax, double gearing) {
            this(servoName, encoderName, constrain, direction, degMin, degMax, gearing, 0.0);
        }

        public Parameters(String servoName, String encoderName, ConstrainMethod constrain, Servo.Direction direction, double degMin, double degMax) {
            this(servoName, encoderName, constrain, direction, degMin, degMax, 1.0, 0.0);
        }

        public Parameters(String servoName, String encoderName, ConstrainMethod constrain, Servo.Direction direction) {
            this(servoName, encoderName, constrain, direction, 0.0, 350.0, 1.0, 0.0);
        }

        public Parameters(String servoName, String encoderName, ConstrainMethod constrain) {
            this(servoName, encoderName, constrain, Servo.Direction.FORWARD, 0.0, 350.0, 1.0, 0.0);
        }
    }

    /* CONTROLLER CONFIGS */

    public static class PositionConfig {
        public ConstrainMethod constrain;

        public PositionConfig(ConstrainMethod constrain) { this.constrain = constrain; }
    }

    public static class VelocityConfig {
        public ConstrainMethod constrain;

        public VelocityConfig(ConstrainMethod constrain) { this.constrain = constrain; }
    }

    public static class PTPConfig {
        public ConstrainMethod constrain;

        public PTPConfig(ConstrainMethod constrain) { this.constrain = constrain; }
    }

    public static class MirrorConfig {
        public AxonSV servo;

        public MirrorConfig(AxonSV servo) { this.servo = servo; }
    }
}
