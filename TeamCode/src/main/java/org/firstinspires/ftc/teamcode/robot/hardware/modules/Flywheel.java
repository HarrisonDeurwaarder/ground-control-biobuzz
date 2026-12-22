package org.firstinspires.ftc.teamcode.robot.hardware.modules;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Const;
import org.firstinspires.ftc.teamcode.robot.Constants;
import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.core.control.controllers.PID;
import org.firstinspires.ftc.teamcode.robot.core.control.filters.Hysteresis;
import org.firstinspires.ftc.teamcode.robot.core.models.LinearInterpolation;
import org.firstinspires.ftc.teamcode.robot.hardware.devices.Motor;
import org.firstinspires.ftc.teamcode.robot.utils.Timer;

public class Flywheel {
    private Parameters params;
    private Motor motor1;
    private Motor motor2;

    private ShotDetectionConfig shotCfg;
    private Hysteresis hysteresis;

    private MissionControl misCtrl = MissionControl.instance();

    public enum State { IDLE, FIXED, TRACK, STOP }
    private State state;

    private enum PIDType { FINE, COARSE }
    private PIDType currentPid = PIDType.COARSE;

    private double vt;
    private double lastOmega;
    private boolean shotDetected;
    private Timer detectionTimer;

    private static final Motor.VelocityConfig NULL_CONTROLLER = new Motor.VelocityConfig(new PID.Gains(0.0, 0.0, 0.0));

    /* CONSTRUCTORS */

    public Flywheel(Parameters parameters, boolean autoBind) {
        params = parameters;
        // instantiate devices
        motor1 = new Motor(params.motor1Params, false);
        motor2 = new Motor(params.motor2Params, false);
        // set to nonresponsive controller
        motor1.controller(NULL_CONTROLLER); motor2.controller(NULL_CONTROLLER);

        state(State.IDLE);

        // technically, no shots can be detected for the first millis of instantiation, but nobody cares :)
        detectionTimer = new Timer();
        detectionTimer.reset();

        // conditionally bind instance to a MissionControl Task
        if (autoBind) misCtrl.bind(this::update);
    }

    public Flywheel(Parameters parameters) { this(parameters, true); }

    /* GETTERS & SETTERS */

    public State state() { return state; }
    public void state(State state) { this.state = state; }

    public double velocity() { return (motor1.velocity() + motor2.velocity()) / 2.0; }

    public Motor motor1() { return motor1; }
    public Motor motor2() { return motor2; }
    public Hysteresis hysteresis() { return hysteresis; }
    public double target() { return vt; }

    public boolean ready() { return errorRatio() <= params.readyTol; }

    public boolean shot() {
        // return the LAST reading
        boolean t = shotDetected;
        // must be accessed in lockout, else detection will resume as normal
        // once accessed, the value will reset
        shotDetected = false;
        return t;
    }

    /* FUNCTIONAL METHODS */

    public void update() {
        /* set proper pid config */
        PIDType canPid = (errorRatio() <= params.fineTol) ? PIDType.FINE : PIDType.COARSE;
        // change config only on switch
        if (canPid != currentPid) {
            Motor.VelocityConfig cfg = (canPid == PIDType.FINE) ? params.fineCfg : params.coarseCfg;
            motor1.controller(cfg); motor2.controller(cfg);
        }

        /* execute tracking */
        if (state == State.FIXED) {
            vt = params.fixedVel;
            // push to both motors
            motor1.velocity(params.fixedVel); motor2.velocity(params.fixedVel);
        }
        else if (state == State.TRACK) {
            // pull poses and compute distance
            Pose robot = misCtrl.follower().pose();
            Pose goal = misCtrl.goal();
            double d = robot.distance(goal);
            // fetch output from lin interp model
            vt = params.velInterp.infer(d);
            // pass as command in VELOCITY mode
            motor1.velocity(vt); motor2.velocity(vt);
        }
        else if (state == State.STOP) {
            // race to brake
            vt = 0.0;
            motor1.velocity(0.0); motor2.velocity(0.0);
        }
        else { // IDLE
            vt = velocity();
            motor1.idle(); motor2.idle();
        }

        /* run shot predictor */
        // only predict out of lockout
        if (shotCfg != null && detectionTimer.millis() >= shotCfg.lockoutDuration) { predictShot(); }
        // reset timer on detection
        if (shotDetected) detectionTimer.reset();

        // save last angular velocity for shot calculations
        lastOmega = velocity();

        motor1.update(); motor2.update();
    }

    public void shotDetector(ShotDetectionConfig config) {
        shotCfg = config;
        hysteresis = new Hysteresis(shotCfg.hysteresisParams);
    }

    /* HELPER METHODS */

    private double errorRatio() { return Math.abs(1.0 - vt / velocity()); }

    private void predictShot() {
        // aggregate values
        double t = (motor1.torque() + motor2.torque()) / 2.0;
        double w = velocity() * 2.0 * Math.PI / 60.0; // convert RPM -> SI units (rad/sec)
        double dOmegaExpected = t / shotCfg.rotationalInertia - w * shotCfg.frictionCoef / shotCfg.rotationalInertia;
        // compute disturbances derived from difference in the model and actual
        // convert velocity measurement to SI units
        double disturbance = w - (lastOmega + dOmegaExpected * misCtrl.dt());

        // run prediction through hysteresis
        shotDetected = hysteresis.calculate(disturbance, w * shotCfg.enterRatio, w * shotCfg.exitRatio); // in SI units
    }

    /* NESTED CLASSES */

    public static class Parameters {
        public Motor.Parameters motor1Params, motor2Params;
        public LinearInterpolation velInterp;
        public double fixedVel, readyTol, fineTol;
        public Motor.VelocityConfig fineCfg, coarseCfg;

        /* CONSTRUCTORS */

        public Parameters(
                Motor.Parameters motor1Parameters,
                Motor.Parameters motor2Parameters,
                double fixedRpm,
                LinearInterpolation velocityInterpolation,
                double readyTolerance,
                double fineTolerance,
                Motor.VelocityConfig fineConfig,
                Motor.VelocityConfig coarseConfig
            ) {
            motor1Params = motor1Parameters;   motor2Params = motor2Parameters;
            velInterp = velocityInterpolation; fixedVel = fixedRpm;
            readyTol = readyTolerance; fineTol = fineTolerance;
            fineCfg = fineConfig; coarseCfg = coarseConfig;
        }
    }

    public static class ShotDetectionConfig {
        public Hysteresis.Parameters hysteresisParams;
        public double enterRatio, exitRatio, rotationalInertia, frictionCoef;
        public long lockoutDuration;

        public ShotDetectionConfig(Hysteresis.Parameters hysteresisParameters, double enterRatio, double exitRatio, long lockoutDuration, double rotationalInertia, double frictionCoefficient) {
            hysteresisParams = hysteresisParameters;
            this.enterRatio = enterRatio; this.exitRatio = exitRatio;
            this.lockoutDuration = lockoutDuration;
            this.rotationalInertia = rotationalInertia; frictionCoef = frictionCoefficient;
        }
    }
}
