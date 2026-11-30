package org.firstinspires.ftc.teamcode.robot.core.control.controllers;


public class PID {
    /*
    * Kp = Coefficient of the proportional response to error (i.e. if error is high, increase power to compensate)
    * Ki = Coefficient of steady-state compensation (this is best understood with a longer explanation; if desired, look it up)
    * Kd = Coefficient of damping; if the change in proportional response is too high, it weakens it to prevent oscillation
    * Kf = Feedforward coefficient; scales the output based on the raw setpoint magnitude (if higher setpoints will require more force); should NOT be used for position-based systems
    * Ks = Static constant; applies a constant small power to overcome friction and increase the snappiness of commands
    */
    public Gains gains;
    public double lastMeasurement, lastTimestamp, integral, dFilter, setpoint = 0.0;
    public double staticTolerance = 1.0;
    public double tauD            = 0.0;
    public double clampI          = Integer.MAX_VALUE;
    public double IZone           = Integer.MAX_VALUE;
    private boolean first = true; // first flag to prevent exploding derivative values

    public void setStaticTolerance(double staticTolerance) { this.staticTolerance = staticTolerance; }

    public void setTauD(double tauD) { this.tauD = tauD; }

    public void setClampI(double clampI) { this.clampI = clampI; }

    public void setIZone(double IZone) { this.IZone = IZone; }

    public PID(Gains gains) {
        this.gains = gains;
        init(staticTolerance, tauD, clampI, IZone);
    }

    private void init(double staticTolerance, double tauD, double clampI, double IZone) {
        setStaticTolerance(staticTolerance);
        setTauD(tauD);
        setClampI(clampI);
        setIZone(IZone);
    }

    public void reset() {
        first = true;
        // reset running quantities
        lastMeasurement = 0.0;
        integral = 0.0;
        dFilter = 0.0;
    }

    public void changeSetpoint(double setpoint) {
        this.setpoint = setpoint;
    }

    public double compute(double measurement, double feedforward) {
        double deltaTime = timestamp - lastTimestamp;
        lastTimestamp = timestamp;
        // clip dt
        if (deltaTime <= 1e-6) deltaTime = 1e-6;

        // compute terms
        double error = setpoint - measurement;
        // only compute proportional term on first iteration
        if (first) {
            first = false;
            return gains.Kp * error;
        }

        // clamp integral
        integral += Math.min(Math.max(-clampI, error * deltaTime), clampI);
        // zero if within tolerance
        if (Math.abs(error) <= IZone) { integral = 0.0; }

        // compute and apply a filter
        double derivative = -(measurement - lastMeasurement) / deltaTime;
        dFilter += (derivative - dFilter) * deltaTime / (tauD + deltaTime);

        // smooth static term
        double static_ = Math.tanh(error);

        lastMeasurement = measurement;

        return gains.Kp * error + gains.Ki * integral + gains.Kd * derivative + gains.Kf * feedforward + gains.Ks * static_;
    }

    public double compute(double measurement) {
        return compute(measurement, measurement);
    }

    // term gains
    public static class Gains {
        public double Kp, Ki, Kd, Kf, Ks;
        public Gains(double Kp, double Ki, double Kd, double Kf, double Ks) {
            this.Kp = Kp; this.Ki = Ki; this.Kd = Kd; this.Kf = Kf; this.Ks = Ks;
        }

        public Gains(double Kp, double Ki, double Kd, double Kf)  {
            this(Kp, Ki, Kd, Kf, 0.0);
        }

        public Gains(double Kp, double Ki, double Kd)  {
            this(Kp, Ki, Kd, 0.0, 0.0);
        }
    }

    // additional parameters
    public static class Parameters {
        public double statTol, tauD, clampI, zoneI;

        public Parameters(double staticTolerance, double tauD, double clampI, double zoneI) {
            statTol = staticTolerance; this.tauD = tauD; this.clampI = clampI; this.zoneI = zoneI;
        }

        public Parameters() { this(1.0, 1.0, Double.MAX_VALUE, Double.MIN_VALUE); }
    }
}