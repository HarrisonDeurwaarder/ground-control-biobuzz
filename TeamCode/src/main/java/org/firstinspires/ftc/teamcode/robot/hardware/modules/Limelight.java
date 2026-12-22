package org.firstinspires.ftc.teamcode.robot.hardware.modules;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.hardware.devices.AxonSV;

public class Limelight {
    private Parameters params;
    private Limelight3A limelight;
    private AxonSV servo;

    public enum State { OBJECT, HIVE }
    private State state;

    private MissionControl misCtrl = MissionControl.instance();

    /* CONSTRUCTORS */

    public Limelight(Parameters parameters, boolean autoBind) {
        params = parameters;
        // instantiate devices
        limelight = misCtrl.hardwareMap().get(Limelight3A.class, params.limelightName);
        servo = new AxonSV(params.servoParams, false);

        limelight.setPollRateHz(parameters.hz);
        limelight.start();

        // conditionally bind instance to a MissionControl Task
        if (autoBind) misCtrl.bind(this::update);
    }

    public Limelight(Parameters parameters) { this(parameters, true); }

    /* GETTERS */

    public State state() { return state; }

    public LLResult result() { return limelight.getLatestResult(); }
    public boolean valid() { return result().isValid(); }

    public Limelight3A limelight() { return limelight; }

    /* FUNCTIONAL METHODS */

    public void state(State state) {
        if (this.state == state) return; // exit on no change
        this.state = state;

        // switch pipeline & change servo angle
        if (state == State.OBJECT) {
            limelight.pipelineSwitch(params.objectIdx);
            servo.position(params.objectDeg);
        } else if (state == State.HIVE) {
            limelight.pipelineSwitch(params.hiveIdx);
            servo.position(params.hiveDeg);
        }
    }

    public void update() { servo.update(); }

    /* NESTED CLASSES */

    public static class Parameters {
        public String limelightName;
        public AxonSV.Parameters servoParams;
        public double objectDeg, hiveDeg;
        public int objectIdx, hiveIdx, hz;

        public Parameters(String limelightName, AxonSV.Parameters servoParameters, double objectDegrees, double hiveDegrees, int objectPipelineIndex, int hivePipelineIndex, int hz) {
            this.limelightName = limelightName; servoParams = servoParameters;
            objectDeg = objectDegrees; hiveDeg = hiveDegrees;
            objectIdx = objectPipelineIndex; hiveIdx = hivePipelineIndex; this.hz = hz;
        }
    }
}
