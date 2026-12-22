package org.firstinspires.ftc.teamcode.robot.hardware.devices;

import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.robot.Constants;
import org.firstinspires.ftc.teamcode.robot.MissionControl;
import org.firstinspires.ftc.teamcode.robot.core.control.filters.Debouncer;

public class BeamBreak {
    private Parameters params;
    private DigitalChannel beam;
    private Debouncer debouncer;

    private boolean usingDebouncer;
    private boolean lastMeas, meas;
    private MissionControl.Readout<Boolean> measurement;
    private boolean autoUpdate;

    private MissionControl misCtrl = MissionControl.instance();

    /* CONSTRUCTORS */

    public BeamBreak(Parameters parameters, boolean autoBind) {
        params = parameters;
        // map the digital receiver
        // the transceiver needs no mapping---it emits a constant beam when powered
        beam = misCtrl.hardwareMap().get(DigitalChannel.class, params.receiverName);
        // the beam (receiver) takes input
        beam.setMode(DigitalChannel.Mode.INPUT);
        lastMeas = !params.brokenState; meas = lastMeas;

        // instantiate the debouncer
        usingDebouncer = parameters.debouncerParams != null;
        if (parameters.debouncerParams != null) debouncer = new Debouncer(parameters.debouncerParams);

        if (autoBind) measurement = misCtrl.new Readout<>(
            "beambreak",
            this::read,
            !params.brokenState,
            Constants.Hardware.BEAMBREAK_UPDATE_PERIOD,
            false
        );
    }

    public BeamBreak(Parameters parameters) { this(parameters, true); }

    /* GETTERS */

    public boolean read() {
        boolean out = beam.getState() == params.brokenState;
        // conditionally run through a debouncer
        if (usingDebouncer) out = debouncer.calculate(out);

        // update edge-detection tracker
        lastMeas = meas;
        meas = out;

        return meas;
    }

    public boolean broken() {
        if (autoUpdate) return measurement.get();
        return read();
    }

    public boolean changed() { return lastMeas != meas; }

    /* NESTED CLASSES */

    public static class Parameters {
        public String transmitterName, receiverName;
        public Debouncer.Parameters debouncerParams;
        public boolean brokenState;

        public Parameters(String transmitterName, String receiverName, Debouncer.Parameters debouncerParameters, boolean brokenState) {
            this.transmitterName = transmitterName; this.receiverName = receiverName; debouncerParams = debouncerParameters; this.brokenState = brokenState;
        }

        public Parameters(String transmitterName, String receiverName, Debouncer.Parameters debouncerParameters) {
            this(transmitterName, receiverName, debouncerParameters, true);
        }

        public Parameters(String transmitterName, String receiverName, boolean brokenState) {
            this(transmitterName, receiverName, null, brokenState);
        }

        public Parameters(String transmitterName, String receiverName) {
            this(transmitterName, receiverName, null, true);
        }
    }
}
