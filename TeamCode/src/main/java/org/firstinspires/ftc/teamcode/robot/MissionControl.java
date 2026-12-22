package org.firstinspires.ftc.teamcode.robot;

import androidx.annotation.RequiresPermission;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.robot.core.FieldManager;
import org.firstinspires.ftc.teamcode.robot.core.actions.essential.Action;
import org.firstinspires.ftc.teamcode.robot.Constants;
import org.firstinspires.ftc.teamcode.robot.core.actions.essential.Actions;
import org.firstinspires.ftc.teamcode.robot.core.actions.essential.LambdaAction;
import org.firstinspires.ftc.teamcode.robot.core.control.filters.LowPassFilter;
import org.firstinspires.ftc.teamcode.robot.core.math.Helpers;
import org.firstinspires.ftc.teamcode.robot.utils.Timer;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.concurrent.TimeUnit;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

public class MissionControl {
    private static MissionControl instance;
    private final ArrayList<Task> tasks = new ArrayList<>();
    private final ArrayList<Readout> readouts = new ArrayList<>();
    private Task active;

    // --- SHARED VARIABLES ---
    private Follower follower;
    private HardwareMap hardwareMap;
    private FieldManager field;

    // dt
    private long resetTimestamp, dt;
    private long lastTime = -1;
    // voltage
    private LowPassFilter batteryVoltageFilter = new LowPassFilter(Constants.MissionControl.VOLTAGE_FILTER_PARAMS);
    private VoltageSensor battery; // battery requires voltage sensor and so will be done once available
    private Readout<Double> voltage = new Readout<>("voltage", 12.0, Constants.MissionControl.VOLTAGE_REQUIRED_STALENESS, true);

    /* CONSTRUCTORS */

    private MissionControl() { /* needless constructor, but restricts access */ }


    /* GETTERS & SETTERS */

    public Task active() { return active; }
    public ArrayList<Task> tasks() { return tasks; }

    /* objects */
    public HardwareMap hardwareMap() { return hardwareMap; } // getter
    public void hardwareMap(HardwareMap h) { hardwareMap = h; } // setter

    public FieldManager field() { return field; }
    public void field(FieldManager.Alliance alliance) { field = new FieldManager(alliance); }

    public Pose goal() { return field.goal(); }
    public FieldManager.Alliance alliance() { return field.alliance(); }

    /* readouts */
    public double voltage() { return voltage.get(); }


    /* INTRINSIC VARIABLES */

    public long time() { return System.nanoTime() - resetTimestamp; }
    public double dt() { return dt / 1e9; } // default to seconds
    public long dtMillis() { return TimeUnit.NANOSECONDS.toMillis(dt); }
    public long dtNano() { return dt; }



    /* FUNCTIONAL METHODS */

    public Task bind(String name, Task task) { tasks.add(task); return task; }
    public Task bind(String name, Action action) { Task task = new Task(name, action); tasks.add(task); return task; }
    public Task bind(String name, Runnable runnable) {
        Task task = new Task(name, Actions.make(runnable)); tasks.add(task); return task;
    }

    public Follower follower() { // getter/maker
        if (follower == null) follower = new Follower(
                new PinpointLocalizer(hardwareMap, Constants.Pedro.pinpoint),
                new Mecanum(hardwareMap, Constants.Pedro.drivetrain),
                new Foresight(Constants.Pedro.foresight)
        );
        return follower;
    }

    public void reset() {
        resetTimestamp = System.nanoTime();
        // extend to readouts
        for (Readout<?> readout : readouts) { readout.reset(); }
    }

    // to be called once in the OpMode loop
    public void tick() {
        // COMPUTE DT
        long time = System.nanoTime();
        dt = (lastTime < 0L) ? Constants.MissionControl.MIN_DT : time - lastTime;
        // clamp to safe ranges (prevents extreme updates)
        dt = Helpers.clamp(dt, Constants.MissionControl.MIN_DT, Constants.MissionControl.MAX_DT);

        /* INSTANTIATE DEFERRED READOUTS */

        if (hardwareMap != null && voltage.deferred()) {
            // access voltage sensor independent of its config name
            battery = hardwareMap.voltageSensor.iterator().next();
            // create nested suppliers
            Supplier<Double> bv = battery::getVoltage;
            voltage.bind(() -> batteryVoltageFilter.apply(bv.get()));
        }

        /* UPDATE READOUTS */
        for (Readout<?> readout : readouts) { readout.attemptRefresh(); }

        /* EXECUTE TASKS IN PARALLEL */
        for (Task task : tasks) { task.run(); }
        // conditionally remove
        tasks.removeIf(e -> e.completed() && e.ephemeral);
    }

    public HashMap<String, Double> runtimeReport() {
        // place all runtimes in a hashmap
        HashMap<String, Double> report = new HashMap<>();
        HashMap<String, Integer> overlappingIndices = new HashMap<>();
        // readouts first
        for (Readout<?> readout : readouts) {
            // increment name in indices
            overlappingIndices.put(readout.name, overlappingIndices.getOrDefault(readout.name, -1) + 1);
            report.put(readout.name + overlappingIndices.get(readout.name).toString(), readout.runtime);
        }
        // readouts first
        for (Task task : tasks) {
            // increment name in indices
            overlappingIndices.put(task.name, overlappingIndices.getOrDefault(task.name, -1) + 1);
            report.put(task.name + overlappingIndices.get(task.name).toString(), task.runtime);
        }

        return runtimeReport;
    }

    /* FACTORY */

    public static MissionControl instance() {
        // instantiate if null else return shared instance
        // only one instance of the class can exist
        if (instance == null) { instance = new MissionControl(); }
        return instance;
    }

    /* NESTED CLASSES */

    public class Readout<T> {
        private final String name;
        private Supplier<T> supplier;
        private final T fallback;
        private final BooleanSupplier refreshCondition;
        private final boolean persistent;

        // timer for staleness-based pulls
        private final Timer timer;
        private T value;
        private boolean deferred = false; // assume a supplier is given---otherwise, reset

        // execution runtime tracking
        private final LowPassFilter runtimeFilter = new LowPassFilter(Constants.MissionControl.RUNTIME_FILTER_PARAMETERS);
        private double runtime = 0.0;

        /* RAW CONSTRUCTORS */

        public Readout(String name, Supplier<T> supplier, T fallback, BooleanSupplier condition, Timer timer, boolean persistent) {
            this.name = name; this.supplier = supplier; this.fallback = fallback; this.refreshCondition = condition; this.timer = timer; this.persistent = persistent;
            reset();
            // add readout to bulk list to be updated/reset
            readouts.add(this);
        }

        public Readout(String name, Supplier<T> supplier, T fallback, BooleanSupplier condition, boolean persistent) {
            this(name, supplier, fallback, condition, new Timer(), persistent);
        }

        public Readout(String name, Supplier<T> supplier, T fallback, BooleanSupplier condition) {
            this(name, supplier, fallback, condition, new Timer(), false);
        }

        public Readout(String name, Supplier<T> supplier, T fallback) {
            this(name, supplier, fallback, () -> true, new Timer(), false);
        }

        /* STALENESS-BASED CONSTRUCTORS */

        // special constructor---bind "millis" staleness to timer
        public Readout(String name, Supplier<T> supplier, T fallback, long millis, Timer timer, boolean persistent) {
            this(name, supplier, fallback, () -> timer.millis() >= millis, timer, persistent);
        }

        public Readout(String name, Supplier<T> supplier, T fallback, long millis, boolean persistent) {
            this(name, supplier, fallback, millis, new Timer(), persistent);
        }

        public Readout(String name, Supplier<T> supplier, T fallback, long millis) {
            this(name, supplier, fallback, millis, false);
        }

        /* DEFERRED SUPPLIER CONSTRUCTORS */

        public Readout(String name, T fallback, BooleanSupplier condition, Timer timer, boolean persistent) {
            this(name, () -> null, fallback, condition, timer, persistent);
            deferred = true;
        }

        public Readout(String name, T fallback, BooleanSupplier condition, boolean persistent) {
            this(name, fallback, condition, new Timer(), persistent);
        }

        public Readout(String name, T fallback, BooleanSupplier condition) {
            this(name, () -> null, fallback, condition, new Timer(), false);
        }

        // special constructor---bind "millis" staleness to timer
        public Readout(String name, T fallback, long millis, Timer timer, boolean persistent) {
            this(name, fallback, () -> timer.millis() >= millis, timer, persistent);
        }

        public Readout(String name, T fallback, long millis, boolean persistent) {
            this(name, fallback, millis, new Timer(), persistent);
        }

        public Readout(String name, T fallback, long millis) {
            this(name, fallback, millis, false);
        }

        /* GETTERS & SETTERS */

        public T get() { return value; }
        public long staleness() { return timer.millis(); }
        public boolean deferred() { return deferred; }

        public void bind(Supplier<T> supplier) {
            if (!deferred) throw new IllegalStateException("Can not bind a new supplier to readout; a supplier is already present.");
            // if possible, set supplier and mark as not deferred
            this.supplier = supplier;
            deferred = false;
        }

        /* FUNCTIONAL METHODS */

        public void reset() {
            timer.reset();
            // conditionally reset the stored value to the fallback
            // keep persistent values
            if (persistent && value != null) { return; }
            // default to fallback
            value = fallback;
            attemptRefresh();
        }

        public void attemptRefresh() {
            // pull the most recent value
            if (refreshCondition.getAsBoolean() && !deferred) {
                // hold output value as an intermediate before pushing to true value
                double t = timer.seconds();
                T intermediate = supplier.get();
                runtime = runtimeFilter.apply(timer.seconds() - t);
                // reset value only if output is nonnull
                if (intermediate != null) {
                    value = intermediate;
                    timer.reset(); // reset timer for staleness conditions
                }
            }
        }
    }

    public static class Task {
        private final String name;
        private final Action action; // underlying action to execute
        private final boolean ephemeral;

        // execution runtime tracking
        private Timer timer;
        private LowPassFilter runtimeFilter = new LowPassFilter(Constants.MissionControl.RUNTIME_FILTER_PARAMETERS);
        private double runtime = 0.0;

        public enum ResetBehavior { DELETE, CLEAR, NONE }
        private ResetBehavior onReset;

        /* CONSTRUCTORS */

        public Task(String name, Action action, ResetBehavior onReset, boolean ephemeral) {
            this.name = name; this.action = action; this.onReset = onReset; this.ephemeral = ephemeral;
        }
        public Task(String name, Action action, ResetBehavior onReset) { this(name, action, onReset, false); }
        public Task(String name, Action action) { this(name, action, ResetBehavior.DELETE, false); }

        public Task(String name, Runnable runnable, double latencySec, ResetBehavior onReset, boolean ephemeral) {
            this(name, Actions.periodic(runnable, latencySec), onReset, ephemeral);
        }
        public Task(String name, Runnable runnable, double latencySec, ResetBehavior resetBehavior) { this(name, runnable, latencySec, resetBehavior, false); }
        public Task(String name, Runnable runnable, double latencySec) { this(name, runnable, latencySec, ResetBehavior.DELETE, false); }

        public Task(String name, Runnable runnable, ResetBehavior onReset, boolean ephemeral) {
            this(name, Actions.make(runnable), onReset, ephemeral);
        }
        public Task(String name, Runnable runnable, ResetBehavior onReset) { this(name, runnable, onReset, false); }
        public Task(String name, Runnable runnable) { this(name, runnable, ResetBehavior.DELETE, false); }

        /* GETTERS */

        public double runtime() { return runtime; } // seconds
        public boolean completed() { return action.completed(); }

        /* FUNCTIONAL METHODS---INTERNALS */

        private void run() {
            double t = timer.seconds();

            /* execute action */
            if (action.completed()) { action.start(); }
            action.update();
        }
    }
}
