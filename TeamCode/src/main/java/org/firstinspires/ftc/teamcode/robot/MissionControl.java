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
    private Readout<Double> voltage = new Readout<>(12.0, Constants.MissionControl.VOLTAGE_REQUIRED_STALENESS, true);

    public enum ResetBehavior { DELETE, CLEAR, NONE }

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

    public long time() { return resetTimestamp; }
    public double dt() { return dt / 1e9; } // default to seconds
    public long dtMillis() { return TimeUnit.NANOSECONDS.toMillis(dt); }
    public long dtNano() { return dt; }



    /* FUNCTIONAL METHODS */

    public Task bind(Task task) { tasks.add(task); return task; }
    public Task bind(Action action) { Task task = new Task(action); tasks.add(task); return task; }
    public Task bind(Runnable runnable) {
        Task task = new Task(Actions.make(runnable)); tasks.add(task); return task;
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
        private Supplier<T> supplier;
        private final T fallback;
        private final BooleanSupplier refreshCondition;
        private final boolean persistent;

        // timer for staleness-based pulls
        private final Timer timer;
        private T value;
        private boolean deferred = false; // assume a supplier is given---otherwise, reset

        /* RAW CONSTRUCTORS */

        public Readout(Supplier<T> supplier, T fallback, BooleanSupplier condition, Timer timer, boolean persistent) {
            this.supplier = supplier; this.fallback = fallback; this.refreshCondition = condition; this.timer = timer; this.persistent = persistent;
            reset();
            // add readout to bulk list to be updated/reset
            readouts.add(this);
        }

        public Readout(Supplier<T> supplier, T fallback, BooleanSupplier condition, boolean persistent) {
            this(supplier, fallback, condition, new Timer(), persistent);
        }

        public Readout(Supplier<T> supplier, T fallback, BooleanSupplier condition) {
            this(supplier, fallback, condition, new Timer(), false);
        }

        public Readout(Supplier<T> supplier, T fallback) {
            this(supplier, fallback, () -> true, new Timer(), false);
        }

        /* STALENESS-BASED CONSTRUCTORS */

        // special constructor---bind "millis" staleness to timer
        public Readout(Supplier<T> supplier, T fallback, long millis, Timer timer, boolean persistent) {
            this(supplier, fallback, () -> timer.millis() >= millis, timer, persistent);
        }

        public Readout(Supplier<T> supplier, T fallback, long millis, boolean persistent) {
            this(supplier, fallback, millis, new Timer(), persistent);
        }

        public Readout(Supplier<T> supplier, T fallback, long millis) {
            this(supplier, fallback, millis, false);
        }

        /* DEFERRED SUPPLIER CONSTRUCTORS */

        public Readout(T fallback, BooleanSupplier condition, Timer timer, boolean persistent) {
            this(() -> null, fallback, condition, timer, persistent);
            deferred = true;
        }

        public Readout(T fallback, BooleanSupplier condition, boolean persistent) {
            this(fallback, condition, new Timer(), persistent);
        }

        public Readout(T fallback, BooleanSupplier condition) {
            this(() -> null, fallback, condition, new Timer(), false);
        }

        // special constructor---bind "millis" staleness to timer
        public Readout(T fallback, long millis, Timer timer, boolean persistent) {
            this(fallback, () -> timer.millis() >= millis, timer, persistent);
        }

        public Readout(T fallback, long millis, boolean persistent) {
            this(fallback, millis, new Timer(), persistent);
        }

        public Readout(T fallback, long millis) {
            this(fallback, millis, false);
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
                T intermediate = supplier.get();
                // reset value only if output is nonnull
                if (intermediate != null) {
                    value = intermediate;
                    timer.reset(); // reset timer for staleness conditions
                }
            }
        }
    }

    public static class Task {
        private final Action action; // underlying action to execute
        private ResetBehavior onReset;

        /* CONSTRUCTORS */

        public Task(Action action, ResetBehavior onReset) {
            this.action = action; this.onReset = onReset;
        }
        public Task(Action action) { this(action, ResetBehavior.DELETE); }
        public Task(Runnable runnable, double latencySec, ResetBehavior onReset) {
            this.action = Actions.periodic(runnable, latencySec); this.onReset = onReset;
        }
        public Task(Runnable runnable, double latencySec) { this(runnable, latencySec, ResetBehavior.DELETE); }
        public Task(Runnable runnable, ResetBehavior onReset) {
            this.action = Actions.make(runnable); this.onReset = onReset;
        }
        public Task(Runnable runnable) { this(runnable, ResetBehavior.DELETE); }
    }
}
