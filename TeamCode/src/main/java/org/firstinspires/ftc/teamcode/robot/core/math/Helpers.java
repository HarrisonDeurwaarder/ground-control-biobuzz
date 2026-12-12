package org.firstinspires.ftc.teamcode.robot.core.math;

public class Helpers {
    private Helpers() {
        throw new AssertionError("No instances");
    }

    // trig for degrees wrappers
    public static double sin(double degrees) { return Math.sin(degrees * Math.PI / 180.0); }
    public static double cos(double degrees) { return Math.cos(degrees * Math.PI / 180.0); }
    public static double tan(double degrees) { return Math.tan(degrees * Math.PI / 180.0); }

    public static double wrap(double value, double lower, double upper) {
        // resolve
        // convert to range space, floor, then multiply back out
        double range = upper - lower;
        return value - range * Math.floor((value - lower) / range);
    }

    public static int wrap(int value, int lower, int upper) {
        // resolve
        // convert to range space, floor, then multiply back out
        int range = upper - lower;
        return lower + Math.floorMod(value - lower, range);
    }

    public static long wrap(long value, long lower, long upper) {
        // resolve
        // convert to range space, floor, then multiply back out
        long range = upper - lower;
        return lower + Math.floorMod(value - lower, range);
    }

    public static double clamp(double value, double lower, double upper) {
        return Math.max(lower, Math.min(value, upper));
    }

    public static int clamp(int value, int lower, int upper) {
        return Math.max(lower, Math.min(value, upper));
    }

    public static long clamp(long value, long lower, long upper) {
        return Math.max(lower, Math.min(value, upper));
    }

    public static double snap(double value, double a, double b) {
        double da = Math.abs(value - a), db = Math.abs(value - b);
        return (db > da) ? a : b;
    }

    public static int snap(int value, int a, int b) {
        int da = Math.abs(value - a), db = Math.abs(value - b);
        return (db > da) ? a : b;
    }

    public static long snap(long value, long a, long b) {
        long da = Math.abs(value - a), db = Math.abs(value - b);
        return (db > da) ? a : b;
    }

    public static double wrapAngle(double degrees, double a, double b) {
        // performs a wrap around a full rotation, then snaps to the nearest endpoint if out of bounds
        double d = degrees % 360;
        // return unmodified if angle is in range
        if (a <= d && d <= b) return d;
        // else, compute respective distances and clamp to the nearest
        double da = angularDistance(d, a), db = angularDistance(d, b);
        return (db > da) ? a : b;
    }

    public static boolean between(double value, double min, double max) { return min <= value && value <= max; }
    public static boolean between(int value, int min, int max)          { return min <= value && value <= max; }
    public static boolean between(long value, long min, long max)       { return min <= value && value <= max; }

    /* HELPER METHODS */

    private static double angularDistance(double a, double b) {
        double d = (a - b) % 360;
        return Math.min(d, 360.0 - d);
    }
}
