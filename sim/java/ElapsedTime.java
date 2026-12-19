package com.qualcomm.robotcore.util;

/** Simulation clock, in integer milliseconds. Never packaged on the Control Hub. */
public class ElapsedTime {
    public static int now;
    private int start = now;

    public void reset() { start = now; }
    public double milliseconds() { return now - start; }
    public double seconds() { return milliseconds() / 1000.0; }
}
