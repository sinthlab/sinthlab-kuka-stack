package com.kuka.sim;
import java.util.*;
/** Scriptable stand-ins for the arm, FRI and SmartPad, for the keep-alive harness. */
public class Sim {
    public interface Step { void run() throws Exception; }
    public static double[] jointsRad = new double[7];
    public static final List<String> events = new ArrayList<String>();
    public static Runnable onEvent = null;        // called after each event is recorded (the harness snapshots)
    public static Step await = null;              // FRISession.await
    public static Runnable hold = null;           // the overlay hold (Frame.move of positionHold)
    public static double[] commandedRad = null;   // LBR.getCommandedJointPosition; null = the measured joints
    public static boolean commandedFails = false; // LBR.getCommandedJointPosition throws
    public static String mode = "AUT";            // the operating mode (getSafetyState().getOperationMode())
    public static Runnable moving = null;         // run inside LBR.move, before the arm reaches the target
    public static void event(String e) { events.add(e); if (onEvent != null) onEvent.run(); }
    public static double[] deg(double[] rad) { double[] d = new double[rad.length]; for (int i = 0; i < d.length; i++) d[i] = Math.round(Math.toDegrees(rad[i]) * 10) / 10.0; return d; }
}
