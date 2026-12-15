package com.kuka.sim;
import java.util.*;
/** Scriptable stand-ins for the arm, FRI and SmartPad, for the keep-alive harness. */
public class Sim {
    public interface Step { void run() throws Exception; }
    public static double[] jointsRad = new double[7];
    public static final List<String> events = Collections.synchronizedList(new ArrayList<String>());
    public static Runnable onEvent = null;        // called after each event is recorded (the harness snapshots)
    public static Step await = null;              // FRISession.await
    public static Runnable hold = null;           // the overlay hold (Frame.moveAsync of positionHold), on its own thread
    public static volatile boolean cancelled = false;   // the hold's container was cancelled (Sim.hold looks)
    public static RuntimeException moveAsyncFails = null;   // Frame.moveAsync throws it
    public static com.kuka.roboticsAPI.motionModel.IErrorHandler errorHandler = null;   // registerMoveAsyncErrorHandler
    public static volatile boolean appEnded = false;    // a moveAsync error ended the app (no handler, or not Ignore)
    public static volatile boolean offPath = false;     // getRecovery().isRecoveryRequired()
    public static boolean recoveryFails = false;        // ... throws
    public static double[] commandedRad = null;   // LBR.getCommandedJointPosition; null = the measured joints
    public static boolean commandedFails = false; // LBR.getCommandedJointPosition throws
    public static String mode = "AUT";            // the operating mode (getSafetyState().getOperationMode())
    public static Runnable moving = null;         // run inside LBR.move, before the arm reaches the target
    public static void event(String e) { events.add(e); if (onEvent != null) onEvent.run(); }
    public static double[] deg(double[] rad) { double[] d = new double[rad.length]; for (int i = 0; i < d.length; i++) d[i] = Math.round(Math.toDegrees(rad[i]) * 10) / 10.0; return d; }
}
