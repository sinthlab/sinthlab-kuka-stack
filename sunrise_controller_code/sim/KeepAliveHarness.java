package lbr_fri_ros2;

import com.kuka.sim.Sim;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.executionModel.CommandInvalidException;
import com.kuka.roboticsAPI.uiModel.IApplicationUI;
import java.lang.reflect.*;
import java.net.*;
import java.util.*;
import java.util.concurrent.TimeoutException;

/**
 * The keep-alive logic of LbrImpedanceControlServer, run off the rig: the app's own code against stand-ins for
 * the arm, FRI and the SmartPad dialogs (stubs/, com.kuka.sim.Sim). Checks the order of what the app reports while
 * it answers a Start for the other park, the idle limit after a late answer, what it does when a run ends at the
 * other park or away from park, whether it settles onto the park after a run (SETTLE), the paused-move report,
 * a Use tapped after Cancel start, a Start at the idle limit, the route the dialogs name, and the settings
 * listener's recovery, the end of a hold the dashboard asks for (RELEASE) or an FRI error brings, and the motion pause
 * between runs (OFF THE PATH). Not a substitute for the rig: the stubs
 * only have the methods the app calls, and they behave as the README assumes the cabinet does.
 * Run by sinthlab_bringup/test/test_smartpad_app_sim.py; exit code 1 on any failed check.
 */
public class KeepAliveHarness {
    static final double[] NEG = { 0.0, -55.0, 0.0, -95.0, 0.0, 10.0, 0.0 };
    static final double[] POS = { -3.6, 45.0, -3.6, 95.0, 0.7, 90.0, -15.7 };
    static final String HEAD = "SINTHLAB_SETTINGS v1;key=maze_gen;task=Maze;period=10;ip=172.31.1.148;"
                               + "profile=Z lock 2500, X/Y 1000, rot 120;damping=0.7;elbow=30.0";
    static int failures = 0;
    static LbrImpedanceControlServer app;
    static final List<String> snaps = new ArrayList<String>();
    static final List<String> dialogs = new ArrayList<String>();
    static Deque<Object> answers = new ArrayDeque<Object>();     // Integer answers, or Runnable run before the next

    static Object get(String f) throws Exception { Field x = LbrImpedanceControlServer.class.getDeclaredField(f); x.setAccessible(true); return x.get(app); }
    static void set(String f, Object v) throws Exception { Field x = LbrImpedanceControlServer.class.getDeclaredField(f); x.setAccessible(true); x.set(app, v); }
    static Object call(String m, Object... a) throws Exception {
        for (Method x : LbrImpedanceControlServer.class.getDeclaredMethods()) {
            if (x.getName().equals(m) && x.getParameterTypes().length == a.length) {
                x.setAccessible(true);
                try { return x.invoke(app, a); } catch (InvocationTargetException e) { throw (Exception) e.getCause(); }
            }
        }
        throw new NoSuchMethodException(m);
    }
    static double[] rad(double[] d) { double[] r = new double[d.length]; for (int i = 0; i < r.length; i++) r[i] = Math.toRadians(d[i]); return r; }
    static String report() throws Exception { return (String) call("reportJson"); }
    static String field(String json, String k) { int i = json.indexOf("\"" + k + "\": "); if (i < 0) return null; String r = json.substring(i + k.length() + 4); return r.startsWith("\"") ? r.substring(1, r.indexOf('"', 1)) : r.split("[,}]")[0]; }
    static void check(boolean ok, String what) { System.out.println((ok ? "  ok   " : "  FAIL ") + what); if (!ok) failures++; }
    static void line(String tail) throws Exception { set("latest_line_", HEAD + tail); set("latest_line_ms_", System.currentTimeMillis()); }

    static void fresh(int park) throws Exception {
        app = new LbrImpedanceControlServer();
        set("lbr_", new LBR());
        set("applicationUi", (IApplicationUI) (t, text, options) -> {
            dialogs.add(text);
            Sim.event("dialog");
            while (answers.peek() instanceof Runnable) ((Runnable) answers.poll()).run();
            return (Integer) answers.poll();
        });
        call("applySelections", (Object) new int[] { 3, 0, 3, 3, 0, park });
        Sim.events.clear(); snaps.clear(); dialogs.clear(); answers.clear();
        Sim.commandedRad = null; Sim.commandedFails = false; Sim.mode = "AUT"; Sim.moving = null;
        Sim.moveAsyncFails = null; Sim.errorHandler = null; Sim.appEnded = false; Sim.offPath = false; Sim.recoveryFails = false;
        Sim.onEvent = () -> { try { String r = report(); snaps.add(Sim.events.get(Sim.events.size() - 1) + " | " + field(r, "state") + " " + field(r, "park")); } catch (Exception e) { throw new RuntimeException(e); } };
        set("idle_since_", System.currentTimeMillis());
    }

    static double[] plus(double[] a, double[] b) { double[] r = a.clone(); for (int i = 0; i < r.length; i++) r[i] += b[i]; return r; }
    static List<String> ptps() { List<String> r = new ArrayList<String>(); for (String s : snaps) if (s.startsWith("ptp")) r.add(s); return r; }

    /** The app from its start-up at `start` through one run whose end `atEnd` sets up (ROS leaves); then it ends. */
    static void oneRun(double[] start, Runnable atEnd) throws Exception {
        Sim.jointsRad = rad(start);
        final int[] m = { 0 };
        Sim.await = () -> { if (m[0]++ > 0) throw new IllegalStateException("harness: end the app"); };
        Sim.hold = () -> { atEnd.run(); throw new CommandInvalidException("client gone"); };
        try { app.run(); } catch (IllegalStateException e) { /* the harness's end */ }
    }

    /**
     * One run for the dashboard Start "r1", with `tail` on the line from shortly after the hold starts. The hold runs
     * until it is cancelled, or ends in an FRI error after `clientGoneMs`. Between runs the line is `after` (null: the
     * same). Ends at the second connection of ROS, or after 1.5 s of waiting for it.
     */
    static void releaseRun(final String tail, final long clientGoneMs, final String after) throws Exception {
        Sim.jointsRad = rad(POS);
        line(";park=elbow_pos;start=r1");
        final int[] m = { 0 };
        final long[] until = { 0 };
        Sim.await = () -> {
            if (m[0]++ == 0) return;
            if (until[0] == 0) until[0] = System.currentTimeMillis() + 1500;
            if (System.currentTimeMillis() > until[0]) throw new IllegalStateException("harness: end the app");
            Thread.sleep(20);
            throw new TimeoutException();
        };
        Sim.hold = () -> {
            try {
                Thread.sleep(100);
                line(tail);
                long t0 = System.currentTimeMillis();
                while (!Sim.cancelled) {
                    if (System.currentTimeMillis() - t0 > clientGoneMs) throw new CommandInvalidException("client gone");
                    Thread.sleep(10);
                }
                Sim.event("hold over");
            } catch (RuntimeException e) { throw e; } catch (Exception e) { throw new RuntimeException(e); }
        };
        Thread change = new Thread(() -> {                  // the launch has ended: the line no longer names r1
            try {
                while (last("fri close") < 0) Thread.sleep(10);
                Thread.sleep(600);
                Sim.event("launch over");
                if (after != null) line(after);
            } catch (Exception e) { throw new RuntimeException(e); }
        });
        change.setDaemon(true);
        change.start();
        try { app.run(); } catch (IllegalStateException e) { /* the harness's end */ }
        change.join();
    }

    static int first(String prefix) { for (int i = 0; i < snaps.size(); i++) if (snaps.get(i).startsWith(prefix)) return i; return -1; }
    static int last(String prefix) { int r = -1; for (int i = 0; i < snaps.size(); i++) if (snaps.get(i).startsWith(prefix)) r = i; return r; }

    public static void main(String[] a) throws Exception {
        // 1. Use on a Start for the other park: never "waiting" with the new park before the arm is there and FRI is open.
        System.out.println("1. Use on a Start for the other park");
        fresh(0);
        Sim.jointsRad = rad(NEG);
        call("openFri");
        line(";park=elbow_pos;start=s1");
        answers.add(0);                                     // Use
        Sim.await = () -> {};                               // ROS connects at the first await
        boolean ok = (Boolean) call("awaitRos");
        System.out.println("     " + snaps);
        int ptp = first("ptp");
        int reopen = last("fri open");
        int firstLaunchable = -1;
        for (int i = 0; i < snaps.size(); i++) if (snaps.get(i).endsWith("waiting elbow_pos")) { firstLaunchable = i; break; }
        check(ok, "ROS connects after Use");
        check(ptp >= 0 && snaps.get(ptp).startsWith("ptp [-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, -15.7]"), "one PTP straight to the elbow-positive park (no zero)");
        check(first("ptp") == last("ptp"), "only one PTP");
        check(first("fri close") >= 0 && first("fri close") < ptp, "FRI closed before the PTP");
        check(snaps.get(first("fri close")).endsWith("parking elbow_pos"), "the report says parking as soon as it shows the new park");
        check(snaps.get(ptp).endsWith("parking elbow_pos"), "parking during the PTP");
        check(reopen > ptp, "FRI opens again after the PTP");
        check(firstLaunchable > reopen, "\"waiting\" with the new park only after FRI is open again (start_gate cannot launch earlier)");
        check("use".equals(((String[]) get("answer_"))[1]), "answered use");

        // 2. The idle limit after a late answer: the dialog counts as activity.
        System.out.println("2. Idle limit after a late Use / Keep current");
        fresh(0);
        Sim.jointsRad = rad(NEG);
        long limit = (Long) get("IDLE_LIMIT_MS");
        set("idle_since_", System.currentTimeMillis() - limit + 300);   // the last run ended 30 min ago, nearly
        line(";park=elbow_pos;start=s2");
        answers.add((Runnable) () -> { try { Thread.sleep(600); } catch (InterruptedException e) {} });
        answers.add(1);                                     // Keep current, 0.6 s later: past the old limit
        final int[] n = { 0 };
        Sim.await = () -> { if (n[0]++ == 0) throw new TimeoutException(); };
        check((Boolean) call("awaitRos"), "still waits for ROS after an answer given at the idle limit");
        check("keep".equals(((String[]) get("answer_"))[1]), "answered keep");
        check(first("ptp") < 0, "Keep current moves nothing");

        // 3. A run that ends at the other park: hold it, never cross without a person.
        System.out.println("3. Run ends at the park other than the app's");
        fresh(1);                                           // the app holds the elbow-positive park
        Sim.jointsRad = rad(POS);
        set("settings_task_", "Maze");
        final int[] m = { 0 };
        Sim.await = () -> { if (m[0]++ > 0) throw new IllegalStateException("harness: end the app"); };
        Sim.hold = () -> { Sim.jointsRad = rad(NEG); throw new CommandInvalidException("client gone"); };   // ROS parked at elbow-
        try { app.run(); } catch (IllegalStateException e) { /* the harness's end */ }
        System.out.println("     " + snaps);
        List<String> ptps = ptps();
        check(ptps.size() == 1, "only the start-up PTP: nothing moves after a run that ended at a park (SETTLE)");
        check(last("ptp") < first("hold"), "nothing moves after the run");
        check(first("dialog") < 0, "no dialog");
        check("elbow_neg".equals(field(report(), "park")), "the report says elbow_neg");
        check("".equals(field(report(), "task")), "and names no task");

        // 4. Run ends away from park: Move to park takes the next task's park, read again after the tap.
        System.out.println("4. Move to park after a run that ended away from park");
        fresh(0);
        Sim.jointsRad = rad(NEG);
        final int[] k = { 0 };
        Sim.await = () -> { if (k[0]++ == 0) { line(";park=elbow_neg;start=r1"); return; } throw new IllegalStateException("harness: end the app"); };
        Sim.hold = () -> { Sim.jointsRad = rad(new double[] { 30, 20, 0, -60, 0, 40, 0 }); throw new CommandInvalidException("client gone"); };
        line(";park=elbow_neg;start=r1");                   // the run's own line, still sent while it stops
        answers.add((Runnable) () -> { try { line(";park=elbow_pos"); } catch (Exception e) { throw new RuntimeException(e); } });
        answers.add(0);                                     // Move to park (the dashboard is now idle on a maze task)
        answers.add(0);                                     // asked again with the new park: Move to park
        try { app.run(); } catch (IllegalStateException e) { /* the harness's end */ }
        System.out.println("     " + snaps);
        check(dialogs.size() == 2, "asked twice (the park changed while the dialog was open)");
        check(dialogs.size() == 2 && dialogs.get(0).contains("Elbow negative") && dialogs.get(1).contains("Elbow positive"),
              "first the app's own park (the run's line ignored), then the selected task's");
        List<String> p4 = new ArrayList<String>(); for (String s : snaps) if (s.startsWith("ptp")) p4.add(s);
        check(p4.size() == 3 && p4.get(1).startsWith("ptp [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]")
              && p4.get(2).startsWith("ptp [-3.6, 45.0"), "start-up PTP, then zero, then the elbow-positive park");
        check("elbow_pos".equals(field(report(), "park")), "the report says elbow_pos");

        // 5. The listener: a busy port, then a dead socket; "listening" says so and it recovers.
        System.out.println("5. The settings listener");
        fresh(0);
        DatagramSocket squatter = new DatagramSocket(30003);
        call("startSettingsListener");
        Thread.sleep(300);
        check("false".equals(field(report(), "listening")), "listening false while the port is taken");
        squatter.close();
        DatagramSocket tx = new DatagramSocket();
        byte[] d = (HEAD + ";park=elbow_neg").getBytes("US-ASCII");
        boolean heard = false;
        for (int i = 0; i < 30 && !heard; i++) { tx.send(new DatagramPacket(d, d.length, InetAddress.getLoopbackAddress(), 30003)); Thread.sleep(100); heard = "true".equals(field(report(), "listening")); }
        check(heard, "listening true once the port is free and a line arrives");
        ((DatagramSocket) get("listen_socket_")).close();   // the socket dies under the listener
        Thread.sleep(200);
        set("latest_line_ms_", 0L);
        check("false".equals(field(report(), "listening")), "listening false after the socket died");
        heard = false;
        for (int i = 0; i < 30 && !heard; i++) { tx.send(new DatagramPacket(d, d.length, InetAddress.getLoopbackAddress(), 30003)); Thread.sleep(100); heard = "true".equals(field(report(), "listening")); }
        check(heard, "the listener reopened the port by itself");
        set("listening_", false);
        call("closeListenSocket");

        // 6. SETTLE: the run ends with the arm sagged off the park. No move after the run.
        final double[] SAG = { 0.0, 3.0, 0.0, -2.0, 0.0, 1.0, 0.0 };
        System.out.println("6. Run ends with the arm sagged 3 deg off the park");
        fresh(1);
        oneRun(POS, () -> Sim.jointsRad = rad(plus(POS, SAG)));
        System.out.println("     " + snaps);
        check(ptps().size() == 1 && last("ptp") < first("hold"), "no settling PTP (it could stop for Start)");
        boolean parked = false; for (int i = first("hold"); i < snaps.size(); i++) parked |= snaps.get(i).contains("| parking");
        check(!parked, "the report never says parking after the run");
        check(first("dialog") < 0, "no dialog");
        check("waiting".equals(field(report(), "state")) || "running".equals(field(report(), "state")), "back to waiting for ROS");
        check("elbow_pos".equals(field(report(), "park")), "still holding the elbow-positive park");

        // 7. ROS stopped short of the park (4 deg on A1, the commanded pose equal to the measured one, as on the
        // cabinet once the session ends): no move either; ROS's first move of the next run parks it.
        System.out.println("7. Run ends 4 deg off the park, commanded = measured");
        fresh(1);
        oneRun(POS, () -> { Sim.jointsRad = rad(plus(POS, new double[] { 4.0, 0, 0, 0, 0, 0, 0 })); Sim.commandedRad = Sim.jointsRad; });
        check(ptps().size() == 1 && first("dialog") < 0, "no settling PTP, no dialog");

        // 8. The dashboard asks for the settling PTP every time (settle=ptp, KUKA_SMARTPAD_SETTLE).
        System.out.println("8. settle=ptp on the dashboard's line");
        fresh(1);
        line(";park=elbow_pos;settle=ptp");
        oneRun(POS, () -> Sim.jointsRad = rad(plus(POS, SAG)));
        check(ptps().size() == 2 && last("ptp") > first("hold") && ptps().get(1).startsWith("ptp [-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, -15.7]"),
              "one settling PTP onto the elbow-positive park");
        check(snaps.get(last("ptp")).endsWith("parking elbow_pos"), "parking during it");
        fresh(1);
        line(";park=elbow_pos;settle=skip");
        oneRun(POS, () -> Sim.jointsRad = rad(plus(POS, SAG)));
        check(ptps().size() == 1, "settle=skip: none");

        // 9. PARK_TOL_DEG is the edge: just inside, hold; just outside, away from park (ask, nothing moves first).
        System.out.println("9. Run ends 4.9 / 5.1 deg off the park");
        fresh(1);
        oneRun(POS, () -> Sim.jointsRad = rad(plus(POS, new double[] { 0, 0, 0, 0, 0, 0, 4.9 })));
        check(ptps().size() == 1 && first("dialog") < 0, "4.9 deg: held, nothing moves");
        fresh(1);
        answers.add(1);                                     // End app
        oneRun(POS, () -> Sim.jointsRad = rad(plus(POS, new double[] { 0, 0, 0, 0, 0, 0, 5.1 })));
        check(ptps().size() == 1 && dialogs.size() == 1 && dialogs.get(0).contains("away from park"), "5.1 deg: asked, nothing moved");

        // 10. A PTP that stands still (the cabinet waits for Start) is reported as paused, with the mode.
        System.out.println("10. Paused move in the report");
        fresh(1);
        Sim.mode = "T1";
        Sim.jointsRad = rad(plus(POS, SAG));
        final String[] seen = new String[3];
        Sim.moving = () -> {
            try {
                call("watchMove");
                seen[0] = report();                                    // just started: not paused
                set("move_since_", System.currentTimeMillis() - 3000);
                call("watchMove");                                     // 3 s in, no motion since the last look
                seen[1] = report();
                Sim.jointsRad = rad(plus(POS, new double[] { 0, 1, 0, -1, 0, 0, 0 }));   // Start pressed: it moves
                call("watchMove");
                seen[2] = report();
            } catch (Exception e) { throw new RuntimeException(e); }
        };
        call("ptpDeg", (Object) POS);
        check("false".equals(field(seen[0], "paused")), "not paused as the move starts");
        check("true".equals(field(seen[1], "paused")) && "T1".equals(field(seen[1], "mode")), "paused, mode T1, while it stands still");
        check("false".equals(field(seen[2], "paused")), "not paused once it moves");
        set("paused_", true);
        Sim.moving = null;
        call("ptpDeg", (Object) POS);
        check("false".equals(field(report(), "paused")) && "T1".equals(field(report(), "mode")), "not paused after the move");
        call("watchMove");
        check("false".equals(field(report(), "paused")), "nor between moves, however still the arm");
        // The run's hold: paused while it has not reached COMMANDING_ACTIVE HOLD_PAUSE_MS after it was issued.
        set("fri_state_", "COMMANDING_WAIT");
        set("hold_active_", false);
        set("hold_since_", System.currentTimeMillis() - 1000);
        call("watchMove");
        check("false".equals(field(report(), "paused")), "a hold just issued is not paused");
        set("hold_since_", System.currentTimeMillis() - 6000);
        call("watchMove");
        check("true".equals(field(report(), "paused")), "a hold still not commanding after 6 s is paused");
        set("fri_state_", "COMMANDING_ACTIVE");
        call("watchMove");
        check("false".equals(field(report(), "paused")), "not once ROS commands");
        set("fri_state_", "MONITORING_WAIT");
        call("watchMove");
        check("false".equals(field(report(), "paused")), "nor when the session drops at the run's end");
        set("hold_since_", 0L);
        set("hold_active_", false);
        call("watchMove");
        check("false".equals(field(report(), "paused")), "nor with no hold");

        // 11. Cancel start on the dashboard while the Use dialog is open: a later Use applies nothing.
        System.out.println("11. Use tapped after Cancel start");
        fresh(0);
        Sim.jointsRad = rad(NEG);
        call("openFri");
        line(";park=elbow_pos;start=c1");
        answers.add((Runnable) () -> { try { line(";park=elbow_pos"); } catch (Exception e) { throw new RuntimeException(e); } });   // Cancel start
        answers.add(0);                                     // Use, on the dialog left open
        Sim.await = () -> { throw new IllegalStateException("harness: end"); };
        try { call("awaitRos"); } catch (IllegalStateException e) { /* the harness's end */ }
        check(dialogs.size() == 1 && dialogs.get(0).contains("one move to that park, high over the base"), "the dialog names the route: one move high over the base");
        check(first("ptp") < 0, "nothing moves");
        check("elbow_neg".equals(field(report(), "park")), "the app keeps its park");
        check("cancelled".equals(((String[]) get("answer_"))[1]) && "c1".equals(((String[]) get("answer_"))[0]), "answered cancelled for that Start");
        // ... and if another Start replaced it, that one is asked anew and Use applies it.
        fresh(0);
        Sim.jointsRad = rad(NEG);
        call("openFri");
        line(";park=elbow_pos;start=c1");
        answers.add((Runnable) () -> { try { line(";park=elbow_pos;start=c2"); } catch (Exception e) { throw new RuntimeException(e); } });
        answers.add(0);                                     // Use for c1: no longer asked for
        answers.add(0);                                     // Use for c2
        final int[] w = { 0 };
        Sim.await = () -> { if (w[0]++ == 0) throw new TimeoutException(); };
        check((Boolean) call("awaitRos"), "ROS connects for the new Start");
        check(dialogs.size() == 2 && ptps().size() == 1 && ptps().get(0).startsWith("ptp [-3.6, 45.0"), "asked again; one PTP, to the new Start's park");
        check("c2".equals(((String[]) get("answer_"))[0]) && "use".equals(((String[]) get("answer_"))[1]), "answered use for the new Start");

        // 12. The idle limit: a Start under way keeps the app; otherwise "ending" for ENDING_GRACE_MS, then it ends.
        System.out.println("12. Idle limit and a Start under way");
        long grace = (Long) get("ENDING_GRACE_MS");
        fresh(0);
        set("idle_since_", System.currentTimeMillis() - limit - 1000);
        set("run_start_", "r7");
        line(";park=elbow_neg;start=r7");                   // only the ended run's own id, still sent
        Sim.await = () -> {};
        long t0 = System.currentTimeMillis();
        boolean stays = (Boolean) call("awaitRos");
        check(!stays && System.currentTimeMillis() - t0 >= grace, "ends after the grace (the last run's id does not count)");
        check("ending".equals(field(report(), "state")), "reporting ending");
        fresh(0);
        set("idle_since_", System.currentTimeMillis() - limit - 1000);
        line(";park=elbow_neg;start=u1");                   // a Start the dashboard just launched (it saw waiting)
        Sim.await = () -> {};
        t0 = System.currentTimeMillis();
        check((Boolean) call("awaitRos") && System.currentTimeMillis() - t0 < grace, "a Start under way at the limit: ROS connects, no grace needed");
        check(System.currentTimeMillis() - (Long) get("idle_since_") < 5000, "the idle time starts again");
        fresh(0);
        set("idle_since_", System.currentTimeMillis() - limit - 1000);
        set("latest_line_", null);
        new Thread(() -> { try { Thread.sleep(500); line(";park=elbow_neg;start=g1"); } catch (Exception e) { throw new RuntimeException(e); } }).start();
        Sim.await = () -> {};
        check((Boolean) call("awaitRos"), "a Start that arrives during the grace keeps the app");

        // 13. The route the dialogs name is the one moveToStartupPose takes.
        System.out.println("13. The route in the dialogs");
        fresh(0);
        Sim.jointsRad = rad(NEG);
        check("one short move onto that park".equals(call("startupRoute", "elbow_neg")), "at that park: one short move");
        check("one move to that park, high over the base".equals(call("startupRoute", "elbow_pos")), "at the other park: one move high over the base");
        Sim.jointsRad = rad(new double[] { 30, 20, 0, -60, 0, 40, 0 });
        check("to mechanical zero, then to that park".equals(call("startupRoute", "elbow_pos")), "anywhere else: via mechanical zero");

        // 14. RELEASE: the app ends the hold when the dashboard asks, before ROS leaves.
        System.out.println("14. The dashboard asks for the end of the hold");
        fresh(1);
        releaseRun(";park=elbow_pos;start=r1;release=r1", 5000, ";park=elbow_pos");
        System.out.println("     " + snaps);
        check(first("cancel") > first("hold") && first("cancel") == last("cancel"), "the hold is cancelled, once");
        check(first("fri close") > first("hold over"), "the FRI session closes only once the hold is over");
        check("r1".equals(field(report(), "released")) && "true".equals(field(report(), "can_release")), "the report says released r1");
        check(get("hold_error_") == null && !Sim.appEnded, "no FRI error");
        check(ptps().size() == 1 && first("dialog") < 0, "nothing moves, no dialog");
        int again = -1; for (int i = snaps.size() - 1; i > first("fri close"); i--) if (snaps.get(i).startsWith("fri open")) again = i;
        check(again > first("launch over"), "no new session until the line no longer names that Start");
        check("waiting".equals(field(report(), "state")), "then it waits for the next run");
        boolean early = false; for (int i = first("hold"); i < first("hold over"); i++) early |= snaps.get(i).startsWith("fri close");
        check(!early, "no session closed under a running hold");

        System.out.println("15. A release for another run, and a hold that ends in an FRI error");
        fresh(1);
        releaseRun(";park=elbow_pos;start=r1;release=r0", 400, null);
        check(first("cancel") < 0, "a release for another Start is ignored");
        check("".equals(field(report(), "released")), "nothing released");
        check("client gone".equals(get("hold_error_")) && !Sim.appEnded, "the FRI error is handled: the app stays alive");
        check("waiting".equals(field(report(), "state")) && last("fri open") > first("hold"), "a new session, waiting for ROS");
        fresh(1);
        Sim.moveAsyncFails = new CommandInvalidException("not possible now");
        releaseRun("", 400, null);
        check("waiting".equals(field(report(), "state")) && first("dialog") < 0, "a hold refused at once: waits for the next run");
        fresh(1);
        line("");
        set("run_start_", "");
        check(!(Boolean) call("releaseAsked"), "a run with no Start id (from a terminal) is never released");
        line(";release=");
        check(!(Boolean) call("releaseAsked"), "nor by an empty release");
        set("run_start_", "r1");
        line(";start=r1;release=r1");
        check((Boolean) call("releaseAsked"), "its own id releases it");
        set("latest_line_ms_", System.currentTimeMillis() - 10000);
        check(!(Boolean) call("releaseAsked"), "not from an old line");

        // 16. The app is ended on the SmartPad during a run: the hold does not outlive it, and nothing else starts.
        System.out.println("16. The app ended during a run");
        fresh(1);
        final Thread me = Thread.currentThread();
        Sim.jointsRad = rad(POS);
        Sim.await = () -> {};
        Sim.hold = () -> {
            try { Thread.sleep(200); me.interrupt(); while (!Sim.cancelled) Thread.sleep(10); } catch (InterruptedException e) { throw new RuntimeException(e); }
        };
        app.run();
        check(first("cancel") > first("hold") && last("fri close") > first("cancel"), "the hold is cancelled and the session closed");
        check("ending".equals(field(report(), "state")) && first("hold") == last("hold"), "the app ends: no further run");

        // 17. OFF THE PATH: reported between runs only, never resumed by the app.
        System.out.println("17. Off the path between runs");
        fresh(1);
        Sim.offPath = true;
        call("watchMove");
        check("false".equals(field(report(), "off_path")), "not before the first run");
        set("runs_", 1);
        set("hold_since_", System.currentTimeMillis());
        call("watchMove");
        check("false".equals(field(report(), "off_path")) && "false".equals(field(report(), "paused")), "not during a run");
        set("hold_since_", 0L);
        set("move_since_", System.currentTimeMillis());
        call("watchMove");
        check("false".equals(field(report(), "off_path")), "nor during one of the app's own moves");
        set("move_since_", 0L);
        call("watchMove");
        check("true".equals(field(report(), "off_path")) && "true".equals(field(report(), "paused")), "reported between runs, as paused");
        check(first("ptp") < 0 && first("hold") < 0, "the app moves nothing for it");
        Sim.offPath = false;
        call("watchMove");
        check("false".equals(field(report(), "off_path")) && "false".equals(field(report(), "paused")), "cleared once the arm is back");
        Sim.offPath = true;
        Sim.recoveryFails = true;
        call("watchMove");
        check("false".equals(field(report(), "off_path")), "a cabinet that cannot say: not reported, no error");

        System.out.println(failures == 0 ? "ALL OK" : failures + " FAILED");
        System.exit(failures == 0 ? 0 : 1);
    }
}
