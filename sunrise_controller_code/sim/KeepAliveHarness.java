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
 * the arm, FRI and the SmartPad dialogs (stubs/, com.kuka.sim.Sim). Checks what the app reports and moves while
 * it answers a Start with other settings, the idle limit, what it does when a run ends at the park or away from
 * it (SETTLE: it moves nothing), the paused-move report, a Use tapped after Cancel start, a
 * line naming the retired elbow-negative park, the route the start dialog names, and the settings listener's
 * recovery, the end of a hold the dashboard asks for (RELEASE) or an FRI error brings, and the motion pause between
 * runs (OFF THE PATH). Not a substitute for the rig: the stubs only have the methods the app calls, and they behave as
 * the README assumes the cabinet does.
 * Run by sinthlab_bringup/test/test_smartpad_app_sim.py; exit code 1 on any failed check.
 */
public class KeepAliveHarness {
    static final double[] PARK = { -3.6, 45.0, -3.6, 95.0, 0.7, 90.0, 118.5 };
    static final double[] AWAY = { 30, 20, 0, -60, 0, 40, 0 };
    static final double[] SAG = { 0.0, 3.0, 0.0, -2.0, 0.0, 1.0, 0.0 };
    // The app's stiffness profiles, by index (stiffness_profiles_): HEAD's is Z_LOCK.
    static final int UNIFORM_1000 = 1, Z_LOCK = 2;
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
    static double[] plus(double[] a, double[] b) { double[] r = a.clone(); for (int i = 0; i < r.length; i++) r[i] += b[i]; return r; }
    static String report() throws Exception { return (String) call("reportJson"); }
    static String field(String json, String k) { int i = json.indexOf("\"" + k + "\": "); if (i < 0) return null; String r = json.substring(i + k.length() + 4); return r.startsWith("\"") ? r.substring(1, r.indexOf('"', 1)) : r.split("[,}]")[0]; }
    static void check(boolean ok, String what) { System.out.println((ok ? "  ok   " : "  FAIL ") + what); if (!ok) failures++; }
    static void line(String tail) throws Exception { set("latest_line_", HEAD + tail); set("latest_line_ms_", System.currentTimeMillis()); }
    static Runnable lineLater(String tail) { return () -> { try { line(tail); } catch (Exception e) { throw new RuntimeException(e); } }; }
    static String[] answer() throws Exception { return (String[]) get("answer_"); }

    /** A new app holding stiffness profile `profile` (the rest as HEAD), with the dialogs scripted by `answers`. */
    static void fresh(int profile) throws Exception {
        app = new LbrImpedanceControlServer();
        set("lbr_", new LBR());
        set("applicationUi", (IApplicationUI) (t, text, options) -> {
            dialogs.add(text);
            Sim.event("dialog");
            while (answers.peek() instanceof Runnable) ((Runnable) answers.poll()).run();
            return (Integer) answers.poll();
        });
        call("applySelections", (Object) new int[] { 3, 0, profile, 3, 0, 0 });
        Sim.events.clear(); snaps.clear(); dialogs.clear(); answers.clear();
        Sim.commandedRad = null; Sim.commandedFails = false; Sim.mode = "AUT"; Sim.moving = null;
        Sim.moveAsyncFails = null; Sim.errorHandler = null; Sim.appEnded = false; Sim.offPath = false; Sim.recoveryFails = false;
        Sim.jointsRad = rad(PARK);
        Sim.onEvent = () -> { try { String r = report(); snaps.add(Sim.events.get(Sim.events.size() - 1) + " | " + field(r, "state") + " " + field(r, "stiffness_profile")); } catch (Exception e) { throw new RuntimeException(e); } };
        set("idle_since_", System.currentTimeMillis());
    }

    static int first(String prefix) { for (int i = 0; i < snaps.size(); i++) if (snaps.get(i).startsWith(prefix)) return i; return -1; }
    static int last(String prefix) { int r = -1; for (int i = 0; i < snaps.size(); i++) if (snaps.get(i).startsWith(prefix)) r = i; return r; }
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
        Sim.jointsRad = rad(PARK);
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

    public static void main(String[] a) throws Exception {
        long limit = (Long) get0("IDLE_LIMIT_MS");

        // 1. Use on a Start with other settings: nothing moves; "waiting" only once a session is open again.
        System.out.println("1. Use on a Start with other settings");
        fresh(UNIFORM_1000);
        call("openFri");
        line(";park=elbow_pos;start=s1");
        answers.add(0);                                     // Use
        Sim.await = () -> {};                               // ROS connects at the first await
        boolean ok = (Boolean) call("awaitRos");
        System.out.println("     " + snaps);
        check(ok, "ROS connects after Use");
        check(ptps().isEmpty(), "nothing moves");
        check(dialogs.size() == 1 && dialogs.get(0).contains("Nothing moves."), "the dialog says nothing moves");
        check("use".equals(answer()[1]), "answered use");
        check("Z lock 2500, X/Y 1000, rot 120".equals(field(report(), "stiffness_profile")), "holds the new profile");
        int asked = first("dialog");
        boolean early = false; for (int i = asked; i < snaps.size(); i++) early |= snaps.get(i).startsWith("dialog") && snaps.get(i).contains("waiting");
        check(!early && snaps.get(asked).contains("asking"), "asking while the dialog is open");

        // 2. The idle limit after a late answer: the dialog counts as activity.
        System.out.println("2. Idle limit after a late Use / Keep current");
        fresh(UNIFORM_1000);
        set("idle_since_", System.currentTimeMillis() - limit + 300);   // the last run ended 30 min ago, nearly
        line(";park=elbow_pos;start=s2");
        answers.add((Runnable) () -> { try { Thread.sleep(600); } catch (InterruptedException e) {} });
        answers.add(1);                                     // Keep current, 0.6 s later: past the old limit
        final int[] n = { 0 };
        Sim.await = () -> { if (n[0]++ == 0) throw new TimeoutException(); };
        check((Boolean) call("awaitRos"), "still waits for ROS after an answer given at the idle limit");
        check("keep".equals(answer()[1]), "answered keep");
        check(first("ptp") < 0, "Keep current moves nothing");

        // 3. A dashboard line naming the retired elbow-negative park is refused, never moved to.
        System.out.println("3. park=elbow_neg on a Start");
        fresh(Z_LOCK);
        line(";park=elbow_neg;start=n1");
        Sim.await = () -> { throw new IllegalStateException("harness: end"); };
        try { call("awaitRos"); } catch (IllegalStateException e) { /* the harness's end */ }
        check("invalid".equals(answer()[1]) && "n1".equals(answer()[0]), "answered invalid");
        check(dialogs.isEmpty() && ptps().isEmpty(), "no dialog, nothing moves");
        check("elbow_pos".equals(field(report(), "park")), "the report says elbow_pos");
        boolean refused = false;
        try { call("settingsChoices", call("settingsFields", HEAD + ";park=elbow_neg")); } catch (IllegalArgumentException e) { refused = true; }
        check(refused, "the settings line with park=elbow_neg is not one of the app's choices");
        int[] noPark = (int[]) call("settingsChoices", call("settingsFields", HEAD));
        check(noPark[5] == -1 && "elbow_pos".equals(((String[]) get("park_tokens_"))[Math.max(noPark[5], 0)]), "a line with no park means the park");

        // 4. Run ends away from park: one dialog; Move to park goes via mechanical zero.
        System.out.println("4. Move to park after a run that ended away from park");
        fresh(Z_LOCK);
        answers.add(0);                                     // Move to park
        oneRun(PARK, () -> Sim.jointsRad = rad(AWAY));
        System.out.println("     " + snaps);
        check(dialogs.size() == 1 && dialogs.get(0).contains("mechanical zero"), "asked once, naming the route");
        List<String> p4 = ptps();
        check(p4.size() == 3 && p4.get(1).startsWith("ptp [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]")
              && p4.get(2).startsWith("ptp [-3.6, 45.0"), "start-up PTP, then zero, then the park");
        fresh(Z_LOCK);
        answers.add(1);                                     // End app
        oneRun(PARK, () -> Sim.jointsRad = rad(AWAY));
        check(ptps().size() == 1 && "ending".equals(field(report(), "state")), "End app: nothing moves, the app ends");

        // 5. The listener: a busy port, then a dead socket; "listening" says so and it recovers.
        System.out.println("5. The settings listener");
        fresh(Z_LOCK);
        DatagramSocket squatter = new DatagramSocket(30003);
        call("startSettingsListener");
        Thread.sleep(300);
        check("false".equals(field(report(), "listening")), "listening false while the port is taken");
        squatter.close();
        DatagramSocket tx = new DatagramSocket();
        byte[] d = (HEAD + ";park=elbow_pos").getBytes("US-ASCII");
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
        System.out.println("6. Run ends with the arm sagged 3 deg off the park");
        fresh(Z_LOCK);
        oneRun(PARK, () -> Sim.jointsRad = rad(plus(PARK, SAG)));
        System.out.println("     " + snaps);
        check(ptps().size() == 1 && last("ptp") < first("hold"), "no settling PTP (it could stop for Start)");
        boolean parked = false; for (int i = first("hold"); i < snaps.size(); i++) parked |= snaps.get(i).contains("| parking");
        check(!parked, "the report never says parking after the run");
        check(first("dialog") < 0, "no dialog");
        check("waiting".equals(field(report(), "state")) || "running".equals(field(report(), "state")), "back to waiting for ROS");

        // 7. ROS stopped short of the park (4 deg on A1, the commanded pose equal to the measured one, as on the
        // cabinet once the session ends): no move either; ROS's first move of the next run parks it.
        System.out.println("7. Run ends 4 deg off the park, commanded = measured");
        fresh(Z_LOCK);
        oneRun(PARK, () -> { Sim.jointsRad = rad(plus(PARK, new double[] { 4.0, 0, 0, 0, 0, 0, 0 })); Sim.commandedRad = Sim.jointsRad; });
        check(ptps().size() == 1 && first("dialog") < 0, "no settling PTP, no dialog");

        // 8. The dashboard asks for the settling PTP every time (settle=ptp, KUKA_SMARTPAD_SETTLE).
        System.out.println("8. settle=ptp on the dashboard's line");
        fresh(Z_LOCK);
        line(";park=elbow_pos;settle=ptp");
        oneRun(PARK, () -> Sim.jointsRad = rad(plus(PARK, SAG)));
        check(ptps().size() == 2 && last("ptp") > first("hold") && ptps().get(1).startsWith("ptp [-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, 118.5]"),
              "one settling PTP onto the park");
        check(snaps.get(last("ptp")).contains("| parking"), "parking during it");
        fresh(Z_LOCK);
        line(";park=elbow_pos;settle=skip");
        oneRun(PARK, () -> Sim.jointsRad = rad(plus(PARK, SAG)));
        check(ptps().size() == 1, "settle=skip: none");

        // 9. PARK_TOL_DEG is the edge: just inside, hold; just outside, away from park (ask, nothing moves first).
        System.out.println("9. Run ends 4.9 / 5.1 deg off the park");
        fresh(Z_LOCK);
        oneRun(PARK, () -> Sim.jointsRad = rad(plus(PARK, new double[] { 0, 0, 0, 0, 0, 0, 4.9 })));
        check(ptps().size() == 1 && first("dialog") < 0, "4.9 deg: held, nothing moves");
        fresh(Z_LOCK);
        answers.add(1);                                     // End app
        oneRun(PARK, () -> Sim.jointsRad = rad(plus(PARK, new double[] { 0, 0, 0, 0, 0, 0, 5.1 })));
        check(ptps().size() == 1 && dialogs.size() == 1 && dialogs.get(0).contains("away from park"), "5.1 deg: asked, nothing moved");

        // 10. A PTP that stands still (the cabinet waits for Start) is reported as paused, with the mode.
        System.out.println("10. Paused move in the report");
        fresh(Z_LOCK);
        Sim.mode = "T1";
        Sim.jointsRad = rad(plus(PARK, SAG));
        final String[] seen = new String[3];
        Sim.moving = () -> {
            try {
                call("watchMove");
                seen[0] = report();                                    // just started: not paused
                set("move_since_", System.currentTimeMillis() - 3000);
                call("watchMove");                                     // 3 s in, no motion since the last look
                seen[1] = report();
                Sim.jointsRad = rad(plus(PARK, new double[] { 0, 1, 0, -1, 0, 0, 0 }));   // Start pressed: it moves
                call("watchMove");
                seen[2] = report();
            } catch (Exception e) { throw new RuntimeException(e); }
        };
        call("ptpDeg", (Object) PARK);
        check("false".equals(field(seen[0], "paused")), "not paused as the move starts");
        check("true".equals(field(seen[1], "paused")) && "T1".equals(field(seen[1], "mode")), "paused, mode T1, while it stands still");
        check("false".equals(field(seen[2], "paused")), "not paused once it moves");
        set("paused_", true);
        Sim.moving = null;
        call("ptpDeg", (Object) PARK);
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
        fresh(UNIFORM_1000);
        call("openFri");
        line(";park=elbow_pos;start=c1");
        answers.add(lineLater(";park=elbow_pos"));          // Cancel start: no start= on the line any more
        answers.add(0);                                     // Use, on the dialog left open
        Sim.await = () -> { throw new IllegalStateException("harness: end"); };
        try { call("awaitRos"); } catch (IllegalStateException e) { /* the harness's end */ }
        check(dialogs.size() == 1, "asked once");
        check("Uniform 1000".equals(field(report(), "stiffness_profile")), "the app keeps its settings");
        check("cancelled".equals(answer()[1]) && "c1".equals(answer()[0]), "answered cancelled for that Start");
        // ... and if another Start replaced it, that one is asked anew and Use applies it.
        fresh(UNIFORM_1000);
        call("openFri");
        line(";park=elbow_pos;start=c1");
        answers.add(lineLater(";park=elbow_pos;start=c2"));
        answers.add(0);                                     // Use for c1: no longer asked for
        answers.add(0);                                     // Use for c2
        final int[] w = { 0 };
        Sim.await = () -> { if (w[0]++ == 0) throw new TimeoutException(); };
        check((Boolean) call("awaitRos"), "ROS connects for the new Start");
        check(dialogs.size() == 2 && "Z lock 2500, X/Y 1000, rot 120".equals(field(report(), "stiffness_profile")), "asked again; its settings applied");
        check("c2".equals(answer()[0]) && "use".equals(answer()[1]), "answered use for the new Start");

        // 12. The idle limit: a Start under way keeps the app; otherwise "ending" for ENDING_GRACE_MS, then it ends.
        System.out.println("12. Idle limit and a Start under way");
        long grace = (Long) get("ENDING_GRACE_MS");
        fresh(Z_LOCK);
        set("idle_since_", System.currentTimeMillis() - limit - 1000);
        set("run_start_", "r7");
        line(";park=elbow_pos;start=r7");                   // only the ended run's own id, still sent
        Sim.await = () -> {};
        long t0 = System.currentTimeMillis();
        boolean stays = (Boolean) call("awaitRos");
        check(!stays && System.currentTimeMillis() - t0 >= grace, "ends after the grace (the last run's id does not count)");
        check("ending".equals(field(report(), "state")), "reporting ending");
        fresh(Z_LOCK);
        set("idle_since_", System.currentTimeMillis() - limit - 1000);
        line(";park=elbow_pos;start=u1");                   // a Start the dashboard just launched (it saw waiting)
        Sim.await = () -> {};
        t0 = System.currentTimeMillis();
        check((Boolean) call("awaitRos") && System.currentTimeMillis() - t0 < grace, "a Start under way at the limit: ROS connects, no grace needed");
        check(System.currentTimeMillis() - (Long) get("idle_since_") < 5000, "the idle time starts again");
        fresh(Z_LOCK);
        set("idle_since_", System.currentTimeMillis() - limit - 1000);
        set("latest_line_", null);
        new Thread(() -> { try { Thread.sleep(500); line(";park=elbow_pos;start=g1"); } catch (Exception e) { throw new RuntimeException(e); } }).start();
        Sim.await = () -> {};
        check((Boolean) call("awaitRos"), "a Start that arrives during the grace keeps the app");

        // 13. The route the start dialog names is the one moveToStartupPose takes.
        System.out.println("13. The route in the start dialog");
        fresh(Z_LOCK);
        Sim.jointsRad = rad(plus(PARK, SAG));
        check("one short move onto the park".equals(call("startupRoute")), "at the park (sagged 3 deg): one short move");
        Sim.jointsRad = rad(AWAY);
        check("to mechanical zero, then to the park".equals(call("startupRoute")), "anywhere else: via mechanical zero");
        Sim.jointsRad = rad(new double[] { 0.0, -55.0, 0.0, -95.0, 0.0, 10.0, 0.0 });   // the retired elbow-negative park
        check("to mechanical zero, then to the park".equals(call("startupRoute")), "at the retired elbow-negative park: via zero too");
        fresh(Z_LOCK);
        Sim.jointsRad = rad(new double[] { 0.0, -55.0, 0.0, -95.0, 0.0, 10.0, 0.0 });
        call("moveToStartupPose");
        check(ptps().size() == 2 && ptps().get(0).startsWith("ptp [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]"), "and moveToStartupPose goes that way");
        // The earlier parks (A7 -15.7 before #112, then 102.3 for a day): not "at the park", so via zero once.
        fresh(Z_LOCK);
        Sim.jointsRad = rad(new double[] { -3.6, 45.0, -3.6, 95.0, 0.7, 90.0, 102.3 });
        check("to mechanical zero, then to the park".equals(call("startupRoute")), "at the park with A7 102.3: via zero");
        fresh(Z_LOCK);
        Sim.jointsRad = rad(new double[] { -3.6, 45.0, -3.6, 95.0, 0.7, 90.0, -15.7 });
        check("to mechanical zero, then to the park".equals(call("startupRoute")), "at the park from before #112 (A7 -15.7): via zero");
        call("moveToStartupPose");
        check(ptps().size() == 2 && ptps().get(1).startsWith("ptp [-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, 118.5]"), "and ends at A7 118.5");

        // 14. RELEASE: the app ends the hold when the dashboard asks, before ROS leaves.
        System.out.println("14. The dashboard asks for the end of the hold");
        fresh(Z_LOCK);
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
        boolean under = false; for (int i = first("hold"); i < first("hold over"); i++) under |= snaps.get(i).startsWith("fri close");
        check(!under, "no session closed under a running hold");

        System.out.println("15. A release for another run, and a hold that ends in an FRI error");
        fresh(Z_LOCK);
        releaseRun(";park=elbow_pos;start=r1;release=r0", 400, null);
        check(first("cancel") < 0, "a release for another Start is ignored");
        check("".equals(field(report(), "released")), "nothing released");
        check("client gone".equals(get("hold_error_")) && !Sim.appEnded, "the FRI error is handled: the app stays alive");
        check("waiting".equals(field(report(), "state")) && last("fri open") > first("hold"), "a new session, waiting for ROS");
        fresh(Z_LOCK);
        Sim.moveAsyncFails = new CommandInvalidException("not possible now");
        releaseRun("", 400, null);
        check("waiting".equals(field(report(), "state")) && first("dialog") < 0, "a hold refused at once: waits for the next run");
        fresh(Z_LOCK);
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
        fresh(Z_LOCK);
        final Thread me = Thread.currentThread();
        Sim.jointsRad = rad(PARK);
        Sim.await = () -> {};
        Sim.hold = () -> {
            try { Thread.sleep(200); me.interrupt(); while (!Sim.cancelled) Thread.sleep(10); } catch (InterruptedException e) { throw new RuntimeException(e); }
        };
        app.run();
        check(first("cancel") > first("hold") && last("fri close") > first("cancel"), "the hold is cancelled and the session closed");
        check("ending".equals(field(report(), "state")) && first("hold") == last("hold"), "the app ends: no further run");

        // 17. OFF THE PATH: reported between runs only, never resumed by the app.
        System.out.println("17. Off the path between runs");
        fresh(Z_LOCK);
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

    /** A static field of the app, before any app exists. */
    static Object get0(String f) throws Exception { Field x = LbrImpedanceControlServer.class.getDeclaredField(f); x.setAccessible(true); return x.get(null); }
}
