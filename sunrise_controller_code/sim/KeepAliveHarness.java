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
 * other park or away from park, and the settings listener's recovery. Not a substitute for the rig: the stubs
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
        Sim.onEvent = () -> { try { String r = report(); snaps.add(Sim.events.get(Sim.events.size() - 1) + " | " + field(r, "state") + " " + field(r, "park")); } catch (Exception e) { throw new RuntimeException(e); } };
        set("idle_since_", System.currentTimeMillis());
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
        List<String> ptps = new ArrayList<String>(); for (String s : snaps) if (s.startsWith("ptp")) ptps.add(s);
        check(ptps.size() == 2, "two PTPs: the start-up one and one settle");
        check(ptps.size() == 2 && ptps.get(1).startsWith("ptp [0.0, -55.0, 0.0, -95.0, 0.0, 10.0, 0.0]"), "the settle is onto the elbow-negative park it ended at");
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

        System.out.println(failures == 0 ? "ALL OK" : failures + " FAILED");
        System.exit(failures == 0 ? 0 : 1);
    }
}
