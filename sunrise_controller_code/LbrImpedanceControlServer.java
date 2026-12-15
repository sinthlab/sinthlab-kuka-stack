package lbr_fri_ros2;

import static com.kuka.roboticsAPI.motionModel.BasicMotions.positionHold;
import static com.kuka.roboticsAPI.motionModel.BasicMotions.ptp;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.SocketTimeoutException;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.TimeoutException;

import javax.inject.Inject;

import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;
import com.kuka.roboticsAPI.deviceModel.Device;
import com.kuka.roboticsAPI.deviceModel.JointPosition;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.executionModel.CommandInvalidException;
import com.kuka.roboticsAPI.geometricModel.CartDOF;
import com.kuka.roboticsAPI.geometricModel.Tool;
import com.kuka.roboticsAPI.uiModel.ApplicationDialogType;
import com.kuka.roboticsAPI.uiModel.IApplicationUI;
import com.kuka.roboticsAPI.motionModel.ErrorHandlingAction;
import com.kuka.roboticsAPI.motionModel.IErrorHandler;
import com.kuka.roboticsAPI.motionModel.IMotionContainer;
import com.kuka.roboticsAPI.motionModel.controlModeModel.CartesianImpedanceControlMode;
import com.kuka.connectivity.fastRobotInterface.ClientCommandMode;
import com.kuka.connectivity.fastRobotInterface.FRIChannelInformation;
import com.kuka.connectivity.fastRobotInterface.FRIConfiguration;
import com.kuka.connectivity.fastRobotInterface.FRISession;
import com.kuka.connectivity.fastRobotInterface.IFRISessionListener;
import com.kuka.connectivity.fastRobotInterface.FRIJointOverlay;

/**
 * LbrImpedanceControlServer
 * 
 * Hardware-native Cartesian Impedance Control application for the KUKA Sunrise cabinet.
 * This runs pure Cartesian Impedance locally at 1000Hz while listening to joint
 * position targets via FRI from the ROS 2 driver.
 *
 * Start-up order (run()):
 *   1. With no prompt, put the arm at the PARK pose of the task being started, in plain POSITION control.
 *      The task's park is one of two (targetPark()): elbow negative (Apple Pluck, Restricted Plane) or
 *      elbow positive (the maze, rails, Free Move and the other tasks), both about 0.2 m in front of the
 *      base and 1.1 m up. The dashboard's settings line says which (park=elbow_neg|elbow_pos), or the
 *      park question when the settings are chosen manually. If the arm is already within PARK_TOL_DEG of
 *      either park, a joint PTP to the task's park (onto it, or straight across to the other park, high
 *      over the base; see HANDOVER below); otherwise joint PTP to MECHANICAL ZERO, then to the task's park:
 *      pulled back over the base and raised, out of the monkey's reach, and well conditioned. Starting
 *      Cartesian impedance in an arbitrary posture can put the arm in or near a singular
 *      configuration, where the spring cannot act in some directions, so ROS joint targets are tracked
 *      badly or the arm locks up. The cabinet's own position controller has no such problem, so this
 *      is done BEFORE impedance is switched on.
 *      Until 2026-12 the app always went zero -> a "ready" pose [0, 10, 0, -80, 0, 90, 0] that bowed
 *      forward and down, sweeping the apple ~0.69 m toward the monkey at ~0.8 m high: it broke the end
 *      effector on the monkey chair. Every start-up move now stays above and behind the trial start.
 *   2. Wait for the ROS 2 client over FRI (dashboard Start), up to IDLE_LIMIT_MS (30 min) after the app
 *      started or the last run ended. This comes after the PTPs, so the first state ROS reads -- and the
 *      start of its first move -- is the task's own park: that first move is short and never crosses the
 *      straight elbow (A4 = 0).
 *   3. Hold the pose in Cartesian impedance with the FRI overlay; ROS moves the equilibrium.
 *   4. When the run ends (the dashboard's Stop parks the arm, asks the app to end the hold, then ends the
 *      launch: RELEASE below; or ROS just goes away) with the arm at a park, hold that park and wait for the next run (SETTLE below: no move).
 *      Started ONCE PER SESSION on the SmartPad; each dashboard Start just reconnects.
 *
 * KEPT ALIVE ACROSS RUNS (see KEEP_ALIVE below). Between runs the arm holds the park the run ended at, out of
 * reach (SETTLE). It never
 * crosses to the other park without a person: if the run ended at the park other than the app's, that park
 * becomes the app's, and a Start for the other park asks first. If a run ends with the arm away from both parks (a fault, a safety stop, Stop pressed twice, a
 * ROS crash), nothing moves until someone answers a SmartPad dialog: Move to park (via mechanical zero, to
 * the park of the task selected on the dashboard) / End app. With no run for IDLE_LIMIT_MS (30 min) the app ends by itself, unless a dashboard Start is under way (its
 * start=<id> on the line, then or within ENDING_GRACE_MS while the report says "ending").
 * While it waits, the app keeps ONE FRI session open and awaits ROS on it AWAIT_STEP_S at a time; between
 * two awaits it looks at the dashboard's settings line. (If awaiting a timed-out session again fails on
 * the cabinet, it falls back to a new session each time, closing the old one only while no client is
 * connecting: SESSION_STATE.) A new session is opened after each run, and after Use changes the send
 * period or remote IP, which are the session's own settings. The line names the task selected, so
 * browsing tasks changes nothing here. Every dashboard Start adds "start=<id>" to its line (a new id per
 * Start, kept for the run). If the app holds that task's settings, park included, nothing happens and ROS
 * connects. If not, the dashboard holds the launch and the app shows ONE dialog with the task's settings: Use /
 * Keep current / End app. After Use the app takes them (a task of the other park family: the arm first moves to
 * that park, one PTP high over the base, with no FRI session open), reports them, and the dashboard launches
 * by itself; after Keep
 * current it does not launch. A dialog cannot be closed from the app, so a Start cancelled on the dashboard leaves
 * it open; Use then applies nothing unless that Start is still on the line ("cancelled"). If ROS connects while the line asks for other settings (a dashboard that
 * cannot hear this app's report launches at once), the app closes that session and asks, rather than run
 * with the wrong settings; the operator then starts the run again. With no line from the dashboard at all,
 * the app runs with the settings in use, as an app started by hand always has.
 *
 * SETTINGS FROM THE DASHBOARD: as it starts, the app listens on UDP SETTINGS_IN_PORT (30003) for up to
 * SETTINGS_WAIT_MS for one line from the dashboard (experiment_ctrl_gui/smartpad_sender.py) with the
 * settings of the task running there, else the task selected: the FRI send period, remote IP, stiffness
 * profile, damping, elbow stiffness and park. Each must be one of this app's own choices; the park is a
 * token (elbow_neg or elbow_pos) that the app maps to its OWN pose constants, so no pose is ever taken
 * from the network. A line with no park (an older dashboard) means the elbow-negative park, as before.
 * With a valid line, ONE dialog shows them for that task: Use / Choose manually / Cancel. With no line, a
 * dialog says so: Try again (start the dashboard, then tap it) / Choose manually / Cancel. With an invalid
 * line (the reason is logged) or "Choose manually", the app asks its six questions (the five settings
 * and the park). The dashboard sends once a second all the time, so the app and the dashboard can start
 * in either order. The dashboard's values live in each task's YAML (smartpad.*; the park follows the sign
 * of A4 in move_to_park.target_joint_position).
 *
 * SETTLE. After a run that ends within PARK_TOL_DEG of the park, the app moves nothing: the arm stays where the
 * run left it (the impedance sag, a degree or so), and the next run's first move (ROS's, to the park from wherever
 * the arm is) puts it back on the park exactly. A settling PTP is not needed, and one sent while the cabinet is
 * paused after a run (RELEASE) stands still until Start is pressed, as on the rig on 2026-12-07, 12-11 and 12-14.
 * The cabinet's commanded pose says nothing about where ROS left the arm: once the FRI session ends it follows the
 * measured pose (within 0.06 deg at every run end on the rig, while ROS had commanded the park itself). The dashboard's line can ask for a settling PTP
 * after every run ("settle=ptp", KUKA_SMARTPAD_SETTLE on the dashboard), in case the next run's hold turns out to
 * need the exact park. Each run end logs how far the arm is from the park. Any move of the app's own that stands
 * still for PAUSE_AFTER_MS, and a run's hold that has not started HOLD_PAUSE_MS after it was issued (FRI never
 * COMMANDING_ACTIVE), is reported as paused ("paused"), with the operating mode ("mode"), so the dashboard can
 * say to press Start.
 *
 * RELEASE: how a run ends. If ROS goes away while the hold still runs, the hold ends in an FRI error, and the
 * cabinet can stop with "Motion Paused, One or more robots are not on the planned path". Seen on the rig in AUT
 * (2026-12-15) when the arm was 1.25 and 1.94 deg from the park, not at 1.04 deg or less, and with no move of the
 * app's own under way. So the dashboard, once the arm is parked and still, puts "release=<start id>" on its line; the
 * app cancels the hold itself (an ordinary end of a motion), closes the FRI session and reports "released": "<start id>";
 * only then does the dashboard end the launch. The report says "can_release": true, so the dashboard knows this app
 * can. A release for another run's id is ignored. Until the dashboard's line no longer names the released Start, no
 * new FRI session is opened, so the launch on its way out cannot connect again. If ROS goes away without a release (a
 * crash, Stop pressed twice, an older dashboard), the hold ends in the FRI error, which the handler registered in
 * run() ignores: the app stays alive, as before. The hold is started with moveAsync for this, and without that handler
 * such an error would end the app.
 *
 * OFF THE PATH: between runs, with no move of the app's own under way, the app asks the cabinet whether the robot must
 * be repositioned before the app can go on (getRecovery().isRecoveryRequired()) and reports it ("off_path", which also
 * sets "paused"). It never resumes by itself: the arm moves when Start is held, so a person does that.
 *
 * CANCEL: every set-up question has a "Cancel" choice, which ends the app before anything moves. Once
 * running, between runs too, the app is ended with the SmartPAD's own stop (or End app in a dialog).
 * Neither is a safety function: the E-stop is the E-stop.
 *
 * SETTINGS REPORT: once the selections are made, the app sends them to the ROS computer (the remote
 * IP chosen) once a second, as one JSON line (with "source": "dashboard" or "smartpad", and the
 * dashboard's "task" if it sent them, and "park": the park it moved to and holds, where ROS takes over) over
 * UDP to SETTINGS_PORT for ROS and to STATUS_PORT for the dashboard, until it ends. It also says what the app
 * is doing ("state": parking / waiting / asking / running / ending; "waiting" only while an FRI session is open
 * and no dialog or move is under way), the operating mode ("mode": T1, T2, AUT, ...; "unknown" if it cannot be
 * read), whether one of its moves stands still waiting for Start ("paused"; SETTLE), whether the arm is off its path between
 * runs ("off_path"), whether it can end a run's hold when asked ("can_release") and the last Start whose hold it ended
 * ("released"; RELEASE), whether it hears the dashboard's line ("listening"), how many runs it
 * has served ("runs"; the run in progress is that number) and its answer to the dashboard's last start request ("answered",
 * "answer": use, keep, invalid or cancelled). ROS records them once per run (smartpad_params.json in the run's folder; "startup": "park"
 * marks an app with the park start-up, an older app sends no "startup"; an app before the per-task park
 * sends no "park") and checks them against the experiment (sinthlab_bringup/helpers/smartpad_link.py). The
 * report is not trusted for safety: ROS checks the MEASURED elbow (A4) against the task's park and refuses
 * a first move that would cross the straight elbow. Repeated only so the report gets through. Best effort:
 * if the network drops the packets, the app runs exactly as before and ROS reports that it has heard nothing.
 *
 * NEURAL SYNC: TTL pulses on the EL2124 outputs 1-4 (TtlPulser), for the Blackrock NSP. Call
 * sendTtlPulse(output, widthMs) from this app, or send "PULSE <output> <width ms>" over UDP to
 * TtlPulser.DEFAULT_PORT (30002) from the ROS computer. Until the TtlSyncPulse I/O configuration is in the
 * project the outputs are simply unavailable (logged once) and the app runs as before. Test the
 * outputs on their own with the PulseTestServer app. README, "Neural synchronisation".
 */
public class LbrImpedanceControlServer extends RoboticsAPIApplication {
    // Injectable dependencies
    @Inject
    private LBR lbr_;
    @Inject
    private IApplicationUI applicationUi;

    // End-effector tool template name — MUST match the tool defined in RoboticsAPI.data.xml.
    // Attaching it lets the cabinet gravity-compensate the payload so compliant control modes can
    // activate (otherwise the EE weight reads as external torque and StateGuard aborts).
    // IMPORTANT: the tool's loadData (in RoboticsAPI.data.xml) MUST match what is physically mounted:
    //   - bare flange -> loadData mass = 0  (attaching a zero-load tool is a safe no-op)
    //   - EE mounted  -> fill mass + COM (SmartPad "Determine", or enter manually) and re-sync.
    // The Java does not change between those cases — only the tool's loadData does.
    private static final String EE_TOOL_TEMPLATE = "SinthLabIiwa7EE";
    private Tool ee_tool_;

    // Neural-sync TTL outputs (see the class doc). Never null after initialize().
    private TtlPulser ttl_;

    // Settings report to ROS -- must equal SETTINGS_PORT in sinthlab_bringup/helpers/smartpad_link.py.
    private static final int SETTINGS_PORT = 30001;
    private static final long SETTINGS_PERIOD_MS = 1000;
    private volatile boolean reporting_ = false;
    private String profile_name_ = "";
    private double ns_damping_used_ = 0.0;

    // Cancel: the last choice of every set-up question; ends the app before anything moves.
    private static final String CANCEL = "Cancel";
    private boolean cancelled_ = false;

    // Settings from the dashboard (class doc). SETTINGS_IN_PORT and SETTINGS_MAGIC must equal PORT and
    // MAGIC in experiment_ctrl_gui/smartpad_sender.py. Sunrise opens UDP 30000-30010 to applications.
    private static final int SETTINGS_IN_PORT = 30003;
    private static final String SETTINGS_MAGIC = "SINTHLAB_SETTINGS v1";
    private static final int SETTINGS_WAIT_MS = 3000;     // the dashboard sends once a second
    private static final String USE = "Use";
    private static final String CHOOSE_MANUALLY = "Choose manually";
    private static final String TRY_AGAIN = "Try again";
    private String settings_source_ = "smartpad";         // "dashboard" or "smartpad", for the report
    private String settings_task_ = "";                   // the dashboard's task label, if it sent the settings
    private int[] choices_ = null;                        // the settings in use, as indices (applySelections)

    // KEEP_ALIVE (class doc, step 4). STATUS_PORT must equal STATUS_PORT in experiment_ctrl_gui/smartpad_sender.py.
    private static final int STATUS_PORT = 30004;
    private static final long IDLE_LIMIT_MS = 30L * 60L * 1000L;   // no run for this long: the app ends
    private static final int AWAIT_STEP_S = 1;            // one await for ROS; then the dashboard's line again
    private static final long LINE_FRESH_MS = 3000;       // a settings line older than this is ignored
    private static final long ENDING_GRACE_MS = 3000;     // at the idle limit: "ending" this long, a Start still keeps it
    private static final String KEEP_CURRENT = "Keep current";
    private static final String END_APP = "End app";
    private static final String MOVE_TO_PARK = "Move to park";
    private volatile String state_ = "starting";          // for the report: parking, waiting, asking, running, ending
    private volatile int runs_ = 0;                       // ROS runs served since the app started
    // The dashboard's last start request answered here and the answer (use, keep or invalid), swapped as one
    // pair so a report never pairs a new id with the previous answer.
    private volatile String[] answer_ = { "", "" };
    private String refused_start_ = "";                   // the start id whose ROS connection was last refused (logged once)
    private volatile InetAddress dashboard_ = null;       // who sent the latest line: the report goes there on STATUS_PORT
    // SESSION_STATE: the open session's state, from its listener ("IDLE" = no client). reawait_ok_ turns false
    // if awaiting a timed-out session again fails; awaits_ counts the awaits on the open session.
    private volatile String fri_state_ = "IDLE";
    private boolean reawait_ok_ = true;
    private int awaits_ = 0;
    private volatile String latest_line_ = null;          // the dashboard's latest settings line (listener)
    private volatile long latest_line_ms_ = 0;
    private volatile boolean listening_ = false;          // the listener thread runs (until dispose())
    private volatile DatagramSocket listen_socket_ = null; // null while SETTINGS_IN_PORT cannot be opened
    private volatile long idle_since_ = 0;                // the last run's end, dialog answer or move (IDLE_LIMIT_MS)
    private String run_start_ = "";                       // the line's start=<id> when ROS connected for the run
    // The task's park (targetPark()): the dashboard's park=..., or the park question. Also in the report. The
    // arm holds it between runs (KEEP_ALIVE).
    private String park_token_ = "elbow_neg";

    // FRI Networking Parameters
    private String client_name_;
    private String[] client_names_ = { "172.31.1.148", "192.170.10.100" };
    private int send_period_;
    private String[] send_periods_ = { "1", "2", "5", "10" };

    private FRIConfiguration fri_configuration_;
    private FRISession fri_session_;
    private FRIJointOverlay fri_overlay_;
    private CartesianImpedanceControlMode control_mode_;

    // COMPLIANCE PARAMETERS
    // Per-axis Cartesian stiffness:  X,Y,Z in [N/m],  A,B,C in [Nm/rad] -- the chosen profile, below
    private double[] K;
    // Per-axis damping ratio [0.1 .. 1.0]
    private double[] D = { 0.7, 0.7, 0.7, 0.7, 0.7, 0.7 };
    private double ns_stiffness = 30.0;
    private double ns_damping = 0.7;

    // KUKA Sunrise valid ranges; every value is clamped to these (trans <= 5000 N/m, rot <= 300 Nm/rad)
    private static final double[] K_MAX = { 5000.0, 5000.0, 5000.0, 300.0, 300.0, 300.0 };
    private static final double NS_DAMPING_MIN = 0.3;

    // UI Options for Compliance. Each profile is a full per-axis {X,Y,Z,A,B,C} stiffness diagonal
    // (X,Y,Z [N/m], A,B,C [Nm/rad]), named by its values, not by an experiment. The first is listed
    // first on the SmartPad. Which experiment uses which: experiment_ctrl_gui/experiments.py (the
    // dashboard's SmartPad checklist) and the README.
    private String[] stiffness_profiles_ = {
        "Uniform 100",
        "Uniform 400",
        "Uniform 1000",
        "Z lock 2500, X/Y 1000, rot 120"
    };
    private double[][] stiffness_vals_ = {
        // Apple pluck. The resistance slider softens it further from ROS (50 N/m up to this base).
        {  100.0,  100.0,  100.0, 300.0, 300.0, 300.0 },
        // Apple pluck with a stiffer base: the resistance slider then spans 50-400 N/m.
        {  400.0,  400.0,  400.0, 300.0, 300.0, 300.0 },
        // Restricted plane (the sine rail) and Free Move: firm everywhere, so the arm follows its
        // moving equilibrium closely; the fixture or the admittance decides where that is.
        { 1000.0, 1000.0, 1000.0, 300.0, 300.0, 300.0 },
        // Maze and the rail pre-training tasks (vertical Y-Z plane, restricted_axis "x"):
        //   The axes are the FLANGE's (Sunrise impedance refers to the frame of the motion command,
        //   lbr_.getFlange()), not the base's. At the maze start the flange Z (the tool axis) points
        //   along base +X, into the plane; flange X points ~down, flange Y sideways.
        //   Z 2500 locks the radial axis, so the plane is enforced by the CABINET, hard.
        //   X/Y 1000 = firm rail walls (~10 N per cm off the rail), equal for vertical and sideways. Along a rail the fixture's
        //   projection returns the measured pose, so the spring is slack there whatever these are.
        //   rot 120: orientation stiffness defines nothing about the maze (its constraints are all
        //   translational), but holding orientation while translating is the expensive motion, so a
        //   lower rot makes guiding lighter without softening the plane or the rails. The price is a
        //   little more tool twist -- watch the apple angle.
        { 1000.0, 1000.0, 2500.0, 120.0, 120.0, 120.0 }
    };

    // Start-up sequence (class doc, step 1). Degrees, A1..A7.
    // The two park poses, as in the experiments' YAMLs (move_to_park.target_joint_position): the same
    // place, about 0.2 m in front of the base and 1.1 m up, with the elbow bent either way. Already
    // within PARK_TOL_DEG of one (every joint), the app goes straight to the task's park (HANDOVER,
    // moveToStartupPose).
    private static final double[] PARK_ELBOW_NEG_DEG = { 0.0, -55.0, 0.0, -95.0, 0.0, 10.0, 0.0 };     // apple pluck, Restricted Plane
    private static final double[] PARK_ELBOW_POS_DEG = { -3.6, 45.0, -3.6, 95.0, 0.7, 90.0, -15.7 };  // maze, rails, Free Move, ...
    // The park tokens (the dashboard's park=..., the report's "park"; PARKS in
    // sinthlab_bringup/helpers/stiffness_profiles.py), the poses they name, and the park question's choices.
    private static final String[] park_tokens_ = { "elbow_neg", "elbow_pos" };
    private static final double[][] PARK_POSES_DEG = { PARK_ELBOW_NEG_DEG, PARK_ELBOW_POS_DEG };
    private String[] park_options_ = { "Elbow negative (Apple Pluck, Restricted Plane)",
                                       "Elbow positive (maze, rails, Free Move, other tasks)" };
    // 5 deg, not less: ROS accepts park within 0.15 rad of the command and the impedance spring sags a few
    // cm, so the measured arm at park can be a few degrees off. Anything this close is still out of reach.
    private static final double PARK_TOL_DEG = 5.0;
    // Anywhere else: MECHANICAL ZERO (a known route whatever the arm was left in), then the task's park.
    // Apple centre on the way (base frame), zero -> elbow-negative park: x 0 to 0.19 m in front of the
    // base, y 0, z 1.48 down to 1.10 m; zero -> elbow-positive park: x 0 to 0.20 m, |y| <= 0.02 m, z 1.48
    // down to 1.14 m. Both stay above and behind the trial start (~0.5-0.6 m out). Smallest singular value
    // of the Jacobian 0.235 and 0.241 at the parks (0.0 = singular; zero itself is singular, but this is
    // position control). README, "Start-up posture".
    private static final double[] ZERO_POSE_DEG = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
    private static final double STARTUP_VEL_REL = 0.2;   // PTP speed, fraction of the joint limits

    // SETTLE (class doc).
    private static final String SETTLE_PTP = "ptp";        // the dashboard's "settle=ptp": settle with a PTP every time
    // A move of the app's own that has run this long and moved less than STILL_DEG on every joint over the last
    // report period is reported as paused. A PTP at STARTUP_VEL_REL moves tens of degrees a second.
    private static final long PAUSE_AFTER_MS = 2000;
    private static final double STILL_DEG = 0.05;
    private volatile long move_since_ = 0;                // a PTP of the app's own under way since (ms), else 0
    private volatile boolean paused_ = false;             // for the report: that PTP stands still
    private double[] last_q_deg_ = null;                  // the measured joints one report period ago (watchMove)
    // The run's hold counts as paused when it has not reached COMMANDING_ACTIVE (the overlay running, ROS commanding)
    // this long after it was issued: most likely the cabinet waits for Start before it starts the hold.
    private static final long HOLD_PAUSE_MS = 5000;
    private volatile long hold_since_ = 0;                // the run's hold issued at (ms), else 0
    private volatile boolean hold_active_ = false;        // ...and it has reached COMMANDING_ACTIVE
    private volatile boolean hold_paused_ = false;        // for the report: that hold has not started

    // RELEASE (class doc).
    private static final long HOLD_POLL_MS = 50;          // the running hold: over yet, or a release asked for?
    private static final long HANDLER_WAIT_MS = 200;      // a hold that ended unasked: time for its error to arrive
    private volatile String hold_error_ = null;           // the running hold's error (the moveAsync error handler)
    private volatile String released_ = "";               // for the report: the last Start whose hold the app ended
    private volatile boolean off_path_ = false;           // for the report (OFF THE PATH)
    private boolean off_path_unreadable_ = false;         // said once

    // Damping ratio. The cabinet damps the flange's actual velocity, so along a rail it is felt as drag
    // that grows with speed; lower = lighter to move, but walls and returns may ring. 0.1 is Sunrise's
    // minimum.
    private String[] damping_options_ = { "0.1 (Very light)", "0.2 (Light)", "0.3 (Underdamped)",
                                          "0.7 (Standard)", "1.0 (Critically Damped)" };
    private double[] damping_vals_ = { 0.1, 0.2, 0.3, 0.7, 1.0 };

    // Null-space (elbow) stiffness [Nm/rad]: how firmly the cabinet holds the arm's redundant elbow
    // posture. Translating the flange moves the elbow too, so this is felt as a constant resistance.
    // Lower = lighter; the elbow is then held less firmly, so watch it does not swing. No 0: an unheld
    // elbow drifts under the gravity-compensation residual.
    private String[] ns_stiffness_options_ = { "30 (Standard)", "15 (Light)", "5 (Very light)" };
    private double[] ns_stiffness_vals_ = { 30.0, 15.0, 5.0 };

    /**
     * One SmartPAD selection dialog, with "Cancel" as its last choice. Returns the chosen index, or -1
     * for Cancel (which also requests the app to end).
     */
    private int ask(String question, String[] options) {
        String[] withCancel = new String[options.length + 1];
        System.arraycopy(options, 0, withCancel, 0, options.length);
        withCancel[options.length] = CANCEL;
        int i = applicationUi.displayModalDialog(ApplicationDialogType.QUESTION, question, withCancel);
        if (i == options.length) {
            cancelled_ = true;
            getLogger().info("Cancelled from the set-up questions.");
            return -1;
        }
        return i;
    }

    /**
     * Prompts the user on the SmartPAD to configure the connection. Returns false if Cancel was chosen.
     */
    public boolean request_user_config() {
        int[] c = new int[6];
        if ((c[0] = ask("Select the desired FRI send period [ms]:", send_periods_)) < 0) return false;
        if ((c[1] = ask("Select your remote IP address:", client_names_)) < 0) return false;
        if ((c[2] = ask("Select Cartesian Stiffness (K diagonal):", stiffness_profiles_)) < 0) return false;
        if ((c[3] = ask("Select Damping Ratio (D0):", damping_options_)) < 0) return false;
        if ((c[4] = ask("Select Null-space (elbow) Stiffness [Nm/rad]:", ns_stiffness_options_)) < 0) return false;
        if ((c[5] = ask("Select the task's park pose (the arm goes there now, and ROS takes over there):",
                        park_options_)) < 0) return false;
        settings_source_ = "smartpad";
        settings_task_ = "";
        applySelections(c);
        return true;
    }

    /**
     * Set up the app from one choice per set-up question: c = indices into send_periods_, client_names_,
     * stiffness_profiles_, damping_vals_, ns_stiffness_vals_ and park_tokens_ -- from the six dialogs or
     * from the dashboard's line (configure()). c[5] = -1: the line had no park (an older dashboard), so the
     * elbow-negative park, as before.
     */
    private void applySelections(int[] c) {
        choices_ = norm(c);
        send_period_ = Integer.valueOf(send_periods_[c[0]]);
        getLogger().info("Send period set to: " + send_period_);
        client_name_ = client_names_[c[1]];
        getLogger().info("Remote address set to: " + client_name_);
        K = stiffness_vals_[c[2]];
        profile_name_ = stiffness_profiles_[c[2]];
        getLogger().info("Stiffness Profile set to: " + profile_name_);
        double d0 = damping_vals_[c[3]];
        for (int i = 0; i < 6; i++) {
            D[i] = d0;
        }
        ns_damping = d0;
        getLogger().info("Damping Ratio set to: " + d0);
        ns_stiffness = ns_stiffness_vals_[c[4]];
        getLogger().info("Null-space stiffness set to: " + ns_stiffness);
        park_token_ = park_tokens_[Math.max(c[5], 0)];
        getLogger().info("Park set to: " + park_token_ + (c[5] < 0 ? " (the dashboard did not say: as before)" : ""));

        // Setup the Cartesian Impedance Control Mode with per-axis stiffness & damping
        control_mode_ = new CartesianImpedanceControlMode();
        applyCartesianImpedance(control_mode_, K, D);

        getLogger().info("Control mode set to: Cartesian Impedance Control");
        getLogger().info("Stiffness (X, Y, Z, A, B, C): " + K[0] + ", " + K[1] + ", " + K[2] + 
                         ", " + K[3] + ", " + K[4] + ", " + K[5]);
        ns_damping_used_ = Math.max(NS_DAMPING_MIN, Math.min(ns_damping, 1.0));
        getLogger().info("Damping " + d0 + " (elbow damping " + ns_damping_used_
                         + "), null-space stiffness " + ns_stiffness);
    }

    /**
     * The settings, from the dashboard if it sent a valid line (one dialog), else from the six questions (the
     * five settings and the park; class doc). Returns false if Cancel was chosen.
     */
    private boolean configure() {
        String line = receiveSettingsLine();
        while (line == null) {
            int i = applicationUi.displayModalDialog(ApplicationDialogType.QUESTION,
                "No settings from the dashboard (UDP " + SETTINGS_IN_PORT + ").\n"
                + "Open the dashboard on the ROS computer and select the task, then tap " + TRY_AGAIN + ".",
                TRY_AGAIN, CHOOSE_MANUALLY, CANCEL);
            if (i == 2) {
                cancelled_ = true;
                getLogger().info("Cancelled while waiting for the dashboard's settings.");
                return false;
            }
            if (i != 0) {
                break;
            }
            line = receiveSettingsLine();
        }
        if (line != null) {
            int[] c;
            Map<String, String> f;
            try {
                f = settingsFields(line);
                c = settingsChoices(f);
            } catch (IllegalArgumentException e) {
                getLogger().warn("Settings from the dashboard not used (" + e.getMessage()
                                 + "); asking on the SmartPad instead.");
                return request_user_config();
            }
            String task = f.containsKey("task") ? f.get("task") : "?";
            String text = "Settings from the dashboard for " + task + ":\n\n"
                + "FRI send period: " + send_periods_[c[0]] + " ms\n"
                + "Remote IP: " + client_names_[c[1]] + "\n"
                + "Stiffness: " + stiffness_profiles_[c[2]] + "\n"
                + "Damping: " + damping_options_[c[3]] + "\n"
                + "Elbow stiffness: " + ns_stiffness_options_[c[4]] + " Nm/rad\n"
                + "Park: " + (c[5] < 0 ? park_options_[0] + " (the dashboard did not say)" : park_options_[c[5]])
                + "\n\n" + USE + " moves the arm at once, in position control: "
                + startupRoute(park_tokens_[Math.max(c[5], 0)]) + ". Clear the space around the arm first.";
            int i = applicationUi.displayModalDialog(ApplicationDialogType.QUESTION, text,
                                                     USE, CHOOSE_MANUALLY, CANCEL);
            if (i == 0) {
                getLogger().info("Using the dashboard's settings for " + task + ".");
                settings_source_ = "dashboard";
                settings_task_ = task;
                applySelections(c);
                return true;
            }
            if (i == 2) {
                cancelled_ = true;
                getLogger().info("Cancelled from the dashboard's settings.");
                return false;
            }
            getLogger().info("Choosing the settings manually.");
        }
        return request_user_config();
    }

    /**
     * Wait up to SETTINGS_WAIT_MS for the dashboard's line on UDP SETTINGS_IN_PORT. Returns it, or null
     * (nothing came, or the port could not be opened; logged). Other datagrams are ignored.
     */
    private String receiveSettingsLine() {
        DatagramSocket socket = null;
        try {
            socket = new DatagramSocket(SETTINGS_IN_PORT);
            long deadline = System.currentTimeMillis() + SETTINGS_WAIT_MS;
            byte[] buf = new byte[2048];
            getLogger().info("Waiting up to " + SETTINGS_WAIT_MS + " ms for settings from the dashboard on UDP "
                             + SETTINGS_IN_PORT + "...");
            while (true) {
                long left = deadline - System.currentTimeMillis();
                if (left <= 0) {
                    break;
                }
                socket.setSoTimeout((int) left);
                DatagramPacket packet = new DatagramPacket(buf, buf.length);
                try {
                    socket.receive(packet);
                } catch (SocketTimeoutException e) {
                    break;
                }
                String text = new String(packet.getData(), 0, packet.getLength(), "US-ASCII").trim();
                if (text.startsWith(SETTINGS_MAGIC + ";")) {
                    dashboard_ = packet.getAddress();
                    getLogger().info("Settings from the dashboard at " + packet.getAddress().getHostAddress()
                                     + ": " + text);
                    return text;
                }
            }
            getLogger().info("No settings from the dashboard within " + SETTINGS_WAIT_MS + " ms.");
        } catch (Exception e) {
            getLogger().warn("Cannot receive settings from the dashboard (" + e + ").");
        } finally {
            if (socket != null) {
                socket.close();
            }
        }
        return null;
    }

    /** The dashboard's line as key -> value ("k=v" fields after the magic, separated by ';'). */
    private static Map<String, String> settingsFields(String line) {
        Map<String, String> f = new HashMap<String, String>();
        String[] parts = line.split(";");
        for (int i = 1; i < parts.length; i++) {
            int eq = parts[i].indexOf('=');
            if (eq <= 0) {
                throw new IllegalArgumentException("bad field '" + parts[i] + "'");
            }
            f.put(parts[i].substring(0, eq), parts[i].substring(eq + 1));
        }
        return f;
    }

    /**
     * The dashboard's values as indices into the app's own choices (applySelections); any other value is
     * refused. No park field (an older dashboard): c[5] = -1, the elbow-negative park.
     */
    private int[] settingsChoices(Map<String, String> f) {
        int[] c = new int[6];
        c[0] = choiceIndex("period", send_periods_, need(f, "period"));
        c[1] = choiceIndex("ip", client_names_, need(f, "ip"));
        c[2] = choiceIndex("profile", stiffness_profiles_, need(f, "profile"));
        c[3] = valueIndex("damping", damping_vals_, need(f, "damping"));
        c[4] = valueIndex("elbow", ns_stiffness_vals_, need(f, "elbow"));
        c[5] = f.containsKey("park") ? choiceIndex("park", park_tokens_, f.get("park")) : -1;
        return c;
    }

    private static String need(Map<String, String> f, String key) {
        String v = f.get(key);
        if (v == null) {
            throw new IllegalArgumentException("no " + key);
        }
        return v;
    }

    private static int choiceIndex(String key, String[] choices, String value) {
        for (int i = 0; i < choices.length; i++) {
            if (choices[i].equals(value)) {
                return i;
            }
        }
        throw new IllegalArgumentException(key + " '" + value + "' is not one of the app's choices");
    }

    private static int valueIndex(String key, double[] values, String value) {
        double v;
        try {
            v = Double.parseDouble(value);
        } catch (NumberFormatException e) {
            throw new IllegalArgumentException(key + " '" + value + "' is not a number");
        }
        for (int i = 0; i < values.length; i++) {
            if (Math.abs(values[i] - v) < 1e-6) {
                return i;
            }
        }
        throw new IllegalArgumentException(key + " '" + value + "' is not one of the app's choices");
    }

    /**
     * Applies per-axis Cartesian stiffness and damping to the impedance control mode, clamping
     * every value to the Sunrise-valid range. Centralising this lets the stiffness profiles be
     * anisotropic (e.g. stiff perpendicular to a plane, soft along it) so the cabinet itself can
     * act as a hardware virtual fixture.
     */
    private void applyCartesianImpedance(CartesianImpedanceControlMode mode, double[] k, double[] d) {
        CartDOF[] dof = { CartDOF.X, CartDOF.Y, CartDOF.Z, CartDOF.A, CartDOF.B, CartDOF.C };
        for (int i = 0; i < 6; i++) {
            double ki = Math.max(0.0, Math.min(k[i], K_MAX[i]));
            double di = Math.max(0.1, Math.min(d[i], 1.0));
            mode.parametrize(dof[i]).setStiffness(ki);
            mode.parametrize(dof[i]).setDamping(di);
        }
        mode.setNullSpaceStiffness(ns_stiffness);
        // Null-space damping has a narrower valid range than the Cartesian damping (0.3 .. 1.0 against
        // 0.1 .. 1.0), so a Cartesian damping of 0.1 or 0.2 keeps the elbow damping at 0.3.
        mode.setNullSpaceDamping(Math.max(NS_DAMPING_MIN, Math.min(ns_damping, 1.0)));
    }

    /**
     * The park pose (degrees, A1..A7) for a park token: elbow_neg or elbow_pos, mapped to this app's own
     * constants. The one place the choice is made; any other token is refused (IllegalArgumentException).
     */
    static double[] targetPark(String token) {
        return PARK_POSES_DEG[choiceIndex("park", park_tokens_, token)];
    }

    /**
     * Put the arm at the park of `parkToken` (targetPark()), in position control, with no prompt (class
     * doc, step 1): from within PARK_TOL_DEG of either park, one joint PTP to it; from anywhere else,
     * mechanical zero, then the park.
     */
    private void moveToStartupPose(String parkToken) {
        double[] park = targetPark(parkToken);
        JointPosition now = lbr_.getCurrentJointPosition();
        // HANDOVER. ROS takes over at the task's own park, right after a PTP under the position controller,
        // so its first move is short and stays on the task's side of the straight elbow. ROS checks the
        // external torque on every joint as it switches the arm into impedance (external_torque_limit in
        // lbr_system_config.yaml). On the rig (2026-12-02) a maze start failed that check at the elbow-
        // positive park with the limit at 2.0 Nm (A2 read 2.2 Nm); production runs with 4.0 Nm, and the
        // test stack must too. From one park to the other the PTP crosses the straight elbow high over the
        // base, in position control: the apple stays 0.17-0.20 m in front of the base, |y| <= 0.02 m, and
        // 1.10-1.38 m up, above and behind the trial start, in either direction (README, "Start-up posture").
        if (nearAPark(now)) {
            getLogger().info("Already at a park pose: moving to the " + parkToken + " park in position control.");
            ptpDeg(park);
            getLogger().info("At the " + parkToken + " park.");
            idle_since_ = System.currentTimeMillis();
            return;
        }
        getLogger().info("Moving to mechanical zero in position control...");
        ptpDeg(ZERO_POSE_DEG);
        getLogger().info("Moving to the " + parkToken + " park in position control...");
        ptpDeg(park);
        getLogger().info("At the " + parkToken + " park.");
        idle_since_ = System.currentTimeMillis();
    }

    /** True if the arm is within PARK_TOL_DEG of either park: moveToStartupPose then goes there in one PTP. */
    private static boolean nearAPark(JointPosition q) {
        return near(q, PARK_ELBOW_NEG_DEG) || near(q, PARK_ELBOW_POS_DEG);
    }

    /** How moveToStartupPose would take the arm from where it is now to the `parkToken` park, for the dialogs. */
    private String startupRoute(String parkToken) {
        JointPosition now = lbr_.getCurrentJointPosition();
        if (!nearAPark(now)) {
            return "to mechanical zero, then to that park";
        }
        return near(now, targetPark(parkToken)) ? "one short move onto that park"
                                                : "one move to that park, high over the base";
    }

    /** True if every joint of `q` is within PARK_TOL_DEG of `deg`. */
    private static boolean near(JointPosition q, double[] deg) {
        for (int i = 0; i < deg.length; i++) {
            if (Math.abs(Math.toDegrees(q.get(i)) - deg[i]) > PARK_TOL_DEG) {
                return false;
            }
        }
        return true;
    }

    private void ptpDeg(double[] deg) {
        double[] rad = new double[deg.length];
        for (int i = 0; i < rad.length; i++) {
            rad[i] = Math.toRadians(deg[i]);
        }
        move_since_ = System.currentTimeMillis();
        try {
            lbr_.move(ptp(new JointPosition(rad)).setJointVelocityRel(STARTUP_VEL_REL));
        } finally {
            move_since_ = 0;
            paused_ = false;
        }
    }

    /**
     * Once per report period (SETTLE): "paused" while a PTP of the app's own has run PAUSE_AFTER_MS and the arm
     * stood still since the last call, or while the run's hold has not reached COMMANDING_ACTIVE HOLD_PAUSE_MS after
     * it was issued. Said once in the log per pause.
     */
    private void watchMove() {
        double[] q = degrees(lbr_.getCurrentJointPosition());
        boolean still = last_q_deg_ != null && maxGapDeg(q, last_q_deg_) < STILL_DEG;
        last_q_deg_ = q;
        long since = move_since_;
        boolean p = since > 0 && System.currentTimeMillis() - since >= PAUSE_AFTER_MS && still;
        if (p && !paused_) {
            String mode = operationMode();
            getLogger().warn("The move is paused (" + mode + "): "
                             + ("AUT".equals(mode) ? "press Start" : "hold the enabling switch and press Start")
                             + " on the SmartPad.");
        }
        paused_ = p && move_since_ > 0;

        // The run's hold (item 27, 2026-12-14: three Starts to get back to running after a paused PTP; whether the
        // hold itself waits for Start is unknown). Only before it first reaches COMMANDING_ACTIVE: at a run end
        // the session drops first and the hold ends a moment later, which is not a pause.
        long hold = hold_since_;
        if (hold > 0 && "COMMANDING_ACTIVE".equals(fri_state_)) {
            hold_active_ = true;
        }
        boolean h = hold > 0 && !hold_active_ && System.currentTimeMillis() - hold >= HOLD_PAUSE_MS;
        if (h && !hold_paused_) {
            String mode = operationMode();
            getLogger().warn("Run " + runs_ + ": the hold has not started after " + (HOLD_PAUSE_MS / 1000) + " s (FRI "
                             + fri_state_ + "), so it is probably paused (" + mode + "): "
                             + ("AUT".equals(mode) ? "press Start" : "hold the enabling switch and press Start")
                             + " on the SmartPad.");
        }
        hold_paused_ = h && hold_since_ > 0;
        watchPath();
    }

    /**
     * Once per report period, between runs and with no move of the app's own under way (OFF THE PATH): whether the
     * cabinet wants the robot repositioned before the app can go on. Said once in the log per time.
     */
    private void watchPath() {
        boolean off = false;
        if (hold_since_ == 0 && move_since_ == 0 && runs_ > 0) {
            try {
                off = getRecovery().isRecoveryRequired();
            } catch (Exception e) {
                if (!off_path_unreadable_) {
                    off_path_unreadable_ = true;
                    getLogger().warn("Cannot read whether the robot is off its path (" + e + "); a motion pause between "
                                     + "runs will not be reported.");
                }
            }
        }
        if (off && !off_path_) {
            String mode = operationMode();
            getLogger().warn("The cabinet paused after run " + runs_ + ": the arm is off its planned path (" + mode + "). "
                             + ("AUT".equals(mode) ? "Hold" : "Hold the enabling switch and hold")
                             + " Start on the SmartPad until the arm stops, then press Start again.");
        } else if (!off && off_path_) {
            getLogger().info("The arm is back on its path.");
        }
        off_path_ = off;
    }

    /** The operating mode (T1, T2, AUT, CRR) as the cabinet names it, or "unknown". */
    private String operationMode() {
        try {
            return String.valueOf(lbr_.getSafetyState().getOperationMode());
        } catch (Exception e) {
            return "unknown";
        }
    }

    private static double[] degrees(JointPosition q) {
        double[] d = new double[7];
        for (int i = 0; i < d.length; i++) {
            d[i] = Math.toDegrees(q.get(i));
        }
        return d;
    }

    /** The largest |a[i] - b[i]| over the joints. */
    private static double maxGapDeg(double[] a, double[] b) {
        double m = 0.0;
        for (int i = 0; i < a.length; i++) {
            m = Math.max(m, Math.abs(a[i] - b[i]));
        }
        return m;
    }

    /** The joint (1-7) with the largest |a[i] - b[i]|. */
    private static int maxGapJoint(double[] a, double[] b) {
        int j = 0;
        for (int i = 1; i < a.length; i++) {
            if (Math.abs(a[i] - b[i]) > Math.abs(a[j] - b[j])) {
                j = i;
            }
        }
        return j + 1;
    }

    /** "ptp" if the dashboard's fresh line says settle=ptp, else "skip" (SETTLE). */
    private String settleMode() {
        String line = latest_line_;
        if (line == null || System.currentTimeMillis() - latest_line_ms_ > LINE_FRESH_MS) {
            return "skip";
        }
        try {
            return SETTLE_PTP.equals(settingsFields(line).get("settle")) ? SETTLE_PTP : "skip";
        } catch (IllegalArgumentException e) {
            return "skip";
        }
    }

    /**
     * After a run that ended at the `park` park, within PARK_TOL_DEG (SETTLE): true to hold the arm where the run left
     * it, false for a settling PTP (only when the dashboard's line says settle=ptp). Logs how far the arm is from it.
     */
    private boolean holdWhereRunEnded(String park) {
        double[] now = degrees(lbr_.getCurrentJointPosition());
        double[] pose = targetPark(park);
        getLogger().info(String.format(Locale.ROOT, "Run %d ended %.2f deg from the %s park (A%d).", runs_,
                         maxGapDeg(now, pose), park, maxGapJoint(now, pose)));
        if (SETTLE_PTP.equals(settleMode())) {
            getLogger().info("The dashboard asks for a settling PTP after every run (settle=ptp).");
            return false;
        }
        getLogger().info("Holding the arm where the run left it: no settling move (ROS's first move parks it).");
        return true;
    }

    /** The report (class doc), as one JSON line, built anew every second: it changes between runs. */
    private String reportJson() {
        String[] answer = answer_;
        return String.format(Locale.ROOT,
            "{\"app\": \"LbrImpedanceControlServer\", \"stiffness_profile\": \"%s\", "
            + "\"stiffness\": [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f], \"damping\": %.2f, "
            + "\"nullspace_stiffness\": %.1f, \"nullspace_damping\": %.2f, \"send_period_ms\": %d, "
            + "\"remote_ip\": \"%s\", \"tool\": \"%s\", \"startup\": \"park\", \"park\": \"%s\", "
            + "\"source\": \"%s\", \"task\": \"%s\", \"keep_alive\": true, \"listening\": %s, "
            + "\"state\": \"%s\", \"mode\": \"%s\", \"paused\": %s, \"runs\": %d, \"answered\": \"%s\", "
            + "\"answer\": \"%s\", \"off_path\": %s, \"can_release\": true, \"released\": \"%s\"}",
            profile_name_, K[0], K[1], K[2], K[3], K[4], K[5], D[0], ns_stiffness, ns_damping_used_,
            send_period_, client_name_, EE_TOOL_TEMPLATE, park_token_, settings_source_, jsonText(settings_task_),
            hearsDashboard(), state_, jsonText(operationMode()), paused_ || hold_paused_ || off_path_, runs_, jsonText(answer[0]), answer[1],
            off_path_, jsonText(released_));
    }

    /**
     * True while the app hears the dashboard: the listener holds SETTINGS_IN_PORT and a line came within
     * LINE_FRESH_MS. Reported as "listening": without it the app cannot see a Start's request, so the dashboard
     * does not wait for a dialog that would never come (smartpad_sender.start_gate).
     */
    private boolean hearsDashboard() {
        return listen_socket_ != null && latest_line_ != null
               && System.currentTimeMillis() - latest_line_ms_ <= LINE_FRESH_MS;
    }

    private static String jsonText(String s) {
        return s.replace("\\", "\\\\").replace("\"", "\\\"");
    }

    /**
     * Send the report to the ROS computer (SETTINGS_PORT) and the dashboard (STATUS_PORT) once a second
     * until the app ends (see the class doc). A failed send is logged once and the app carries on.
     */
    private void startSettingsReport() {
        reporting_ = true;
        Thread t = new Thread(new Runnable() {
            @Override
            public void run() {
                DatagramSocket socket = null;
                boolean warned = false;
                try {
                    socket = new DatagramSocket();
                    while (reporting_) {
                        try {
                            watchMove();
                        } catch (Exception e) {
                            paused_ = false;        // never stop the report for it
                        }
                        try {
                            byte[] data = reportJson().getBytes("UTF-8");
                            InetAddress to = InetAddress.getByName(client_name_);
                            socket.send(new DatagramPacket(data, data.length, to, SETTINGS_PORT));
                            InetAddress dash = dashboard_;      // the dashboard, wherever the ROS client is
                            socket.send(new DatagramPacket(data, data.length, dash != null ? dash : to, STATUS_PORT));
                        } catch (Exception e) {
                            if (!warned) {
                                warned = true;
                                getLogger().warn("Settings report to " + client_name_ + ":" + SETTINGS_PORT + "/"
                                                 + STATUS_PORT + " failed (" + e + "); the app carries on without it.");
                            }
                        }
                        Thread.sleep(SETTINGS_PERIOD_MS);
                    }
                } catch (Exception e) {
                    getLogger().warn("Settings report stopped: " + e);
                } finally {
                    if (socket != null) {
                        socket.close();
                    }
                }
            }
        }, "settings-report");
        t.setDaemon(true);
        t.start();
        getLogger().info("Reporting the SmartPad settings to " + client_name_ + ":" + SETTINGS_PORT + " (ROS) and :"
                         + STATUS_PORT + " (dashboard) every " + SETTINGS_PERIOD_MS + " ms.");
    }

    /**
     * Keep the dashboard's latest settings line (UDP SETTINGS_IN_PORT) for the waits between runs. Started
     * after configure(), which reads the port itself. If the port cannot be opened, or receiving fails, the
     * listener says so once and tries again every second until the app ends; meanwhile the report says
     * "listening": false and the app keeps its settings.
     */
    private void startSettingsListener() {
        listening_ = true;
        Thread t = new Thread(new Runnable() {
            @Override
            public void run() {
                byte[] buf = new byte[2048];
                boolean failing = false;
                while (listening_) {
                    try {
                        if (listen_socket_ == null) {
                            DatagramSocket socket = new DatagramSocket(SETTINGS_IN_PORT);
                            socket.setSoTimeout(1000);
                            listen_socket_ = socket;
                            if (failing) {
                                failing = false;
                                getLogger().info("Listening for the dashboard's settings again (UDP " + SETTINGS_IN_PORT + ").");
                            }
                        }
                        DatagramPacket packet = new DatagramPacket(buf, buf.length);
                        listen_socket_.receive(packet);
                        String text = new String(packet.getData(), 0, packet.getLength(), "US-ASCII").trim();
                        if (text.startsWith(SETTINGS_MAGIC + ";")) {
                            dashboard_ = packet.getAddress();
                            latest_line_ = text;
                            latest_line_ms_ = System.currentTimeMillis();
                        }
                    } catch (SocketTimeoutException e) {
                        // nothing this second
                    } catch (Exception e) {
                        closeListenSocket();
                        if (!listening_) {
                            return;
                        }
                        if (!failing) {
                            failing = true;
                            getLogger().warn("Cannot hear the dashboard's settings on UDP " + SETTINGS_IN_PORT + " (" + e
                                             + "); trying again every second. Until then the app keeps its settings "
                                             + "and the dashboard does not start a task with other settings.");
                        }
                        try {
                            Thread.sleep(1000);
                        } catch (InterruptedException ie) {
                            return;
                        }
                    }
                }
            }
        }, "settings-listener");
        t.setDaemon(true);
        t.start();
    }

    private void closeListenSocket() {
        DatagramSocket socket = listen_socket_;
        listen_socket_ = null;
        if (socket != null) {
            socket.close();
        }
    }

    /**
     * TTL pulse on EL2124 output `output` (1-4) for `widthMs`, for the NSP. Returns at once; false if
     * the outputs are unavailable or the arguments are out of range (TtlPulser).
     */
    public boolean sendTtlPulse(int output, int widthMs) {
        return ttl_ != null && ttl_.pulse(output, widthMs);
    }

    /** Open the TTL outputs and their UDP command port. Optional: the app runs the same without them. */
    private void startTtlOutputs() {
        ttl_ = TtlPulser.create(lbr_.getController());
        if (!ttl_.isAvailable()) {
            getLogger().info("Neural-sync TTL outputs unavailable (" + ttl_.reason() + ").");
            return;
        }
        if (ttl_.listen(TtlPulser.DEFAULT_PORT)) {
            getLogger().info("Neural-sync TTL outputs ready; pulse commands on UDP " + TtlPulser.DEFAULT_PORT + ".");
        } else {
            getLogger().warn("Neural-sync TTL outputs ready, but UDP " + TtlPulser.DEFAULT_PORT
                             + " is busy: only sendTtlPulse() in this app can pulse them.");
        }
    }

    /** A new FRI session for the ROS 2 client, with the settings in use. Not yet awaited. */
    private void openFri() {
        fri_configuration_ = FRIConfiguration.createRemoteConfiguration(lbr_, client_name_);
        fri_configuration_.setSendPeriodMilliSec(send_period_);
        fri_session_ = new FRISession(fri_configuration_);
        fri_state_ = "IDLE";
        awaits_ = 0;

        // We configure FRI to accept POSITION commands from ROS 2.
        // Because the robot is in Cartesian Impedance Mode, these positions act
        // as the "target equilibrium" resting point of the virtual springs, not rigid setpoints.
        fri_overlay_ = new FRIJointOverlay(fri_session_, ClientCommandMode.POSITION);

        fri_session_.addFRISessionListener(new IFRISessionListener() {
            @Override
            public void onFRISessionStateChanged(FRIChannelInformation info) {
                fri_state_ = String.valueOf(info.getFRISessionState());
                if (hold_since_ > 0 && "COMMANDING_ACTIVE".equals(fri_state_)) {
                    hold_active_ = true;                // the run's hold has started (watchMove)
                }
                if ("running".equals(state_)) {       // not every second while waiting
                    getLogger().info("Session State change " + info.getFRISessionState().toString());
                }
            }

            @Override
            public void onFRIConnectionQualityChanged(FRIChannelInformation info) {
                if ("running".equals(state_)) {
                    getLogger().info("Quality change signalled " + info.getQuality());
                    getLogger().info("Jitter " + info.getJitter());
                    getLogger().info("Latency " + info.getLatency());
                }
            }
        });
    }

    private void closeFri() {
        if (fri_session_ != null) {
            try {
                fri_session_.close();
            } catch (Exception e) {
                getLogger().warn("Closing the FRI session: " + e);
            }
            fri_session_ = null;
        }
    }

    /**
     * Wait for the ROS 2 client (KEEP_ALIVE in the class doc): one FRI session, awaited AWAIT_STEP_S at a
     * time, with the dashboard's start requests answered in between. Returns true once ROS is connected
     * with settings the dashboard's line agrees with; false if the app should end (no run for
     * IDLE_LIMIT_MS, or End app).
     */
    private boolean awaitRos() {
        getLogger().info("Waiting for ROS (Start on the dashboard), connecting to " + client_name_
                         + ". The app ends after " + (IDLE_LIMIT_MS / 60000) + " min with no run.");
        while (true) {
            if (System.currentTimeMillis() - idle_since_ > IDLE_LIMIT_MS && !startArrives()) {
                getLogger().info("No run for " + (IDLE_LIMIT_MS / 60000) + " min: ending the app. "
                                 + "Start it again on the SmartPad for the next run.");
                return false;
            }
            if (!answerStartRequest()) {
                return false;
            }
            if (releasedStartOnLine()) {
                try {
                    Thread.sleep(100);      // the released run's launch is still ending (RELEASE)
                } catch (InterruptedException e) {
                    return false;
                }
                continue;
            }
            if (fri_session_ == null) {
                openFri();
            }
            state_ = "waiting";             // only now: a session is open and no dialog or move is under way
            try {
                awaits_++;
                fri_session_.await(AWAIT_STEP_S, TimeUnit.SECONDS);
            } catch (TimeoutException e) {
                if (!reawait_ok_ && "IDLE".equals(fri_state_)) {
                    closeFri();             // fallback: a new session next time, only while no client is connecting
                }
                continue;
            } catch (RuntimeException e) {
                if (awaits_ <= 1) {
                    throw e;                // the first await on a new session: a real fault, end as before
                }
                if (reawait_ok_) {
                    reawait_ok_ = false;
                    getLogger().warn("Awaiting the same FRI session again failed (" + e + "); from now on a new "
                                     + "session after each wait, never while a client is connecting.");
                }
                closeFri();
                continue;
            }
            String why = startLineRefusal();
            if (why != null) {
                closeFri();                 // ROS came for other settings: ask first (answerStartRequest)
                continue;
            }
            String line = latest_line_;
            run_start_ = line != null && System.currentTimeMillis() - latest_line_ms_ <= LINE_FRESH_MS ? startOf(line) : "";
            getLogger().info("FRI connection established.");
            return true;
        }
    }

    /** The start=<id> on the dashboard's fresh line, or "" (no fresh line, or no Start on it). */
    private String freshStart() {
        String line = latest_line_;
        return line != null && System.currentTimeMillis() - latest_line_ms_ <= LINE_FRESH_MS ? startOf(line) : "";
    }

    /** True while the dashboard's line still names the Start whose hold the app ended (RELEASE). */
    private boolean releasedStartOnLine() {
        return released_.length() > 0 && released_.equals(freshStart());
    }

    /** True if the dashboard's fresh line asks to end the hold of the run in progress ("release=<its start id>"). */
    private boolean releaseAsked() {
        String line = latest_line_;
        if (run_start_.length() == 0 || line == null || System.currentTimeMillis() - latest_line_ms_ > LINE_FRESH_MS) {
            return false;
        }
        try {
            return run_start_.equals(settingsFields(line).get("release"));
        } catch (IllegalArgumentException e) {
            return false;
        }
    }

    /**
     * Failed moveAsync motions, which is only the run's hold (RELEASE): keep the app alive whatever the error. With no
     * handler, a null answer or an exception in here, Sunrise ends the app.
     */
    private void keepAliveOnHoldErrors() {
        getApplicationControl().registerMoveAsyncErrorHandler(new IErrorHandler() {
            @Override
            public ErrorHandlingAction handleError(Device device, IMotionContainer failed, List<IMotionContainer> canceled) {
                String why = "unknown error";
                try {
                    why = String.valueOf(failed.getErrorMessage());
                } catch (Exception e) {
                    // the message is only for the log
                }
                hold_error_ = why;
                return ErrorHandlingAction.Ignore;
            }
        });
    }

    /**
     * The run: hold with the FRI overlay (ROS moves the equilibrium) until ROS goes away, or until the dashboard asks
     * the app to end the hold (RELEASE). Closes the FRI session either way. False if the app is being ended.
     */
    private boolean serveRun() {
        boolean asked = false;
        boolean ended = false;
        IMotionContainer hold = null;
        hold_error_ = null;
        hold_active_ = false;
        hold_since_ = System.currentTimeMillis();
        try {
            hold = lbr_.getFlange().moveAsync(
                positionHold(control_mode_, -1, TimeUnit.SECONDS)
                .addMotionOverlay(fri_overlay_)
            );
            while (!hold.isFinished() && hold_error_ == null) {
                if (!asked && releaseAsked()) {
                    asked = true;
                    getLogger().info("Run " + runs_ + ": the dashboard asks for the end of the hold (the arm is parked).");
                    hold.cancel();
                }
                Thread.sleep(HOLD_POLL_MS);
            }
            ended = true;
            if (!asked && hold_error_ == null) {
                Thread.sleep(HANDLER_WAIT_MS);
            }
            String why = hold_error_;
            if (asked) {
                getLogger().info("Run " + runs_ + " ended: the app ended the hold before ROS left"
                                 + (why == null ? "." : " (" + why + ")."));
            } else {
                getLogger().info("Run " + runs_ + " ended: the FRI client went away (" + why + ").");
            }
        } catch (CommandInvalidException e) {
            ended = true;
            getLogger().info("Run " + runs_ + " ended: the FRI client went away (" + e.getMessage() + ").");
        } catch (InterruptedException e) {
            getLogger().info("Run " + runs_ + ": the app is being ended.");
            return false;
        } finally {
            hold_since_ = 0;
            hold_paused_ = false;
            if (!ended && hold != null) {
                try {
                    hold.cancel();          // the app is ending: never leave the hold running behind it
                } catch (RuntimeException e) {
                    getLogger().warn("Cancelling the hold: " + e);
                }
            }
            closeFri();
        }
        if (asked) {
            released_ = run_start_;         // last: the dashboard ends the launch once the report says so
        }
        return true;
    }

    /**
     * True if a dashboard Start is under way: its id is on the fresh line, it is not the last run's own (still
     * sent while the dashboard stops that run) and it was not declined here (keep, invalid, cancelled).
     */
    private boolean startUnderWay() {
        String start = freshStart();
        String[] answer = answer_;
        return start.length() > 0 && !start.equals(run_start_) && !(start.equals(answer[0]) && !"use".equals(answer[1]));
    }

    /**
     * At the idle limit (IDLE_LIMIT): true if a Start is under way now, or arrives within ENDING_GRACE_MS while
     * the report says "ending"; the idle time then starts again. A Start the dashboard launched as the limit
     * passed (it saw "waiting") puts its id on the line within a second, before ROS can connect.
     */
    private boolean startArrives() {
        long until = System.currentTimeMillis() + ENDING_GRACE_MS;
        state_ = "ending";
        while (!startUnderWay()) {
            if (System.currentTimeMillis() >= until) {
                return false;
            }
            try {
                Thread.sleep(100);
            } catch (InterruptedException e) {
                return false;
            }
        }
        getLogger().info("A Start from the dashboard is under way at the idle limit: the app stays.");
        idle_since_ = System.currentTimeMillis();
        return true;
    }

    /**
     * After ROS connected: null if the dashboard's line agrees with the settings in use, else why not. A
     * Start ("start=<id>") for other settings must not run with these (class doc, KEEP_ALIVE). No fresh line,
     * or one without a Start (a launch from a terminal), accepts the connection.
     */
    private String startLineRefusal() {
        String line = latest_line_;
        if (line == null || System.currentTimeMillis() - latest_line_ms_ > LINE_FRESH_MS) {
            return null;
        }
        String start = startOf(line);
        if (start.length() == 0) {
            return null;
        }
        int[] c = null;
        try {
            c = settingsChoices(settingsFields(line));
        } catch (IllegalArgumentException e) {
            // invalid: refused below
        }
        if (c != null && Arrays.equals(norm(c), choices_)) {
            return null;
        }
        String why = "ROS connected for a dashboard Start with other settings than the app's ("
                     + (start.equals(answer_[0]) ? "answered " + answer_[1] : "not yet answered")
                     + "): session closed. Stop on the dashboard, then Start again.";
        if (!start.equals(refused_start_)) {
            refused_start_ = start;
            getLogger().warn(why);
        }
        return why;
    }

    /**
     * The dashboard asks to start a task with other settings ("start=<id>" in its line; class doc): ONE
     * dialog, Use / Keep current / End app, answered once per request. Returns false for End app.
     */
    private boolean answerStartRequest() {
        String line = latest_line_;
        if (line == null || System.currentTimeMillis() - latest_line_ms_ > LINE_FRESH_MS) {
            return true;
        }
        String start = startOf(line);
        if (start.length() == 0 || start.equals(answer_[0])) {
            return true;                    // browsing, or already answered
        }
        Map<String, String> f;
        int[] c;
        try {
            f = settingsFields(line);
            c = settingsChoices(f);
        } catch (IllegalArgumentException e) {
            getLogger().warn("Start request from the dashboard not used (" + e.getMessage() + "); keeping the settings.");
            answer_ = new String[] { start, "invalid" };
            return true;
        }
        if (Arrays.equals(norm(c), choices_)) {
            return true;                    // the same settings and park: the dashboard launches by itself
        }
        String task = f.containsKey("task") ? f.get("task") : "?";
        String text = "The dashboard wants to start " + task + " with other settings:\n\n"
            + "FRI send period: " + send_periods_[c[0]] + " ms\n"
            + "Remote IP: " + client_names_[c[1]] + "\n"
            + "Stiffness: " + stiffness_profiles_[c[2]] + "\n"
            + "Damping: " + damping_options_[c[3]] + "\n"
            + "Elbow stiffness: " + ns_stiffness_options_[c[4]] + " Nm/rad\n"
            + "Park: " + park_options_[norm(c)[5]] + "\n\n"
            + "Now: " + profile_name_ + ", " + parkName(park_token_)
            + (settings_task_.length() > 0 ? " (" + settings_task_ + ")" : "") + "."
            + (norm(c)[5] != choices_[5] ? "\n\n" + USE + " moves the arm first, in position control: "
               + startupRoute(park_tokens_[norm(c)[5]]) + ". Clear the space around the arm first." : "");
        // "asking" until the answer is carried out; "waiting" again only once awaitRos has a session open, so
        // the dashboard never launches ROS during the move to another park (start_gate).
        state_ = "asking";
        int i = applicationUi.displayModalDialog(ApplicationDialogType.QUESTION, text, USE, KEEP_CURRENT, END_APP);
        idle_since_ = System.currentTimeMillis();
        if (i == 2) {
            getLogger().info("Ended from the dashboard's start request.");
            return false;
        }
        if (i == 0 && !start.equals(freshStart())) {
            // The dialog cannot be closed from here, so a Start cancelled on the dashboard (or replaced by
            // another) leaves it open: its Use must not apply the old request. A new Start is asked anew.
            getLogger().info("Use tapped for " + task + ", but the dashboard no longer asks for that Start (Cancel "
                             + "start, or another Start): keeping the current settings.");
            answer_ = new String[] { start, "cancelled" };
            return true;
        }
        if (i == 0) {
            getLogger().info("Using the dashboard's settings for " + task + ".");
            boolean sessionChanged = c[0] != choices_[0] || c[1] != choices_[1];
            boolean parkChanged = norm(c)[5] != choices_[5];
            if (parkChanged) {
                state_ = "parking";         // before the report shows the new park: no launch until the arm is there
            }
            settings_source_ = "dashboard";
            settings_task_ = task;
            applySelections(c);
            if (sessionChanged || parkChanged) {
                closeFri();                 // send period and remote IP belong to the session; no client during a PTP
            }
            if (parkChanged) {
                moveToStartupPose(park_token_);     // the task's own park before FRI opens again (HANDOVER)
            }
            answer_ = new String[] { start, "use" };
        } else {
            getLogger().info("Keeping the current settings; the dashboard will not start " + task + ".");
            answer_ = new String[] { start, "keep" };
        }
        return true;
    }

    private static String startOf(String line) {
        int i = line.indexOf(";start=");
        if (i < 0) {
            return "";
        }
        int end = line.indexOf(';', i + 1);
        return end < 0 ? line.substring(i + 7) : line.substring(i + 7, end);
    }

    /** `c` with no park (-1, an older dashboard) as the elbow-negative park, which it means: for comparisons. */
    private static int[] norm(int[] c) {
        int[] n = c.clone();
        n[5] = Math.max(n[5], 0);
        return n;
    }

    /** The park question's text for a park token. */
    private String parkName(String token) {
        return park_options_[choiceIndex("park", park_tokens_, token)];
    }

    /**
     * Set the app's park (its sixth setting; the report says it) without changing the other settings. They no
     * longer are one task's, so the report names no task.
     */
    private void setPark(String token) {
        park_token_ = token;
        choices_[5] = choiceIndex("park", park_tokens_, token);
        settings_task_ = "";
        getLogger().info("Park set to: " + park_token_);
    }

    /**
     * The park of the next task on the dashboard (its fresh, valid line), else the app's own: where "Move to
     * park" goes after a run that ended away from park. The ended run's own line (its start=<id>, sent while the
     * dashboard stops it) does not count.
     */
    private String nextTaskPark() {
        String line = latest_line_;
        if (line != null && System.currentTimeMillis() - latest_line_ms_ <= LINE_FRESH_MS
                && !(run_start_.length() > 0 && run_start_.equals(startOf(line)))) {
            try {
                int[] c = norm(settingsChoices(settingsFields(line)));
                return park_tokens_[c[5]];
            } catch (IllegalArgumentException e) {
                // invalid: the app's own park
            }
        }
        return park_token_;
    }

    /** The park token whose pose the arm is within PARK_TOL_DEG of, or null if neither. */
    private String parkAt() {
        JointPosition now = lbr_.getCurrentJointPosition();
        for (int i = 0; i < PARK_POSES_DEG.length; i++) {
            if (near(now, PARK_POSES_DEG[i])) {
                return park_tokens_[i];
            }
        }
        return null;
    }

    @Override
    public void initialize() {
        // Attach the end-effector tool so the controller accounts for its load in gravity
        // compensation. With loadData=0 in the template this is equivalent to a bare flange (safe);
        // once the EE is mounted and its loadData is filled + re-synced, the same call compensates it.
        ee_tool_ = getApplicationData().createFromTemplate(EE_TOOL_TEMPLATE);
        ee_tool_.attachTo(lbr_.getFlange());
        getLogger().info("Attached tool template '" + EE_TOOL_TEMPLATE + "' to the flange.");
        startTtlOutputs();

        if (configure()) {
            startSettingsReport();
            startSettingsListener();
        }
    }

    @Override
    public void run() {
        if (cancelled_) {
            return;                 // Cancel chosen in a set-up question
        }
        keepAliveOnHoldErrors();
        // To the task's park in position control BEFORE ROS connects -- see the class doc.
        state_ = "parking";
        moveToStartupPose(park_token_);
        while (true) {
            if (!awaitRos()) {
                state_ = "ending";          // not "waiting" while the report runs on until dispose()
                return;
            }
            runs_++;
            state_ = "running";
            getLogger().info("Run " + runs_ + " of this app session: ROS has taken over at the " + park_token_ + " park.");
            if (!serveRun()) {
                state_ = "ending";
                return;
            }
            idle_since_ = System.currentTimeMillis();
            String at = parkAt();
            if (at != null) {
                // Hold the park the run ended at (KEEP_ALIVE), never cross to the other one without a person: if
                // that is not the app's park (a run from a terminal, a YAML with the other park), the app takes
                // it as its park, and a Start for the other park asks first (Use). Nothing moves here, unless the
                // dashboard asks for a settling PTP onto the same park (settle=ptp; SETTLE).
                if (!at.equals(park_token_)) {
                    getLogger().info("Run " + runs_ + " ended at the " + at + " park, not the app's " + park_token_
                                     + ": holding it. A Start for the other park asks on the SmartPad first.");
                    setPark(at);
                }
                if (!holdWhereRunEnded(at)) {
                    state_ = "parking";
                    ptpDeg(targetPark(at));
                }
                idle_since_ = System.currentTimeMillis();
                continue;
            }
            // Away from both parks: a fault, a safety stop, Stop pressed twice, a crash. The monkey may be in
            // reach, so nothing moves without someone at the SmartPad. The park is the next task's, read again
            // after the tap: if it changed while the dialog was open, ask again with the new one.
            state_ = "asking";
            String park = nextTaskPark();
            while (true) {
                int i = applicationUi.displayModalDialog(ApplicationDialogType.QUESTION,
                    "Run " + runs_ + " ended with the arm away from park.\n\n"
                    + MOVE_TO_PARK + " goes to mechanical zero, then the " + parkName(park) + " park, in position "
                    + "control. Clear the space around the arm first.",
                    MOVE_TO_PARK, END_APP);
                if (i != 0) {
                    state_ = "ending";
                    getLogger().info("Ended after run " + runs_ + " (arm away from park).");
                    return;
                }
                String now = nextTaskPark();
                if (now.equals(park)) {
                    break;
                }
                getLogger().info("The dashboard's task changed to the " + now + " park while the dialog was open: asking again.");
                park = now;
            }
            if (!park.equals(park_token_)) {
                setPark(park);
            }
            state_ = "parking";
            moveToStartupPose(park_token_);
        }
    }

    @Override
    public void dispose() {
        reporting_ = false;
        listening_ = false;
        closeListenSocket();
        if (ttl_ != null) {
            ttl_.close();           // every output low
        }
        if (fri_session_ != null) {
            getLogger().info("Disposing FRI session.");
        }
        closeFri();
        super.dispose();
    }
}