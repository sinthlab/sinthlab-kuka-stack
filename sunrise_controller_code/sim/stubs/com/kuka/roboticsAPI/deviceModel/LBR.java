package com.kuka.roboticsAPI.deviceModel;
import com.kuka.sim.Sim;
public class LBR extends Device {
    public JointPosition getCurrentJointPosition() { return new JointPosition(Sim.jointsRad.clone()); }
    /** Sim.commandedRad, or the measured joints if it is null (no sag); throws if Sim.commandedFails. */
    public JointPosition getCommandedJointPosition() {
        if (Sim.commandedFails) throw new IllegalStateException("harness: no commanded position");
        return new JointPosition((Sim.commandedRad != null ? Sim.commandedRad : Sim.jointsRad).clone());
    }
    public SafetyState getSafetyState() { return new SafetyState(); }
    public Object getController() { return null; }
    public com.kuka.roboticsAPI.geometricModel.Frame getFlange() { return new com.kuka.roboticsAPI.geometricModel.Frame(); }
    public void move(Object m) {
        com.kuka.roboticsAPI.motionModel.BasicMotions.Motion x = (com.kuka.roboticsAPI.motionModel.BasicMotions.Motion) m;
        if (Sim.moving != null) Sim.moving.run();           // the harness looks in while the move runs
        Sim.jointsRad = x.target.q.clone();
        Sim.commandedRad = null;                              // a position-controlled move ends on its target
        Sim.event("ptp " + java.util.Arrays.toString(Sim.deg(x.target.q)));
    }
    /** Only what the app calls: the operating mode, as Sim.mode. */
    public static class SafetyState { public Object getOperationMode() { return Sim.mode; } }
}
