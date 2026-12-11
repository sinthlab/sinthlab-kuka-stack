package com.kuka.roboticsAPI.deviceModel;
import com.kuka.sim.Sim;
public class LBR {
    public JointPosition getCurrentJointPosition() { return new JointPosition(Sim.jointsRad.clone()); }
    public Object getController() { return null; }
    public com.kuka.roboticsAPI.geometricModel.Frame getFlange() { return new com.kuka.roboticsAPI.geometricModel.Frame(); }
    public void move(Object m) {
        com.kuka.roboticsAPI.motionModel.BasicMotions.Motion x = (com.kuka.roboticsAPI.motionModel.BasicMotions.Motion) m;
        Sim.jointsRad = x.target.q.clone();
        Sim.event("ptp " + java.util.Arrays.toString(Sim.deg(x.target.q)));
    }
}
