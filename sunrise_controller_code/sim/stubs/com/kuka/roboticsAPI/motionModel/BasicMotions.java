package com.kuka.roboticsAPI.motionModel;
public class BasicMotions {
    public static Motion ptp(Object j) { Motion m = new Motion(); m.target = (com.kuka.roboticsAPI.deviceModel.JointPosition) j; return m; }
    public static Motion positionHold(Object m, long t, java.util.concurrent.TimeUnit u) { Motion x = new Motion(); x.hold = true; return x; }
    public static class Motion { public com.kuka.roboticsAPI.deviceModel.JointPosition target; public boolean hold;
        public Motion setJointVelocityRel(double v) { return this; } public Motion addMotionOverlay(Object o) { return this; } }
}
