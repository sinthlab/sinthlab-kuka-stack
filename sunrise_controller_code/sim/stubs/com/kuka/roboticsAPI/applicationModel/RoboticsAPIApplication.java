package com.kuka.roboticsAPI.applicationModel;
import com.kuka.sim.Sim;
public abstract class RoboticsAPIApplication {
    private com.kuka.task.ITaskLogger l = new com.kuka.task.ITaskLogger();
    public com.kuka.task.ITaskLogger getLogger() { return l; }
    public AppData getApplicationData() { return new AppData(); }
    public void initialize() {}
    public abstract void run();
    public void dispose() {}
    public IApplicationControl getApplicationControl() {
        return new IApplicationControl() {
            public void registerMoveAsyncErrorHandler(com.kuka.roboticsAPI.motionModel.IErrorHandler h) { Sim.errorHandler = h; }
        };
    }
    public com.kuka.roboticsAPI.controllerModel.recovery.IRecovery getRecovery() {
        return new com.kuka.roboticsAPI.controllerModel.recovery.IRecovery() {
            public boolean isRecoveryRequired() {
                if (Sim.recoveryFails) throw new IllegalStateException("harness: no recovery state");
                return Sim.offPath;
            }
        };
    }
    public static class AppData { public com.kuka.roboticsAPI.geometricModel.Tool createFromTemplate(String n) { return new com.kuka.roboticsAPI.geometricModel.Tool(); } }
}
