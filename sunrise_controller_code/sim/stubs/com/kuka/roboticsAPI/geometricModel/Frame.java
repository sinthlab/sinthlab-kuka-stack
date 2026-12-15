package com.kuka.roboticsAPI.geometricModel;
import com.kuka.roboticsAPI.motionModel.ErrorHandlingAction;
import com.kuka.roboticsAPI.motionModel.IMotionContainer;
import com.kuka.sim.Sim;
public class Frame {
    /**
     * The overlay hold: Sim.hold runs on a thread of its own until it returns (the hold ended, e.g. cancelled) or throws
     * (an FRI error). As in Sunrise (IErrorHandler's Javadoc), an error goes to the registered handler, and no handler, a
     * null answer, an exception or EndApplication ends the app (Sim.appEnded).
     */
    public IMotionContainer moveAsync(Object m) {
        Sim.event("hold");
        if (Sim.moveAsyncFails != null) throw Sim.moveAsyncFails;
        final Container c = new Container();
        Sim.cancelled = false;
        Thread t = new Thread(new Runnable() {
            public void run() {
                try {
                    Sim.hold.run();
                } catch (RuntimeException e) {
                    c.error = e.getMessage();
                    ErrorHandlingAction a = null;
                    try {
                        if (Sim.errorHandler != null) a = Sim.errorHandler.handleError(null, c, new java.util.ArrayList<IMotionContainer>());
                    } catch (RuntimeException x) { /* ends the app, below */ }
                    if (a != ErrorHandlingAction.Ignore) Sim.appEnded = true;
                }
                c.finished = true;
            }
        }, "sim-hold");
        t.setDaemon(true);
        t.start();
        return c;
    }
    private static class Container implements IMotionContainer {
        volatile boolean finished = false;
        volatile String error = null;
        public void cancel() { Sim.event("cancel"); Sim.cancelled = true; }
        public boolean isFinished() { return finished; }
        public String getErrorMessage() { return error; }
    }
}
