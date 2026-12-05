package com.kuka.connectivity.fastRobotInterface;
import com.kuka.sim.Sim;
public class FRISession {
    public FRISession(FRIConfiguration c) { Sim.event("fri open"); }
    public void addFRISessionListener(IFRISessionListener l) {}
    public void await(long t, java.util.concurrent.TimeUnit u) throws java.util.concurrent.TimeoutException {
        Sim.event("await");
        try { Sim.await.run(); } catch (java.util.concurrent.TimeoutException e) { throw e; } catch (RuntimeException e) { throw e; } catch (Exception e) { throw new RuntimeException(e); }
    }
    public void close() { Sim.event("fri close"); }
}
