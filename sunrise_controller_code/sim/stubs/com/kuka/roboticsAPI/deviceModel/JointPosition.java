package com.kuka.roboticsAPI.deviceModel; public class JointPosition { public double[] q; public JointPosition(double... q){this.q=q;} public double get(int i){return q[i];} }
