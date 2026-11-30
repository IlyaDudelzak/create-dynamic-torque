package com.dynamictorque.physics;

/**
 * Physical unit helpers matching Create: Aeronautics conventions:
 * - Force: pN (Pixelnewton)
 * - Mass: kpg (Kilopixelgram)
 * - Torque: pN*m (Pixelnewton-meter)
 * - Moment of Inertia: kpg*m^2
 * - Angular Velocity: RPM (Create standard) <-> rad/s (SI physics)
 */
public final class RotationalUnits {
    public static final double RPM_TO_RAD_PER_SEC = (2.0 * Math.PI) / 60.0;
    public static final double RAD_PER_SEC_TO_RPM = 60.0 / (2.0 * Math.PI);
    public static final double TICK_DT_SECONDS = 1.0 / 20.0;

    private RotationalUnits() {
    }

    public static double rpmToRadPerSec(double rpm) {
        return rpm * RPM_TO_RAD_PER_SEC;
    }

    public static double radPerSecToRpm(double radPerSec) {
        return radPerSec * RAD_PER_SEC_TO_RPM;
    }

    /** Rotational kinetic energy E_k = 0.5 * I * omega^2 (in pJ). */
    public static double kineticEnergy(double inertiaKpgM2, double rpm) {
        double omega = rpmToRadPerSec(rpm);
        return 0.5 * inertiaKpgM2 * omega * omega;
    }

    /** Angular momentum L = I * omega (in pN*m*s). */
    public static double angularMomentum(double inertiaKpgM2, double rpm) {
        return inertiaKpgM2 * rpmToRadPerSec(rpm);
    }

    /** Mechanical power P = tau * omega (in pW). */
    public static double mechanicalPower(double torquePNm, double rpm) {
        return torquePNm * rpmToRadPerSec(rpm);
    }
}
