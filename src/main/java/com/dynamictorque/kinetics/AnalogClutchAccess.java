package com.dynamictorque.kinetics;

import com.dynamictorque.physics.RotationalSolver;
import net.minecraft.server.level.ServerLevel;

import java.util.Set;

/**
 * Duck interface injected into Create's vanilla ClutchBlockEntity via Mixin,
 * turning create:clutch into an analog torque-limiting slipping clutch on signals 1..14:
 * - signal 0:     rigidly locked (vanilla Create default: POWERED = false)
 * - signal 1..14: analog slipping coupling with engagement = (15 - signal) / 15
 * - signal 15:    completely disengaged (0 torque transferred)
 */
public interface AnalogClutchAccess {
    int cdt$getRawSignal();

    void cdt$setRawSignal(int signal);

    boolean cdt$isRigidlyLocked();

    boolean cdt$isSlippingCoupling();

    double cdt$getEngagementFraction();

    RotationalSolver.ClutchLink cdt$buildSolverLink(ServerLevel level, Set<DynamicKineticNetwork> coupledOut);

    void cdt$recordSolverDiagnostics(RotationalSolver.ClutchLink link);
}
