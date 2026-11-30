package com.dynamictorque.physics;

import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class DynamicTorquePhysicsTest {

    @Test
    void generatorCurveMatchesExactUserSpecification() {
        GeneratorTorqueCurve curve = GeneratorTorqueCurve.defaults();

        // Steam Engine: 16384 SU @ 64 RPM => tau_0 = 256 pN*m
        double tau0 = 256.0;
        double w0 = 64.0;

        // At normal speed (64 RPM): exact vanilla torque 256 pN*m
        assertEquals(256.0, curve.computeTorque(tau0, w0, 64.0), 1e-6);

        // At 2x normal speed (128 RPM): 0 torque (idle speed)
        assertEquals(0.0, curve.computeTorque(tau0, w0, 128.0), 1e-6);

        // Above 2x normal speed (192 RPM): brakes with -256 pN*m
        assertEquals(-256.0, curve.computeTorque(tau0, w0, 192.0), 1e-6);

        // At 0.5x normal speed (32 RPM): 1.8x torque
        assertEquals(256.0 * 1.8, curve.computeTorque(tau0, w0, 32.0), 1e-6);

        // At 0.25x normal speed (16 RPM): max torque = 1.8^2 * 256 = 829.44 pN*m
        double expectedMax = 256.0 * 1.8 * 1.8;
        assertEquals(expectedMax, curve.computeTorque(tau0, w0, 16.0), 1e-6);

        // Cold start (0 RPM) and reverse (-32 RPM): clamped at max torque, no NaN/Inf
        assertEquals(expectedMax, curve.computeTorque(tau0, w0, 0.0), 1e-6);
        assertEquals(expectedMax, curve.computeTorque(tau0, w0, -32.0), 1e-6);

        // Power at 0.5x speed should be <= power at nominal speed (no free energy exploit for k=1.8)
        double powerNominal = RotationalUnits.mechanicalPower(curve.computeTorque(tau0, w0, 64.0), 64.0);
        double powerHalf = RotationalUnits.mechanicalPower(curve.computeTorque(tau0, w0, 32.0), 32.0);
        assertTrue(powerHalf < powerNominal, "Peak power must occur at nominal speed for k=1.8");
    }

    @Test
    void waterWheelUnloadedSettlesAtDoubleVanillaSpeedNot256Rpm() {
        GeneratorTorqueCurve curve = GeneratorTorqueCurve.defaults();
        RotationalSolver.SolverConfig cfg = new RotationalSolver.SolverConfig(4, 0.5, 0.05, 256.0, 0.0, 1.0);

        // Water wheel: 256 SU @ 8 RPM => tau_0 = 32 pN*m, inertia = 25 kpg*m^2
        RotationalSolver.NetworkState net = new RotationalSolver.NetworkState(1L, 0.0, 25.0);
        net.generators.add(new RotationalSolver.GeneratorSpec(8.0, 32.0, 1.0, 1, false, 0.0));

        for (int tick = 0; tick < 200; tick++) {
            RotationalSolver.stepCoupled(List.of(net), List.of(), curve, cfg, RotationalUnits.TICK_DT_SECONDS);
        }

        // Should settle smoothly right at 16 RPM (2 * 8 RPM), NOT 256 RPM!
        assertEquals(16.0, net.baseRpm, 0.25);
        assertFalse(net.stalled);
    }

    @Test
    void steamEngineUnderNominalLoadSettlesAt64Rpm() {
        GeneratorTorqueCurve curve = GeneratorTorqueCurve.defaults();
        RotationalSolver.SolverConfig cfg = new RotationalSolver.SolverConfig(4, 0.5, 0.05, 256.0, 0.0, 1.0);

        // Steam Engine (256 pN*m @ 64 RPM) + 32 active Mechanical Presses (32 * 8 = 256 pN*m)
        RotationalSolver.NetworkState net = new RotationalSolver.NetworkState(1L, 0.0, 60.0);
        net.generators.add(new RotationalSolver.GeneratorSpec(64.0, 256.0, 1.0, 1, false, 0.0));
        for (int i = 0; i < 32; i++) {
            net.consumers.add(new RotationalSolver.ConsumerSpec(8.0, 1.0, 1.0));
        }

        for (int tick = 0; tick < 300; tick++) {
            RotationalSolver.stepCoupled(List.of(net), List.of(), curve, cfg, RotationalUnits.TICK_DT_SECONDS);
        }

        assertEquals(64.0, net.baseRpm, 0.25);
    }

    @Test
    void stiffLightShaftWithSteamEngineRemainsNumericallyStable() {
        GeneratorTorqueCurve curve = GeneratorTorqueCurve.defaults();
        RotationalSolver.SolverConfig cfg = RotationalSolver.SolverConfig.defaults();

        // Worst-case stiff ODE: huge engine torque (256 pN*m) on tiny inertia (0.5 kpg*m^2)
        RotationalSolver.NetworkState net = new RotationalSolver.NetworkState(1L, 0.0, 0.5);
        net.generators.add(new RotationalSolver.GeneratorSpec(64.0, 256.0, 1.0, 1, false, 0.0));

        for (int tick = 0; tick < 200; tick++) {
            RotationalSolver.stepCoupled(List.of(net), List.of(), curve, cfg, RotationalUnits.TICK_DT_SECONDS);
            assertTrue(Double.isFinite(net.baseRpm), "Speed must remain finite");
            assertTrue(net.baseRpm >= -1.0 && net.baseRpm <= 140.0,
                    "Semi-implicit solver must not oscillate wildly, got: " + net.baseRpm);
        }
        assertEquals(128.0, net.baseRpm, 1.5);
    }

    @Test
    void overloadedConsumersStallCleanlyWithoutReversing() {
        GeneratorTorqueCurve curve = GeneratorTorqueCurve.defaults();
        RotationalSolver.SolverConfig cfg = RotationalSolver.SolverConfig.defaults();

        // Water wheel max torque = 32 * 3.24 = 103.68 pN*m; load = 200 pN*m -> must stall at 0!
        RotationalSolver.NetworkState net = new RotationalSolver.NetworkState(1L, 0.0, 25.0);
        net.generators.add(new RotationalSolver.GeneratorSpec(8.0, 32.0, 1.0, 1, false, 0.0));
        net.consumers.add(new RotationalSolver.ConsumerSpec(200.0, 1.0, 1.0));

        for (int tick = 0; tick < 50; tick++) {
            RotationalSolver.stepCoupled(List.of(net), List.of(), curve, cfg, RotationalUnits.TICK_DT_SECONDS);
        }
        assertEquals(0.0, net.baseRpm, 1e-6);
        assertTrue(net.stalled);
    }

    @Test
    void fluidClutchSmoothlySynchronizesTwoNetworksWithoutOvershoot() {
        GeneratorTorqueCurve curve = GeneratorTorqueCurve.defaults();
        RotationalSolver.SolverConfig cfg = new RotationalSolver.SolverConfig(4, 0.5, 0.05, 256.0, 0.0, 1.0);

        // Network A: spinning flywheel at 100 RPM (I = 100), no generator
        RotationalSolver.NetworkState netA = new RotationalSolver.NetworkState(1L, 100.0, 100.0);
        // Network B: stopped flywheel at 0 RPM (I = 100), no generator
        RotationalSolver.NetworkState netB = new RotationalSolver.NetworkState(2L, 0.0, 100.0);

        // Analog clutch at ~50% engagement (signal 7/15)
        RotationalSolver.ClutchLink clutch = new RotationalSolver.ClutchLink(
                netA, 1.0, netB, 1.0, 7.0 / 15.0, 512.0, 200.0
        );

        for (int tick = 0; tick < 350; tick++) {
            RotationalSolver.stepCoupled(List.of(netA, netB), List.of(clutch), curve, cfg, RotationalUnits.TICK_DT_SECONDS);
            assertTrue(netA.baseRpm >= netB.baseRpm - 1e-3, "Side B must never overshoot Side A");
            // Conservation of total angular momentum at every single tick
            assertEquals(100.0, netA.baseRpm + netB.baseRpm, 1e-4);
        }

        // By conservation of angular momentum: both should meet smoothly at 50 RPM!
        assertEquals(50.0, netA.baseRpm, 0.25);
        assertEquals(50.0, netB.baseRpm, 0.25);
    }

    @Test
    void asymmetricCvtLimitsOverdriveButAllowsFullUnderdrive() {
        // 1 RPM -> 256 RPM requested: MUST be capped at maxOverdrive (4.0x => 4 RPM)
        double rUp = RotationalSolver.computeAsymmetricCvtRatio(1.0, 256.0, 1.0 / 256.0, 4.0);
        assertEquals(4.0, rUp, 1e-6);

        // 256 RPM -> 1 RPM requested: MUST be allowed (1/256x => 1 RPM)
        double rDown = RotationalSolver.computeAsymmetricCvtRatio(256.0, 1.0, 1.0 / 256.0, 4.0);
        assertEquals(1.0 / 256.0, rDown, 1e-6);

        // 64 RPM -> -32 RPM requested: reverses cleanly with ratio -0.5
        double rRev = RotationalSolver.computeAsymmetricCvtRatio(64.0, -32.0, 1.0 / 256.0, 4.0);
        assertEquals(-0.5, rRev, 1e-6);

        // Cold start 0 RPM -> 64 RPM: no NaN/Inf, starts at maxOverdrive
        double rZero = RotationalSolver.computeAsymmetricCvtRatio(0.0, 64.0, 1.0 / 256.0, 4.0);
        assertEquals(4.0, rZero, 1e-6);
    }

    @Test
    void connectionRulesAllowStoppedNetworkAndBreakRunningConflicts() {
        // Connecting stopped network (0 RPM) to fast running line (128 RPM) -> ALWAYS ALLOWED
        assertEquals(
                TorqueShearAnalyzer.ConnectionVerdict.ALLOW_MERGE,
                TorqueShearAnalyzer.evaluateConnection(128.0, 0.0, 0.05, 32.0, false)
        );

        // Connecting locked gear cycle even if stopped -> BREAKS
        assertEquals(
                TorqueShearAnalyzer.ConnectionVerdict.BREAK_KINEMATIC_LOCK,
                TorqueShearAnalyzer.evaluateConnection(64.0, 0.0, 0.05, 32.0, true)
        );

        // Two running networks in opposite directions -> BREAKS
        assertEquals(
                TorqueShearAnalyzer.ConnectionVerdict.BREAK_SPEED_MISMATCH,
                TorqueShearAnalyzer.evaluateConnection(32.0, -32.0, 0.05, 32.0, false)
        );

        // Two running networks same direction with small diff (10 RPM <= 32 RPM) -> ALLOWED
        assertEquals(
                TorqueShearAnalyzer.ConnectionVerdict.ALLOW_MERGE,
                TorqueShearAnalyzer.evaluateConnection(64.0, 54.0, 0.05, 32.0, false)
        );

        // Two running networks same direction with large diff (128 RPM vs 32 RPM) -> ALLOWED (equalizes conserving energy!)
        assertEquals(
                TorqueShearAnalyzer.ConnectionVerdict.ALLOW_MERGE,
                TorqueShearAnalyzer.evaluateConnection(128.0, 32.0, 0.05, 32.0, false)
        );
    }

    @Test
    void treeEdgeTorqueDetectsExtremeReductionGearboxOverload() {
        // Node 0: generator, Node 1: 1:1 shaft, Node 2: 1:64 reduced output shaft driving heavy load
        // Load at node 2 is 200 pN*m at reference shaft => at 1/64 speed shaft, actual local torque is 200 * 64 = 12800 pN*m!
        List<TorqueShearAnalyzer.TreeEdge> edges = List.of(
                new TorqueShearAnalyzer.TreeEdge(0, 1, 1.0),
                new TorqueShearAnalyzer.TreeEdge(1, 2, 1.0 / 64.0)
        );
        double[] demands = new double[]{-200.0, 0.0, 200.0};
        List<TorqueShearAnalyzer.EdgeTorqueResult> results =
                TorqueShearAnalyzer.computeTreeEdgeTorques(3, edges, demands, 8192.0);

        TorqueShearAnalyzer.EdgeTorqueResult reducedEdge = results.stream()
                .filter(r -> r.childIndex() == 2)
                .findFirst().orElseThrow();
        assertEquals(12800.0, reducedEdge.transmittedTorquePNm(), 1e-3);
        assertTrue(reducedEdge.loadRatio() > 1.0, "Extreme 1:64 gearbox should exceed unified 8192 pN*m shaft limit");

        // Normal steam engine at 1:1 shaft (256 pN*m) is completely safe (loadRatio ~ 0.03)
        TorqueShearAnalyzer.EdgeTorqueResult mainEdge = results.stream()
                .filter(r -> r.childIndex() == 1)
                .findFirst().orElseThrow();
        assertEquals(200.0, mainEdge.transmittedTorquePNm(), 1e-3);
        assertTrue(mainEdge.loadRatio() < 0.05, "Normal base shaft must never break");
    }

    @Test
    void fluidClutchModeMapsAnalogSignalsCorrectly() {
        assertEquals(0, RotationalSolver.mapAnalogClutchSignal(0, false));
        assertEquals(7, RotationalSolver.mapAnalogClutchSignal(7, false));
        assertEquals(15, RotationalSolver.mapAnalogClutchSignal(15, false));

        assertEquals(15, RotationalSolver.mapAnalogClutchSignal(0, true));
        assertEquals(8, RotationalSolver.mapAnalogClutchSignal(7, true));
        assertEquals(0, RotationalSolver.mapAnalogClutchSignal(15, true));
    }

    @Test
    void gearedUpPressReflects4xTorqueOntoWaterWheelAndRunsAt32Rpm() {
        GeneratorTorqueCurve curve = GeneratorTorqueCurve.defaults();
        RotationalSolver.SolverConfig cfg = new RotationalSolver.SolverConfig(4, 0.5, 0.05, 256.0, 0.0, 1.0);

        // Water wheel (8 RPM nominal, 32 pN*m nominal) at r = 1.0
        // Mechanical Press (8 pN*m active) geared up 4x (r = 4.0) => reflected load on water wheel = 4 * 8 = 32 pN*m!
        RotationalSolver.NetworkState net = new RotationalSolver.NetworkState(1L, 0.0, 25.0 + 6.0 * 16.0);
        net.generators.add(new RotationalSolver.GeneratorSpec(8.0, 32.0, 1.0, 1, false, 0.0));
        net.consumers.add(new RotationalSolver.ConsumerSpec(8.0, 1.0, 4.0));

        for (int tick = 0; tick < 400; tick++) {
            RotationalSolver.stepCoupled(List.of(net), List.of(), curve, cfg, RotationalUnits.TICK_DT_SECONDS);
        }

        // Water wheel settles right at 8 RPM; Press runs right at 32 RPM (4 * 8)!
        assertEquals(8.0, net.baseRpm, 0.25);
        assertEquals(32.0, net.baseRpm * 4.0, 1.0);
        assertEquals(32.0, net.totalConsumerTorqueRefPNm, 1e-6);
    }

    @Test
    void opposingGeneratorAndExternalTorqueAlwaysBrakeNeverAccelerate() {
        GeneratorTorqueCurve curve = GeneratorTorqueCurve.defaults();
        RotationalSolver.SolverConfig cfg = new RotationalSolver.SolverConfig(4, 0.5, 0.05, 256.0, 0.0, 1.0);

        // Spinning network at +32 RPM with an opposing generator pushing in -1 direction
        RotationalSolver.NetworkState netGen = new RotationalSolver.NetworkState(1L, 32.0, 50.0);
        netGen.generators.add(new RotationalSolver.GeneratorSpec(8.0, 32.0, 1.0, -1, false, 0.0));
        RotationalSolver.stepCoupled(List.of(netGen), List.of(), curve, cfg, RotationalUnits.TICK_DT_SECONDS);
        assertTrue(netGen.baseRpm < 32.0, "Opposing generator must decelerate +32 RPM, got: " + netGen.baseRpm);

        // Spinning network at -32 RPM with an opposing generator pushing in +1 direction
        RotationalSolver.NetworkState netGenNeg = new RotationalSolver.NetworkState(2L, -32.0, 50.0);
        netGenNeg.generators.add(new RotationalSolver.GeneratorSpec(8.0, 32.0, 1.0, +1, false, 0.0));
        RotationalSolver.stepCoupled(List.of(netGenNeg), List.of(), curve, cfg, RotationalUnits.TICK_DT_SECONDS);
        assertTrue(netGenNeg.baseRpm > -32.0, "Opposing generator must decelerate -32 RPM, got: " + netGenNeg.baseRpm);

        // Spinning network at +32 RPM with opposing external physical torque (-50 pN*m)
        RotationalSolver.NetworkState netExt = new RotationalSolver.NetworkState(3L, 32.0, 50.0);
        netExt.externalLoads.add(new RotationalSolver.ExternalLoadSpec(-50.0, 10.0, 5.0, 1.0));
        RotationalSolver.stepCoupled(List.of(netExt), List.of(), curve, cfg, RotationalUnits.TICK_DT_SECONDS);
        assertTrue(netExt.baseRpm < 32.0, "Opposing external torque must decelerate +32 RPM, got: " + netExt.baseRpm);
    }

    @Test
    void networkIntegratesAngularPositionContinuously() {
        GeneratorTorqueCurve curve = GeneratorTorqueCurve.defaults();
        RotationalSolver.SolverConfig cfg = new RotationalSolver.SolverConfig(4, 0.5, 0.05, 256.0, 0.0, 1.0);

        // Frictionless flywheel spinning at constant 60 RPM => 360 deg/s => 18 deg/tick => 360 deg in 20 ticks!
        RotationalSolver.NetworkState net = new RotationalSolver.NetworkState(1L, 60.0, 200.0);
        for (int tick = 0; tick < 20; tick++) {
            RotationalSolver.stepCoupled(List.of(net), List.of(), curve, cfg, RotationalUnits.TICK_DT_SECONDS);
        }
        assertEquals(360.0, net.baseAngleDeg, 0.5);
        assertEquals(18.0, net.baseAngleDeltaDegThisTick, 0.05);
    }

    @Test
    void swivelBearingAppliesEqualAndOppositeImpulsesConservingMomentumWithZeroCoastingDrain() {
        GeneratorTorqueCurve curve = GeneratorTorqueCurve.defaults();
        RotationalSolver.SolverConfig cfg = new RotationalSolver.SolverConfig(4, 0.5, 0.05, 256.0, 0.0, 1.0);

        // Closed frictionless two-body system:
        // Body 1 (Flywheel network): I1 = 200, omega1 = 60 RPM (2*pi rad/s)
        // Body 2 (Sable contraption): I2 = 50, omega2 = 0 RPM
        // Expected momentum-conserved final speed: (200 * 60 + 50 * 0) / (200 + 50) = 48.0 RPM!
        double i1 = 200.0;
        double i2 = 50.0;
        RotationalSolver.NetworkState net = new RotationalSolver.NetworkState(1L, 60.0, i1);
        double bodyOmegaRad = 0.0;
        double bodyAngleRad = 0.0;
        double initialMomentum = i1 * RotationalUnits.rpmToRadPerSec(net.baseRpm) + i2 * bodyOmegaRad;

        for (int tick = 0; tick < 80; tick++) {
            double netAngleRad = Math.toRadians(net.baseAngleDeg);
            double angleErrRad = bodyAngleRad - netAngleRad;
            RotationalSolver.AngularCouplingSpec ac = new RotationalSolver.AngularCouplingSpec(
                    angleErrRad, bodyOmegaRad, i2, 7.0, 1.0, 4000.0, 1.0
            );
            net.angularCouplings.clear();
            net.angularCouplings.add(ac);

            RotationalSolver.stepCoupled(List.of(net), List.of(), curve, cfg, RotationalUnits.TICK_DT_SECONDS);

            // Apply EXACT equal-and-opposite impulse (-ac.appliedImpulseToNetPNmS) to Body 2!
            bodyOmegaRad -= ac.appliedImpulseToNetPNmS / i2;
            bodyAngleRad += bodyOmegaRad * RotationalUnits.TICK_DT_SECONDS;
        }

        double finalMomentum = i1 * RotationalUnits.rpmToRadPerSec(net.baseRpm) + i2 * bodyOmegaRad;
        double bodyRpm = RotationalUnits.radPerSecToRpm(bodyOmegaRad);

        // 1. Exact conservation of angular momentum (Newton's 3rd Law)!
        assertEquals(initialMomentum, finalMomentum, 1.0e-3,
                "Total angular momentum (I1*w1 + I2*w2) must be conserved!");
        // 2. Both settle together at 48.0 RPM with ZERO energy drain while coasting!
        assertEquals(48.0, net.baseRpm, 0.25, "Flywheel must settle at 48.0 RPM");
        assertEquals(48.0, bodyRpm, 0.25, "Contraption must accelerate to 48.0 RPM");

        // 3. Continue coasting for another 40 ticks -> MUST stay at 48.0 RPM (zero energy stolen by bearing!)
        for (int tick = 0; tick < 40; tick++) {
            double angleErrRad = bodyAngleRad - Math.toRadians(net.baseAngleDeg);
            RotationalSolver.AngularCouplingSpec ac = new RotationalSolver.AngularCouplingSpec(
                    angleErrRad, bodyOmegaRad, i2, 7.0, 1.0, 4000.0, 1.0
            );
            net.angularCouplings.clear();
            net.angularCouplings.add(ac);
            RotationalSolver.stepCoupled(List.of(net), List.of(), curve, cfg, RotationalUnits.TICK_DT_SECONDS);
            bodyOmegaRad -= ac.appliedImpulseToNetPNmS / i2;
            bodyAngleRad += bodyOmegaRad * RotationalUnits.TICK_DT_SECONDS;
        }
        assertEquals(48.0, net.baseRpm, 0.25, "Coasting speed must not drain energy!");
        assertEquals(48.0, RotationalUnits.radPerSecToRpm(bodyOmegaRad), 0.25);
    }

    @Test
    void sameDirectionNetworksAlwaysMergeConservingTotalEnergyWhileOppositeBreak() {
        // Same direction with huge speed difference (85 RPM small branch + 40 RPM big network): MUST ALLOW MERGE!
        assertEquals(TorqueShearAnalyzer.ConnectionVerdict.ALLOW_MERGE,
                TorqueShearAnalyzer.evaluateConnection(85.0, 40.0, 0.05, 32.0, false));
        assertEquals(TorqueShearAnalyzer.ConnectionVerdict.ALLOW_MERGE,
                TorqueShearAnalyzer.evaluateConnection(-120.0, -10.0, 0.05, 32.0, false));

        // Exact rotational kinetic energy conservation: 0.5*(I1+I2)*w^2 == 0.5*I1*w1^2 + 0.5*I2*w2^2
        double i1 = 1.0, w1 = 85.0;
        double i2 = 100.0, w2 = 40.0;
        double merged = RotationalSolver.computeEnergyConservingMergedRpm(i1, w1, i2, w2);
        double eBefore = 0.5 * i1 * w1 * w1 + 0.5 * i2 * w2 * w2;
        double eAfter = 0.5 * (i1 + i2) * merged * merged;
        assertEquals(eBefore, eAfter, 1.0e-6, "Merged speed must conserve total kinetic energy!");
        assertTrue(merged > 40.0 && merged < 42.0, "Expected ~40.69 RPM, got: " + merged);

        // Opposite directions while both running: still breaks!
        assertEquals(TorqueShearAnalyzer.ConnectionVerdict.BREAK_SPEED_MISMATCH,
                TorqueShearAnalyzer.evaluateConnection(40.0, -40.0, 0.05, 32.0, false));
    }

    @Test
    void analogClutchAt14Of15HoldsLevel4SteamEngineWithMinimalSlip() {
        GeneratorTorqueCurve curve = GeneratorTorqueCurve.defaults();
        RotationalSolver.SolverConfig cfg = new RotationalSolver.SolverConfig(4, 0.5, 0.05, 256.0, 0.0, 1.0);

        // Level-4 Steam Engine (64 RPM, 256 pN*m nominal) driving a 256 pN*m consumer load through 14/15 clutch
        RotationalSolver.NetworkState engine = new RotationalSolver.NetworkState(1L, 64.0, 80.0);
        engine.generators.add(new RotationalSolver.GeneratorSpec(64.0, 256.0, 1.0, 1, false, 0.0));

        RotationalSolver.NetworkState load = new RotationalSolver.NetworkState(2L, 0.0, 60.0);
        load.consumers.add(new RotationalSolver.ConsumerSpec(256.0, 1.0, 1.0));

        RotationalSolver.ClutchLink clutch = new RotationalSolver.ClutchLink(
                engine, 1.0, load, 1.0, 14.0 / 15.0, 8192.0, 6000.0
        );

        for (int tick = 0; tick < 200; tick++) {
            RotationalSolver.stepCoupled(List.of(engine, load), List.of(clutch), curve, cfg, RotationalUnits.TICK_DT_SECONDS);
        }

        double slipRpm = Math.abs(engine.baseRpm - load.baseRpm);
        assertTrue(load.baseRpm > 60.0, "Load driven by L4 Steam Engine through 14/15 clutch should reach ~64 RPM, got: " + load.baseRpm);
        assertTrue(slipRpm < 1.5, "Slip at 14/15 on L4 Steam Engine must be < 1.5 RPM (was >20 RPM), got: " + slipRpm);
    }

    @Test
    void segmentedDrivetrainConservesGeneralizedMomentumAcrossReducersAndRunsPressAt32Rpm() {
        GeneratorTorqueCurve curve = GeneratorTorqueCurve.defaults();
        RotationalSolver.SolverConfig cfg = new RotationalSolver.SolverConfig(4, 0.5, 0.05, 256.0, 0.0, 1.0);

        // 1. Free coasting 1:2 gear reducer: Seg A (I=100, w=30 RPM) coupled via g=+2.0 to Seg B (I=25, w=0 RPM)
        // Generalized momentum L = I_A*w_A + g*I_B*w_B = 100*30 + 2*25*0 = 3000.
        // Expected final equilibrium: w_A = 3000 / (100 + 4*25) = 15.0 RPM, w_B = 30.0 RPM!
        SegmentedDrivetrainSolver.SegmentState segA = new SegmentedDrivetrainSolver.SegmentState(1L, 30.0, 0.0, 100.0);
        SegmentedDrivetrainSolver.SegmentState segB = new SegmentedDrivetrainSolver.SegmentState(2L, 0.0, 0.0, 25.0);
        SegmentedDrivetrainSolver.ReducerLink link = new SegmentedDrivetrainSolver.ReducerLink(
                segA, segB, 2.0, 22.0, 1.0, 8192.0, 1
        );

        for (int tick = 0; tick < 80; tick++) {
            SegmentedDrivetrainSolver.stepCoupledSegments(List.of(segA, segB), List.of(link), List.of(), curve, cfg, RotationalUnits.TICK_DT_SECONDS);
        }
        double genMomentum = 100.0 * segA.state.baseRpm + 2.0 * 25.0 * segB.state.baseRpm;
        assertEquals(3000.0, genMomentum, 0.5, "Generalized momentum across reducer must be conserved!");
        assertEquals(15.0, segA.state.baseRpm, 0.25);
        assertEquals(30.0, segB.state.baseRpm, 0.5);

        // 2. Water wheel (8 RPM, 32 pN*m) -> 2x -> 4x segmented chain driving Mechanical Press (8 pN*m)
        SegmentedDrivetrainSolver.SegmentState s0 = new SegmentedDrivetrainSolver.SegmentState(10L, 0.0, 0.0, 25.0);
        s0.state.generators.add(new RotationalSolver.GeneratorSpec(8.0, 32.0, 1.0, 1, false, 0.0));
        SegmentedDrivetrainSolver.SegmentState s1 = new SegmentedDrivetrainSolver.SegmentState(11L, 0.0, 0.0, 3.0);
        SegmentedDrivetrainSolver.SegmentState s2 = new SegmentedDrivetrainSolver.SegmentState(12L, 0.0, 0.0, 6.0);
        s2.state.consumers.add(new RotationalSolver.ConsumerSpec(8.0, 1.0, 1.0));

        SegmentedDrivetrainSolver.ReducerLink r01 = new SegmentedDrivetrainSolver.ReducerLink(s0, s1, -2.0, 22.0, 1.0, 8192.0, 1);
        SegmentedDrivetrainSolver.ReducerLink r12 = new SegmentedDrivetrainSolver.ReducerLink(s1, s2, -2.0, 22.0, 1.0, 8192.0, 2);

        for (int tick = 0; tick < 400; tick++) {
            SegmentedDrivetrainSolver.stepCoupledSegments(List.of(s0, s1, s2), List.of(r01, r12), List.of(), curve, cfg, RotationalUnits.TICK_DT_SECONDS);
        }
        assertEquals(8.0, s0.state.baseRpm, 0.35, "Water wheel segment should settle at ~8 RPM");
        assertEquals(-16.0, s1.state.baseRpm, 0.7, "Middle 2x segment should settle at ~-16 RPM");
        assertEquals(32.0, s2.state.baseRpm, 1.2, "Press 4x segment should settle at ~32 RPM");
    }
}
