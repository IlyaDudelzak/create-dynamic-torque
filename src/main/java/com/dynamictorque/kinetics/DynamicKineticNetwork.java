package com.dynamictorque.kinetics;

import com.dynamictorque.compat.aeronautics.AeronauticsCompat;
import com.dynamictorque.config.DynamicTorqueConfig;
import com.dynamictorque.physics.GeneratorTorqueCurve;
import com.dynamictorque.physics.RotationalSolver;
import com.dynamictorque.physics.RotationalUnits;
import com.dynamictorque.physics.SegmentedDrivetrainSolver;
import com.dynamictorque.physics.TorqueShearAnalyzer;
import com.simibubi.create.content.kinetics.KineticNetwork;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import com.simibubi.create.content.kinetics.motor.CreativeMotorBlockEntity;
import com.simibubi.create.content.kinetics.speedController.SpeedControllerBlockEntity;
import net.minecraft.core.BlockPos;
import net.minecraft.core.particles.ParticleTypes;
import net.minecraft.server.level.ServerLevel;
import net.minecraft.sounds.SoundEvents;
import net.minecraft.sounds.SoundSource;
import net.minecraft.world.level.Level;

import java.util.*;

/**
 * Runtime dynamic-physics wrapper around a Create KineticNetwork (or an autonomous coasting network).
 * Tracks local gear ratios, effective moment of inertia, spanning-tree edges for O(N) torque shear checks,
 * and synchronizes speeds back into member KineticBlockEntities without flicker or packet spam.
 */
public final class DynamicKineticNetwork {
    private final long id;
    private final Level level;
    private KineticNetwork createNetwork;

    /** Members currently controlled by this dynamic network (may be coasting without a Create source). */
    private final Set<KineticBlockEntity> members = Collections.newSetFromMap(new IdentityHashMap<>());
    private final Map<KineticBlockEntity, Double> gearRatios = new IdentityHashMap<>();
    private final List<KineticBlockEntity> indexedNodes = new ArrayList<>();
    private final List<TorqueShearAnalyzer.TreeEdge> spanningTreeEdges = new ArrayList<>();
    private final Map<KineticBlockEntity, Integer> overloadTicks = new IdentityHashMap<>();
    private final Map<BlockPos, Double> smoothedCvtRatios = new HashMap<>();
    private final Map<KineticBlockEntity, RotationalSolver.AngularCouplingSpec> activeAngularCouplings = new IdentityHashMap<>();

    // Experimental segmented-drivetrain structures (1:1 shaft/gearbox segments + reducer links)
    private final List<SegmentedDrivetrainSolver.SegmentState> segments = new ArrayList<>();
    private final List<SegmentedDrivetrainSolver.ReducerLink> reducerLinks = new ArrayList<>();
    private final Map<KineticBlockEntity, Integer> nodeSegmentIndex = new IdentityHashMap<>();
    private final Map<KineticBlockEntity, Double> nodeSegmentLocalSign = new IdentityHashMap<>();

    private final RotationalSolver.NetworkState solverState;
    private KineticBlockEntity currentAnchor;
    private boolean topologyDirty = true;
    private boolean rebuiltThisTick = false;
    private boolean coastingOnly = false;
    private int neighborScanCooldown = 0;
    private double lastNetworkSyncedBaseRpm = Double.NaN;
    private int ticksSinceNetworkSync = 0;

    public DynamicKineticNetwork(long id, Level level, KineticNetwork createNetwork, double initialBaseRpm) {
        this.id = id;
        this.level = level;
        this.createNetwork = createNetwork;
        this.coastingOnly = (createNetwork == null);
        this.solverState = new RotationalSolver.NetworkState(id, initialBaseRpm, 1.0);
    }

    public long getId() {
        return id;
    }

    public Level getLevel() {
        return level;
    }

    public KineticNetwork getCreateNetwork() {
        return createNetwork;
    }

    public void setCreateNetwork(KineticNetwork createNetwork) {
        this.createNetwork = createNetwork;
        this.coastingOnly = (createNetwork == null);
    }

    public boolean isCoastingOnly() {
        return coastingOnly;
    }

    public RotationalSolver.NetworkState getSolverState() {
        return solverState;
    }

    /**
     * Returns the exact physics state owning {@code be} (its 1:1 segment state in segmented mode,
     * or the whole network's solverState in classic mode) so Clutches couple directly to the right body!
     */
    public RotationalSolver.NetworkState getSolverStateForMember(KineticBlockEntity be) {
        if (DynamicTorqueConfig.SERVER.useSegmentedDrivetrainSolver.get() && !segments.isEmpty()) {
            Integer segIdx = nodeSegmentIndex.get(be);
            if (segIdx != null && segIdx >= 0 && segIdx < segments.size()) {
                return segments.get(segIdx).state;
            }
        }
        return solverState;
    }

    /**
     * Returns the signed ratio of {@code be} relative to {@link #getSolverStateForMember(KineticBlockEntity)}
     * (either ±1.0 inside its 1:1 segment, or the full network gearRatio in classic mode).
     */
    public double getLocalSolverRatioForMember(KineticBlockEntity be) {
        if (DynamicTorqueConfig.SERVER.useSegmentedDrivetrainSolver.get() && !segments.isEmpty()) {
            return nodeSegmentLocalSign.getOrDefault(be, 1.0);
        }
        return gearRatios.getOrDefault(be, 1.0);
    }

    public List<SegmentedDrivetrainSolver.SegmentState> getSegmentsView() {
        return Collections.unmodifiableList(segments);
    }

    public List<SegmentedDrivetrainSolver.ReducerLink> getReducerLinksView() {
        return Collections.unmodifiableList(reducerLinks);
    }

    public Set<KineticBlockEntity> getMembersView() {
        return Collections.unmodifiableSet(members);
    }

    public void markTopologyDirty() {
        this.topologyDirty = true;
    }

    public double getBaseRpm() {
        return solverState.baseRpm;
    }

    public void setBaseRpm(double rpm) {
        this.solverState.baseRpm = rpm;
    }

    public double getLocalRpm(KineticBlockEntity be) {
        double r = gearRatios.getOrDefault(be, 1.0);
        return solverState.baseRpm * r;
    }

    public double getGearRatio(KineticBlockEntity be) {
        return gearRatios.getOrDefault(be, 1.0);
    }

    public double getEffectiveInertia() {
        return solverState.effectiveInertiaKpgM2;
    }

    public void addMember(KineticBlockEntity be, double initialRatio) {
        if (be == null || be.isRemoved()) {
            return;
        }
        members.add(be);
        gearRatios.putIfAbsent(be, initialRatio == 0.0 ? 1.0 : initialRatio);
        if (be instanceof DynamicKineticBlockEntityAccess access) {
            access.cdt$setDynamicNetworkId(id);
        }
        this.topologyDirty = true;
    }

    public void setInitialAnchor(KineticBlockEntity anchor) {
        this.currentAnchor = anchor;
    }

    public void removeMember(KineticBlockEntity be) {
        members.remove(be);
        gearRatios.remove(be);
        overloadTicks.remove(be);
        this.topologyDirty = true;
    }

    public boolean isEmpty() {
        return members.isEmpty();
    }

    /**
     * Synchronizes member set from Create's KineticNetwork (when attached) and rebuilds
     * gear ratios and spanning tree via BFS from the anchor node.
     */
    public void refreshMembersAndTopologyIfNeeded() {
        if (createNetwork != null) {
            members.clear();
            for (KineticBlockEntity be : createNetwork.members.keySet()) {
                if (be != null && !be.isRemoved() && be.getLevel() == level) {
                    members.add(be);
                }
            }
        } else {
            // Once a block joins a real Create KineticNetwork (e.g. Clutch locked at signal 0),
            // drop it from the passive/coasting network immediately so both don't fight over its speed.
            members.removeIf(be -> be == null || be.isRemoved() || be.getLevel() != level || be.network != null);
        }

        // Periodically scan immediate neighbors so newly placed blocks or touching same-direction
        // networks (e.g. after locking a Clutch or bridging two spinning lines) ALWAYS unify cleanly!
        if (++neighborScanCooldown >= 4) {
            neighborScanCooldown = 0;
            if (absorbOrMergeTouchingNeighbors()) {
                return;
            }
        }

        if (members.isEmpty()) {
            gearRatios.clear();
            indexedNodes.clear();
            spanningTreeEdges.clear();
            return;
        }

        rebuiltThisTick = false;
        if (!topologyDirty && indexedNodes.size() == members.size()) {
            // Only rebuild if a SpeedController's desired CVT ratio actually changed meaningfully!
            if (!checkAndSmoothSpeedControllerRatios()) {
                return;
            }
        }

        rebuildTopologyBfs();
        topologyDirty = false;
        rebuiltThisTick = true;
    }

    /**
     * Discovers newly placed stationary kinetic blocks OR touching same-direction DynamicKineticNetworks
     * connected across locked faces (never crossing open/slipping Clutches!) and unifies them cleanly
     * with energy-conserving speed equalization.
     *
     * @return true if this network was merged into another network and removed
     */
    private boolean absorbOrMergeTouchingNeighbors() {
        if (members.isEmpty() || level.isClientSide) {
            return false;
        }
        List<KineticBlockEntity> snapshot = new ArrayList<>(members);
        List<KineticBlockEntity> discovered = new ArrayList<>();
        double addedInertia = 0.0;
        double stopThreshold = DynamicTorqueConfig.SERVER.stopThresholdRpm.get();

        for (KineticBlockEntity m : snapshot) {
            if (m == null || m.isRemoved()) continue;
            if (m instanceof AnalogClutchAccess clutch && !clutch.cdt$isRigidlyLocked()) continue;
            List<KineticBlockEntity> neighbours = com.dynamictorque.mixin.RotationPropagatorAccessor.invokeGetConnectedNeighbours(m);
            if (neighbours == null) continue;
            for (KineticBlockEntity nb : neighbours) {
                if (nb == null || nb.isRemoved() || members.contains(nb)) continue;
                if (nb instanceof AnalogClutchAccess clutch && !clutch.cdt$isRigidlyLocked()) {
                    continue; // Never cross an unlocked/slipping Clutch
                }
                float mod = com.dynamictorque.mixin.RotationPropagatorAccessor.invokeGetRotationSpeedModifier(m, nb);
                if (Math.abs(mod) < 1e-5f) continue;

                DynamicKineticNetwork other = DynamicNetworkManager.findNetworkOf(level, nb);
                if (other != null && other != this) {
                    // Two distinct networks are physically touching! Merge if same direction or one is stopped!
                    double myProjected = m.getSpeed() * mod;
                    double otherSpeed = nb.getSpeed();
                    boolean oppositeRunning = Math.abs(myProjected) > stopThreshold
                            && Math.abs(otherSpeed) > stopThreshold
                            && (myProjected * otherSpeed) < 0.0;
                    if (!oppositeRunning) {
                        DynamicNetworkManager.mergeTwoTouchingNetworks(level, this, other, m, nb, mod);
                        // Check if we were absorbed into 'other'
                        return !DynamicNetworkManager.getNetworksForLevel(level).containsKey(this.id);
                    }
                    continue;
                }

                if (!coastingOnly) {
                    // Real Create-backed network touching a standalone stationary block (nb.network == null): absorb it!
                    if (nb.network != null || createNetwork == null) continue;
                    nb.source = m.getBlockPos();
                    nb.setNetwork(createNetwork.id);
                    createNetwork.add(nb);
                    members.add(nb);
                } else {
                    if (nb.network != null) continue;
                    members.add(nb);
                    nb.source = m.getBlockPos();
                }
                if (nb instanceof DynamicKineticBlockEntityAccess access) {
                    access.cdt$setDynamicNetworkId(id);
                }
                discovered.add(nb);
                double parentRatio = gearRatios.getOrDefault(m, 1.0);
                double childRatio = parentRatio * mod;
                gearRatios.put(nb, childRatio);
                addedInertia += InertiaRegistry.getInertiaKpgM2(nb) * childRatio * childRatio;
            }
        }

        if (!discovered.isEmpty()) {
            double oldInertia = solverState.effectiveInertiaKpgM2;
            if (oldInertia > 0.0 && addedInertia > 0.0) {
                solverState.baseRpm = RotationalSolver.computeEnergyConservingMergedRpm(oldInertia, solverState.baseRpm, addedInertia, 0.0);
            }
            topologyDirty = true;
        }
        return false;
    }

    private void rebuildTopologyBfs() {
        Map<KineticBlockEntity, Double> oldRatios = new IdentityHashMap<>(gearRatios);
        double prevBaseRpm = solverState.baseRpm;
        double prevBaseAngleDeg = solverState.baseAngleDeg;

        // Clear old phantom inertia anchor flag on previous members
        for (KineticBlockEntity old : indexedNodes) {
            if (old instanceof DynamicKineticBlockEntityAccess access) {
                access.cdt$setInertiaAnchor(false);
            }
        }

        gearRatios.clear();
        indexedNodes.clear();
        spanningTreeEdges.clear();

        // Pick a stable anchor node:
        // 1. Prefer a physical generator that ALREADY has a known ratio (preserves speed smoothly), else any generator.
        // 2. Otherwise KEEP currentAnchor if still in members (prevents a newly added 0-RPM block from zeroing an inertia network!).
        // 3. Otherwise prefer ANY existing member present in oldRatios before falling back to an arbitrary member.
        KineticBlockEntity anchor = null;
        boolean hasRealGenerator = false;
        for (KineticBlockEntity be : members) {
            if (Math.abs(be.getGeneratedSpeed()) > 1e-4f) {
                hasRealGenerator = true;
                if (oldRatios.containsKey(be)) {
                    anchor = be;
                    break;
                }
                if (anchor == null) {
                    anchor = be;
                }
            }
        }
        if (anchor == null) {
            if (currentAnchor != null && members.contains(currentAnchor) && !currentAnchor.isRemoved()) {
                anchor = currentAnchor;
            } else {
                for (KineticBlockEntity be : members) {
                    if (oldRatios.containsKey(be)) {
                        anchor = be;
                        break;
                    }
                }
            }
        }
        if (anchor == null) {
            anchor = members.iterator().next();
        }
        currentAnchor = anchor;

        // Mark anchor as Phantom "Inertia" source whenever this branch has no physical Create generator!
        if (!hasRealGenerator && anchor instanceof DynamicKineticBlockEntityAccess anchorAccess) {
            anchorAccess.cdt$setInertiaAnchor(true);
        }

        // First compute exact BFS topology & gear ratios relative to the new anchor (gearRatios.get(anchor) == 1.0).
        // Computing anchorCurrentRpm AFTER BFS guarantees we NEVER invert sign or mix ratios when anchor changes!
        Map<KineticBlockEntity, Integer> nodeIndex = new IdentityHashMap<>();
        ArrayDeque<KineticBlockEntity> queue = new ArrayDeque<>();
        gearRatios.put(anchor, 1.0);
        nodeIndex.put(anchor, 0);
        indexedNodes.add(anchor);
        queue.add(anchor);

        KineticBlockEntity lockedCycleToBreak = null;

        while (!queue.isEmpty()) {
            KineticBlockEntity current = queue.poll();
            int parentIdx = nodeIndex.get(current);
            double parentRatio = gearRatios.get(current);

            for (KineticBlockEntity neighbor : findConnectedMembers(current)) {
                double stepModifier = computeStepRatioModifier(current, neighbor, prevBaseRpm * parentRatio);
                if (Math.abs(stepModifier) < 1e-6) {
                    continue; // Open clutch / disconnected face — DO NOT traverse!
                }
                double expectedRatio = parentRatio * stepModifier;
                if (nodeIndex.containsKey(neighbor)) {
                    // Check for true topological gear lock (contradictory cycle like an odd loop of meshed cogwheels!)
                    if (!(current instanceof SpeedControllerBlockEntity) && !(neighbor instanceof SpeedControllerBlockEntity)) {
                        double existingRatio = gearRatios.get(neighbor);
                        double tol = 0.02 * Math.max(1.0, Math.abs(existingRatio));
                        if (Math.abs(expectedRatio - existingRatio) > tol) {
                            lockedCycleToBreak = neighbor;
                        }
                    }
                    continue;
                }
                int childIdx = indexedNodes.size();
                nodeIndex.put(neighbor, childIdx);
                indexedNodes.add(neighbor);
                gearRatios.put(neighbor, expectedRatio);
                // Keep Create's source chain consistent with our live spanning tree (skip real generators)
                if (Math.abs(neighbor.getGeneratedSpeed()) <= 1e-4f) {
                    neighbor.source = current.getBlockPos();
                }
                spanningTreeEdges.add(new TorqueShearAnalyzer.TreeEdge(parentIdx, childIdx, expectedRatio));
                queue.add(neighbor);
            }
        }

        // If a contradictory gear loop was built ("две сцепленные шестеренки крутящиеся не туда"), break it!
        if (lockedCycleToBreak != null && !level.isClientSide && !lockedCycleToBreak.isRemoved()) {
            BlockPos breakPos = lockedCycleToBreak.getBlockPos();
            if (level instanceof ServerLevel sl) {
                sl.playSound(null, breakPos, SoundEvents.ITEM_BREAK, SoundSource.BLOCKS, 1.0f, 0.7f);
                sl.sendParticles(ParticleTypes.CRIT, breakPos.getX() + 0.5, breakPos.getY() + 0.5, breakPos.getZ() + 0.5, 10, 0.25, 0.25, 0.25, 0.1);
            }
            level.destroyBlock(breakPos, true);
        }

        // Preserve exact physical speed & angular position (phase theta) using the KNOWN new BFS gear ratios!
        // For any surviving member 'ref' present in oldRatios:
        //   anchorRpm   = (prevBaseRpm * oldRatio(ref)) / newRatio(ref)
        //   anchorAngle = (prevBaseAngle * oldRatio(ref)) / newRatio(ref)
        // This NEVER flips sign even if the new anchor is across a gearbox or meshed cogwheel from the old anchor!
        double anchorCurrentRpm = 0.0;
        double anchorCurrentAngleDeg = prevBaseAngleDeg;
        boolean resolvedFromOld = false;

        if (!oldRatios.isEmpty()) {
            // Prefer anchor itself if it was in oldRatios, else any reachable surviving member in oldRatios
            KineticBlockEntity ref = oldRatios.containsKey(anchor) ? anchor : null;
            if (ref == null) {
                for (KineticBlockEntity node : indexedNodes) {
                    if (oldRatios.containsKey(node)) {
                        double nr = gearRatios.getOrDefault(node, 0.0);
                        if (Math.abs(nr) > 1e-6) {
                            ref = node;
                            break;
                        }
                    }
                }
            }
            if (ref != null) {
                double oldR = oldRatios.get(ref);
                double newR = gearRatios.getOrDefault(ref, 1.0);
                if (Math.abs(newR) > 1e-6) {
                    anchorCurrentRpm = (prevBaseRpm * oldR) / newR;
                    anchorCurrentAngleDeg = (prevBaseAngleDeg * oldR) / newR;
                    resolvedFromOld = true;
                }
            }
        }

        if (!resolvedFromOld) {
            // Brand-new network (no oldRatios): project EVERY reachable member's live speed through its exact new gearRatio!
            double weightedProjRpm = 0.0;
            double totalRefInertia = 0.0;
            for (KineticBlockEntity node : indexedNodes) {
                double newR = gearRatios.getOrDefault(node, 1.0);
                if (Math.abs(newR) < 1e-6) continue;
                float nodeSpd = node.getSpeed();
                if (Math.abs(nodeSpd) > 1e-4f) {
                    double refI = InertiaRegistry.getInertiaKpgM2(node) * newR * newR;
                    weightedProjRpm += refI * (nodeSpd / newR);
                    totalRefInertia += refI;
                }
            }
            if (totalRefInertia > 1e-6) {
                anchorCurrentRpm = weightedProjRpm / totalRefInertia;
            } else {
                anchorCurrentRpm = prevBaseRpm;
            }
            if (anchor instanceof DynamicKineticBlockEntityAccess a && a.cdt$hasDynamicAngle()) {
                anchorCurrentAngleDeg = a.cdt$getDynamicAngleDeg();
            }
        }

        // Any members NOT reachable from anchor via transmitting faces were physically cut off
        // (e.g. a Clutch opened/slipped or a shaft was broken!).
        // Eject them cleanly from BOTH Create-backed and coasting networks, and hand spinning cut-off
        // members off to their own coasting network so they immediately slow down and STOP (or run on
        // their own generator if the cut-off half has one)!
        Map<KineticBlockEntity, Float> cutOffSpeeds = new IdentityHashMap<>();
        List<KineticBlockEntity> unreachable = new ArrayList<>();
        for (KineticBlockEntity be : members) {
            if (!nodeIndex.containsKey(be) && be != null && !be.isRemoved()) {
                unreachable.add(be);
            }
        }
        if (!unreachable.isEmpty()) {
            for (KineticBlockEntity be : unreachable) {
                float spd = be.getSpeed();
                if (createNetwork != null) {
                    createNetwork.remove(be);
                    be.setNetwork(null);
                }
                if (be instanceof DynamicKineticBlockEntityAccess access) {
                    access.cdt$setDynamicNetworkId(0L);
                    access.cdt$setInertiaAnchor(false);
                }
                be.source = null;
                if (Math.abs(spd) > DynamicTorqueConfig.SERVER.stopThresholdRpm.get()
                        || Math.abs(be.getGeneratedSpeed()) > 1e-4f) {
                    cutOffSpeeds.put(be, spd);
                } else {
                    if (be instanceof DynamicKineticBlockEntityAccess access) {
                        access.cdt$setDynamicSpeed(0.0f);
                        access.cdt$setDynamicAccelRpmPerSec(0.0f);
                        access.cdt$forceSyncToVanillaClients();
                    } else {
                        be.sendData();
                    }
                }
            }
            members.retainAll(nodeIndex.keySet());
            if (!cutOffSpeeds.isEmpty() && !level.isClientSide) {
                DynamicNetworkManager.createCoastingNetworkWithSpeeds(level, cutOffSpeeds);
            }
        }

        solverState.baseRpm = anchorCurrentRpm;
        solverState.baseAngleDeg = anchorCurrentAngleDeg;
        rebuildSegmentsFromSpanningTree();
    }

    /**
     * Decomposes the BFS spanning tree into 1:1 physical segments (shafts, same-size cogs, gearboxes,
     * belts, chain drives, locked clutches) separated ONLY at speed-changing reducers (|stepMod| != 1.0).
     */
    private void rebuildSegmentsFromSpanningTree() {
        Map<KineticBlockEntity, Double> prevSegRpms = new IdentityHashMap<>();
        Map<KineticBlockEntity, Double> prevSegAngles = new IdentityHashMap<>();
        for (KineticBlockEntity be : indexedNodes) {
            Integer oldIdx = nodeSegmentIndex.get(be);
            if (oldIdx != null && oldIdx >= 0 && oldIdx < segments.size()) {
                double oldSign = nodeSegmentLocalSign.getOrDefault(be, 1.0);
                RotationalSolver.NetworkState st = segments.get(oldIdx).state;
                prevSegRpms.put(be, st.baseRpm * oldSign);
                prevSegAngles.put(be, st.baseAngleDeg * oldSign);
            }
        }

        segments.clear();
        reducerLinks.clear();
        nodeSegmentIndex.clear();
        nodeSegmentLocalSign.clear();

        if (indexedNodes.isEmpty()) {
            return;
        }

        int n = indexedNodes.size();
        int[] segOfNode = new int[n];
        double[] signOfNode = new double[n];
        double[] segRefRatio = new double[n];
        java.util.Arrays.fill(segOfNode, -1);

        // Root node (anchor, index 0) starts segment 0
        segOfNode[0] = 0;
        signOfNode[0] = 1.0;
        segRefRatio[0] = 1.0;
        KineticBlockEntity rootBe = indexedNodes.get(0);
        double rootRpm = prevSegRpms.getOrDefault(rootBe, solverState.baseRpm);
        double rootAng = prevSegAngles.getOrDefault(rootBe, solverState.baseAngleDeg);
        segments.add(new SegmentedDrivetrainSolver.SegmentState(id, rootRpm, rootAng, 1.0));

        double reducerFreq = DynamicTorqueConfig.SERVER.reducerNaturalFreqRadSec.get();
        double maxShaftTorque = DynamicTorqueConfig.SERVER.maxShaftTorquePNm.get();

        // Walk spanningTreeEdges in BFS parent-before-child order
        for (TorqueShearAnalyzer.TreeEdge edge : spanningTreeEdges) {
            int pIdx = edge.parentIndex();
            int cIdx = edge.childIndex();
            if (pIdx < 0 || pIdx >= n || cIdx < 0 || cIdx >= n) continue;

            int parentSeg = segOfNode[pIdx];
            if (parentSeg < 0) parentSeg = 0;
            double parentNetRatio = gearRatios.getOrDefault(indexedNodes.get(pIdx), 1.0);
            double childNetRatio = edge.edgeGearRatio();
            double stepMod = Math.abs(parentNetRatio) > 1.0e-6 ? (childNetRatio / parentNetRatio) : 1.0;

            if (Math.abs(Math.abs(stepMod) - 1.0) < 1.0e-3) {
                // 1:1 connection (shaft, gearbox, belt, chain drive, same-size cog) -> SAME physical segment!
                segOfNode[cIdx] = parentSeg;
                signOfNode[cIdx] = signOfNode[pIdx] * (stepMod >= 0.0 ? 1.0 : -1.0);
            } else {
                // Speed-changing reducer / overdrive -> NEW physical segment + ReducerLink!
                int newSegIdx = segments.size();
                segOfNode[cIdx] = newSegIdx;
                signOfNode[cIdx] = 1.0;
                segRefRatio[newSegIdx] = childNetRatio;

                // Signed ratio from parentSeg anchor to newSeg anchor:
                // child = (parentSegAnchor * signOfNode[pIdx]) * stepMod
                double segToSegRatio = signOfNode[pIdx] * stepMod;

                KineticBlockEntity childBe = indexedNodes.get(cIdx);
                SegmentedDrivetrainSolver.SegmentState parentSegObj = segments.get(parentSeg);
                double initRpm = prevSegRpms.getOrDefault(childBe, parentSegObj.state.baseRpm * segToSegRatio);
                double initAng = prevSegAngles.getOrDefault(childBe, parentSegObj.state.baseAngleDeg * segToSegRatio);
                long segId = id ^ ((long) (newSegIdx + 1) * 0x9E3779B97F4A7C15L);
                if (segId == 0L) segId = -(newSegIdx + 1L);

                SegmentedDrivetrainSolver.SegmentState childSegObj =
                        new SegmentedDrivetrainSolver.SegmentState(segId, initRpm, initAng, 1.0);
                segments.add(childSegObj);

                double maxLinkTorque = maxShaftTorque > 0.0 ? maxShaftTorque * 1.5 : 0.0;
                reducerLinks.add(new SegmentedDrivetrainSolver.ReducerLink(
                        parentSegObj,
                        childSegObj,
                        segToSegRatio,
                        reducerFreq,
                        1.0,
                        maxLinkTorque,
                        cIdx
                ));
            }
        }

        for (int i = 0; i < n; i++) {
            KineticBlockEntity be = indexedNodes.get(i);
            int sIdx = segOfNode[i] >= 0 ? segOfNode[i] : 0;
            nodeSegmentIndex.put(be, sIdx);
            nodeSegmentLocalSign.put(be, signOfNode[i] == 0.0 ? 1.0 : signOfNode[i]);
        }
    }

    private boolean checkAndSmoothSpeedControllerRatios() {
        boolean changed = false;
        double minUnder = DynamicTorqueConfig.SERVER.cvtMinUnderdriveRatio.get();
        double maxOver = DynamicTorqueConfig.SERVER.cvtMaxOverdriveRatio.get();

        for (KineticBlockEntity be : indexedNodes) {
            if (be instanceof SpeedControllerBlockEntity sc && !sc.isRemoved()) {
                double target = sc.targetSpeed != null ? sc.targetSpeed.getValue() : 0.0;
                double inputRpm = solverState.baseRpm * gearRatios.getOrDefault(sc, 1.0);
                double desired = RotationalSolver.computeAsymmetricCvtRatio(inputRpm, target, minUnder, maxOver);
                BlockPos scPos = sc.getBlockPos();
                double current = smoothedCvtRatios.getOrDefault(scPos, desired);
                double diff = desired - current;
                if (Math.abs(diff) > 0.015) {
                    // Smooth rate-limited CVT adjustment (prevents sudden inertia/torque spikes!)
                    double maxStep = Math.max(0.1, Math.abs(current) * 0.25);
                    double next = current + Math.max(-maxStep, Math.min(maxStep, diff));
                    smoothedCvtRatios.put(scPos, next);
                    changed = true;
                }
            }
        }
        return changed;
    }

    private List<KineticBlockEntity> findConnectedMembers(KineticBlockEntity from) {
        List<KineticBlockEntity> out = new ArrayList<>();
        // Use Create's exact neighbor discovery and match by object identity (members.contains)
        // so ExtraKinetics pairs sharing one BlockPos (SwivelBearing + SwivelBearingCogwheel) never collide!
        List<KineticBlockEntity> createNeighbours = com.dynamictorque.mixin.RotationPropagatorAccessor.invokeGetConnectedNeighbours(from);
        if (createNeighbours != null) {
            for (KineticBlockEntity neighbor : createNeighbours) {
                if (neighbor != null && neighbor != from && members.contains(neighbor)) {
                    out.add(neighbor);
                }
            }
        }
        return out;
    }

    private double computeStepRatioModifier(KineticBlockEntity from, KineticBlockEntity to, double fromCurrentRpm) {
        // Asymmetric CVT ONLY applies across the VERTICAL interface between a Rotation Speed Controller
        // and the Large Cogwheel directly ABOVE it! Horizontal side shafts on the Speed Controller are 1:1!
        boolean fromIsControllerToTopCog = (from instanceof SpeedControllerBlockEntity)
                && to.getBlockPos().equals(from.getBlockPos().above());
        boolean fromIsTopCogToController = (to instanceof SpeedControllerBlockEntity)
                && from.getBlockPos().equals(to.getBlockPos().above());

        if (fromIsControllerToTopCog || fromIsTopCogToController) {
            SpeedControllerBlockEntity sc = fromIsControllerToTopCog
                    ? (SpeedControllerBlockEntity) from
                    : (SpeedControllerBlockEntity) to;
            double target = sc.targetSpeed != null ? sc.targetSpeed.getValue() : 0.0;
            double minUnder = DynamicTorqueConfig.SERVER.cvtMinUnderdriveRatio.get();
            double maxOver = DynamicTorqueConfig.SERVER.cvtMaxOverdriveRatio.get();
            double desired = RotationalSolver.computeAsymmetricCvtRatio(fromCurrentRpm, target, minUnder, maxOver);
            double ratio = smoothedCvtRatios.computeIfAbsent(sc.getBlockPos(), k -> desired);
            // Clamp strictly within [minUnder, maxOver] so CVT can NEVER explode to 64x or 256x!
            if (Math.abs(ratio) < 1e-6) {
                return 0.0;
            }
            double mag = Math.max(minUnder, Math.min(maxOver, Math.abs(ratio)));
            return Math.copySign(mag, ratio);
        }

        // Delegate to Create's exact RotationPropagator.getRotationSpeedModifier!
        // Correctly handles large<->small cogwheels (-2.0 / -0.5), same-size cogs (-1.0),
        // horizontal shafts through SpeedController (+1.0), diagonal cog meshing, gearboxes, chain drives, belts, clutches.
        // IMPORTANT: if exactMod == 0.0f, the blocks are DISCONNECTED (e.g. open/slipping clutch) — NEVER fall back to 1.0!
        return com.dynamictorque.mixin.RotationPropagatorAccessor.invokeGetRotationSpeedModifier(from, to);
    }

    /**
     * Populates segment states (when experimental segmented drivetrain mode is enabled) before stepping.
     */
    public void prepareSegmentsForSolverStep() {
        if (segments.isEmpty()) {
            rebuildSegmentsFromSpanningTree();
        }
        activeAngularCouplings.clear();

        double baseFriction = DynamicTorqueConfig.SERVER.baseBearingFriction.get();
        double minInertia = DynamicTorqueConfig.SERVER.minNetworkInertia.get();
        boolean aeroEnabled = DynamicTorqueConfig.SERVER.enableAeronauticsIntegration.get();

        double[] segInertia = new double[segments.size()];
        double[] segFriction = new double[segments.size()];
        for (SegmentedDrivetrainSolver.SegmentState seg : segments) {
            seg.state.generators.clear();
            seg.state.consumers.clear();
            seg.state.externalLoads.clear();
            seg.state.angularCouplings.clear();
            seg.state.maxAbsGearRatio = 1.0;
        }

        double totalRefInertia = 0.0;
        for (KineticBlockEntity be : indexedNodes) {
            if (be.isRemoved()) continue;
            int sIdx = nodeSegmentIndex.getOrDefault(be, 0);
            if (sIdx < 0 || sIdx >= segments.size()) continue;
            double localSign = nodeSegmentLocalSign.getOrDefault(be, 1.0);
            double netRatio = gearRatios.getOrDefault(be, 1.0);
            RotationalSolver.NetworkState st = segments.get(sIdx).state;

            double localInertia = InertiaRegistry.getInertiaKpgM2(be);
            segInertia[sIdx] += localInertia;
            segFriction[sIdx] += baseFriction;
            totalRefInertia += localInertia * netRatio * netRatio;

            float genSpeed = be.getGeneratedSpeed();
            if (be.isSource() && Math.abs(genSpeed) > 1e-4f) {
                boolean isCreative = be instanceof CreativeMotorBlockEntity;
                double nominalTorque = Math.max(0.0, be.calculateAddedStressCapacity());
                int dirSign = genSpeed >= 0 ? 1 : -1;
                st.generators.add(new RotationalSolver.GeneratorSpec(
                        Math.abs(genSpeed),
                        nominalTorque,
                        localSign,
                        dirSign,
                        isCreative,
                        Math.abs(genSpeed)
                ));
            }

            float stressImpact = be.calculateStressApplied();
            if (stressImpact > 0.0f) {
                double loadFactor = ConsumerLoadRegistry.getLoadFactor(be);
                st.consumers.add(new RotationalSolver.ConsumerSpec(stressImpact, loadFactor, localSign));
            }

            if (aeroEnabled) {
                double localRpm = st.baseRpm * localSign;
                RotationalSolver.ExternalLoadSpec ext = AeronauticsCompat.sampleExternalLoad(be, localRpm, localSign);
                if (ext != null) {
                    st.externalLoads.add(ext);
                }
                RotationalSolver.AngularCouplingSpec ac = AeronauticsCompat.sampleAngularCoupling(be, localRpm, localSign);
                if (ac != null) {
                    st.angularCouplings.add(ac);
                    activeAngularCouplings.put(be, ac);
                }
            }
        }

        for (int i = 0; i < segments.size(); i++) {
            RotationalSolver.NetworkState st = segments.get(i).state;
            st.effectiveInertiaKpgM2 = Math.max(minInertia, segInertia[i]);
            st.bearingFrictionRefPNm = segFriction[i];
        }
        solverState.effectiveInertiaKpgM2 = Math.max(minInertia, totalRefInertia);
    }

    /**
     * Applies solved segmented-drivetrain states back to every member KineticBlockEntity, checks
     * reducer torque shear, applies SwivelBearing equal-and-opposite reaction impulses, and syncs clients.
     */
    public void applySolvedSegmentsAndSyncClients(GeneratorTorqueCurve curve) {
        if (segments.isEmpty()) {
            return;
        }
        // Keep root solverState mirrored to segment 0 for coasting-stop checks and mergers
        RotationalSolver.NetworkState rootSeg = segments.get(0).state;
        solverState.baseRpm = rootSeg.baseRpm;
        solverState.baseAngleDeg = rootSeg.baseAngleDeg;
        solverState.baseAccelRpmPerSec = rootSeg.baseAccelRpmPerSec;
        solverState.netTorqueRefPNm = rootSeg.netTorqueRefPNm;
        solverState.stalled = rootSeg.stalled;

        boolean shearEnabled = DynamicTorqueConfig.SERVER.enableShaftShearing.get();
        double maxShaftTorque = DynamicTorqueConfig.SERVER.maxShaftTorquePNm.get();
        boolean aeroEnabled = DynamicTorqueConfig.SERVER.enableAeronauticsIntegration.get();
        int syncInterval = DynamicTorqueConfig.SERVER.syncIntervalTicks.get();
        double syncThreshold = DynamicTorqueConfig.SERVER.syncSpeedThresholdRpm.get();

        // Check if any segment changed speed enough to sync the network cleanly on one tick
        ticksSinceNetworkSync++;
        boolean firstNetSync = Double.isNaN(lastNetworkSyncedBaseRpm);
        double maxSpeedDelta = firstNetSync ? Double.MAX_VALUE : Math.abs(rootSeg.baseRpm - lastNetworkSyncedBaseRpm);
        boolean crossedZeroOrSign = !firstNetSync && (
                (lastNetworkSyncedBaseRpm == 0.0 && rootSeg.baseRpm != 0.0)
                        || (lastNetworkSyncedBaseRpm != 0.0 && rootSeg.baseRpm == 0.0)
                        || (lastNetworkSyncedBaseRpm * rootSeg.baseRpm < 0.0)
        );
        boolean networkNeedsSync = rebuiltThisTick
                || firstNetSync
                || crossedZeroOrSign
                || (ticksSinceNetworkSync >= syncInterval && maxSpeedDelta >= syncThreshold)
                || (ticksSinceNetworkSync >= 20 && maxSpeedDelta >= 0.1);
        if (networkNeedsSync) {
            lastNetworkSyncedBaseRpm = rootSeg.baseRpm;
            ticksSinceNetworkSync = 0;
        }

        // Map reducer transmitted torques to their bridge blocks for Goggles & shear checks
        Map<KineticBlockEntity, Double> bridgeTorque = new IdentityHashMap<>();
        KineticBlockEntity toBreak = null;
        double worstRatio = 1.0;
        int graceTicks = DynamicTorqueConfig.SERVER.shearGraceTicks.get();
        for (SegmentedDrivetrainSolver.ReducerLink rl : reducerLinks) {
            if (rl.bridgeNodeIndex >= 0 && rl.bridgeNodeIndex < indexedNodes.size()) {
                KineticBlockEntity bridgeBe = indexedNodes.get(rl.bridgeNodeIndex);
                double maxLocalTorque = Math.max(Math.abs(rl.lastTorqueBPNm), Math.abs(rl.stepRatio * rl.lastTorqueBPNm));
                bridgeTorque.put(bridgeBe, maxLocalTorque);
                if (shearEnabled && maxShaftTorque > 0.0 && !rebuiltThisTick && !level.isClientSide) {
                    double ratio = maxLocalTorque / maxShaftTorque;
                    if (ratio > 1.0) {
                        int count = overloadTicks.getOrDefault(bridgeBe, 0) + 1;
                        overloadTicks.put(bridgeBe, count);
                        if (count >= graceTicks && ratio > worstRatio) {
                            worstRatio = ratio;
                            toBreak = bridgeBe;
                        }
                    } else {
                        overloadTicks.remove(bridgeBe);
                    }
                }
            }
        }

        for (KineticBlockEntity be : indexedNodes) {
            if (be.isRemoved()) continue;
            int sIdx = nodeSegmentIndex.getOrDefault(be, 0);
            if (sIdx < 0 || sIdx >= segments.size()) continue;
            SegmentedDrivetrainSolver.SegmentState seg = segments.get(sIdx);
            RotationalSolver.NetworkState st = seg.state;
            double localSign = nodeSegmentLocalSign.getOrDefault(be, 1.0);
            double netRatio = gearRatios.getOrDefault(be, 1.0);

            double prevLocalRpm = be.getSpeed();
            double localRpm = st.baseRpm * localSign;
            double localAccel = st.baseAccelRpmPerSec * localSign;
            double localAngleDeg = ((st.baseAngleDeg * localSign) % 360.0 + 360.0) % 360.0;

            double localGenTorque = 0.0;
            float genSpeed = be.getGeneratedSpeed();
            if (be.isSource() && Math.abs(genSpeed) > 1e-4f) {
                int dir = genSpeed >= 0 ? 1 : -1;
                localGenTorque = dir * curve.computeTorque(
                        Math.max(0.0, be.calculateAddedStressCapacity()),
                        Math.abs(genSpeed),
                        localRpm * dir
                );
            }
            double localConsTorque = 0.0;
            float impact = be.calculateStressApplied();
            if (impact > 0.0f) {
                localConsTorque = impact * ConsumerLoadRegistry.getLoadFactor(be);
            }

            if (be instanceof DynamicKineticBlockEntityAccess access) {
                double rSq = Math.max(1.0e-6, netRatio * netRatio);
                double localNetInertia = solverState.effectiveInertiaKpgM2 / rSq;
                access.cdt$setDynamicNetworkId(seg.segmentId);
                access.cdt$setDynamicGearRatio((float) localSign);
                access.cdt$setNetworkBaseRpm((float) st.baseRpm);
                access.cdt$setDynamicAngleDeg((float) localAngleDeg);
                access.cdt$setDynamicSpeed((float) localRpm);
                access.cdt$setDynamicAccelRpmPerSec((float) localAccel);
                access.cdt$setDynamicStalled(st.stalled);
                access.cdt$setNetworkEffectiveInertia((float) localNetInertia);
                access.cdt$setNetworkNetTorque((float) (st.netTorqueRefPNm * localSign));
                access.cdt$setLastLocalTorquePNm((float) (localGenTorque != 0.0 ? localGenTorque : -localConsTorque));
                if (bridgeTorque.containsKey(be)) {
                    access.cdt$setLastTransmittedTorquePNm(bridgeTorque.get(be).floatValue());
                }
                if (networkNeedsSync) {
                    access.cdt$forceSyncToVanillaClients();
                }
            }

            if (aeroEnabled) {
                RotationalSolver.AngularCouplingSpec ac = activeAngularCouplings.get(be);
                if (ac != null) {
                    AeronauticsCompat.applySwivelBearingReactionAndSync(
                            be,
                            ac.appliedImpulseToNetPNmS,
                            st.baseAngleDeltaDegThisTick * localSign,
                            prevLocalRpm
                    );
                }
            }
        }

        if (toBreak != null && !toBreak.isRemoved()) {
            BlockPos pos = toBreak.getBlockPos();
            overloadTicks.remove(toBreak);
            if (level instanceof ServerLevel sl) {
                sl.playSound(null, pos, SoundEvents.ITEM_BREAK, SoundSource.BLOCKS, 1.0f, 0.7f);
                sl.sendParticles(ParticleTypes.CRIT, pos.getX() + 0.5, pos.getY() + 0.5, pos.getZ() + 0.5, 10, 0.3, 0.3, 0.3, 0.1);
            }
            level.destroyBlock(pos, true);
        }
    }

    /**
     * Populates solverState from all member BlockEntities (generators, active/idle consumers,
     * inertia, friction, and Create: Aeronautics physical bearing loads) before stepping.
     */
    public void prepareForSolverStep() {
        solverState.generators.clear();
        solverState.consumers.clear();
        solverState.externalLoads.clear();
        solverState.angularCouplings.clear();
        activeAngularCouplings.clear();

        double totalInertiaRef = 0.0;
        double totalBearingFrictionRef = 0.0;
        double maxAbsRatio = 1.0;
        double baseFriction = DynamicTorqueConfig.SERVER.baseBearingFriction.get();
        boolean aeroEnabled = DynamicTorqueConfig.SERVER.enableAeronauticsIntegration.get();

        for (KineticBlockEntity be : indexedNodes) {
            if (be.isRemoved()) continue;
            double r = gearRatios.getOrDefault(be, 1.0);
            double absR = Math.abs(r);
            maxAbsRatio = Math.max(maxAbsRatio, absR);

            double localInertia = InertiaRegistry.getInertiaKpgM2(be);
            totalInertiaRef += localInertia * r * r;
            totalBearingFrictionRef += baseFriction * absR;

            // Generator
            float genSpeed = be.getGeneratedSpeed();
            if (be.isSource() && Math.abs(genSpeed) > 1e-4f) {
                boolean isCreative = be instanceof CreativeMotorBlockEntity;
                double nominalTorque = Math.max(0.0, be.calculateAddedStressCapacity());
                int dirSign = genSpeed >= 0 ? 1 : -1;
                solverState.generators.add(new RotationalSolver.GeneratorSpec(
                        Math.abs(genSpeed),
                        nominalTorque,
                        r,
                        dirSign,
                        isCreative,
                        Math.abs(genSpeed)
                ));
            }

            // Consumer (with Idle vs Active load factor!)
            float stressImpact = be.calculateStressApplied();
            if (stressImpact > 0.0f) {
                double loadFactor = ConsumerLoadRegistry.getLoadFactor(be);
                solverState.consumers.add(new RotationalSolver.ConsumerSpec(stressImpact, loadFactor, r));
            }

            // Create: Aeronautics physical bearings, propellers, offroad wheels, torsion springs
            if (aeroEnabled) {
                RotationalSolver.ExternalLoadSpec ext = AeronauticsCompat.sampleExternalLoad(be, solverState.baseRpm * r, r);
                if (ext != null) {
                    solverState.externalLoads.add(ext);
                }
                RotationalSolver.AngularCouplingSpec ac = AeronauticsCompat.sampleAngularCoupling(be, solverState.baseRpm * r, r);
                if (ac != null) {
                    solverState.angularCouplings.add(ac);
                    activeAngularCouplings.put(be, ac);
                }
            }
        }

        solverState.effectiveInertiaKpgM2 = Math.max(DynamicTorqueConfig.SERVER.minNetworkInertia.get(), totalInertiaRef);
        solverState.bearingFrictionRefPNm = totalBearingFrictionRef;
        solverState.maxAbsGearRatio = maxAbsRatio;
    }

    /**
     * Applies solved speeds back to every member KineticBlockEntity, runs O(N) shaft shear analysis,
     * applies feedback to Create: Aeronautics physical bearings, and sends throttled vanilla BlockEntity
     * updates so clients without this mod see smooth real-time RPM changes!
     */
    public void applySolvedStateAndSyncClients(GeneratorTorqueCurve curve) {
        double baseRpm = solverState.baseRpm;
        double alphaRad = RotationalUnits.rpmToRadPerSec(solverState.baseAccelRpmPerSec);
        int n = indexedNodes.size();
        double[] nodeDemandRef = new double[n];

        boolean shearEnabled = DynamicTorqueConfig.SERVER.enableShaftShearing.get();
        double maxShaftTorque = DynamicTorqueConfig.SERVER.maxShaftTorquePNm.get();
        boolean aeroEnabled = DynamicTorqueConfig.SERVER.enableAeronauticsIntegration.get();
        int syncInterval = DynamicTorqueConfig.SERVER.syncIntervalTicks.get();
        double syncThreshold = DynamicTorqueConfig.SERVER.syncSpeedThresholdRpm.get();

        // Network-wide synchronized sendData() trigger so ALL shafts & cogwheels in the same network
        // update on the EXACT same tick (eliminates staggered-tick shaft/cog misalignment!).
        ticksSinceNetworkSync++;
        boolean firstNetSync = Double.isNaN(lastNetworkSyncedBaseRpm);
        boolean crossedZeroOrSign = !firstNetSync && (
                (lastNetworkSyncedBaseRpm == 0.0 && baseRpm != 0.0)
                        || (lastNetworkSyncedBaseRpm != 0.0 && baseRpm == 0.0)
                        || (lastNetworkSyncedBaseRpm * baseRpm < 0.0)
        );
        double maxScaledDelta = firstNetSync
                ? Double.MAX_VALUE
                : Math.abs(baseRpm - lastNetworkSyncedBaseRpm) * Math.max(1.0, solverState.maxAbsGearRatio);
        boolean networkNeedsSync = rebuiltThisTick
                || firstNetSync
                || crossedZeroOrSign
                || (ticksSinceNetworkSync >= syncInterval && maxScaledDelta >= syncThreshold)
                || (ticksSinceNetworkSync >= 20 && maxScaledDelta >= 0.1);
        if (networkNeedsSync) {
            lastNetworkSyncedBaseRpm = baseRpm;
            ticksSinceNetworkSync = 0;
        }

        for (int i = 0; i < n; i++) {
            KineticBlockEntity be = indexedNodes.get(i);
            if (be.isRemoved()) continue;

            double r = gearRatios.getOrDefault(be, 1.0);
            double prevLocalRpm = be.getSpeed();
            double localRpm = baseRpm * r;
            double localAccel = solverState.baseAccelRpmPerSec * r;
            double localAngleDeg = ((solverState.baseAngleDeg * r) % 360.0 + 360.0) % 360.0;

            // Compute individual block torque for Goggles & tree shear balance
            double localGenTorque = 0.0;
            float genSpeed = be.getGeneratedSpeed();
            if (be.isSource() && Math.abs(genSpeed) > 1e-4f) {
                int dir = genSpeed >= 0 ? 1 : -1;
                localGenTorque = dir * curve.computeTorque(
                        Math.max(0.0, be.calculateAddedStressCapacity()),
                        Math.abs(genSpeed),
                        localRpm * dir
                );
            }
            double localConsTorque = 0.0;
            float impact = be.calculateStressApplied();
            if (impact > 0.0f) {
                localConsTorque = impact * ConsumerLoadRegistry.getLoadFactor(be);
            }

            double localInertia = InertiaRegistry.getInertiaKpgM2(be);
            double motionSign = Math.abs(baseRpm) > 1e-4 ? Math.signum(baseRpm) : 0.0;
            nodeDemandRef[i] = localInertia * r * r * alphaRad
                    + Math.abs(r) * localConsTorque * motionSign
                    - r * localGenTorque;

            // Write back into KineticBlockEntity (both velocity AND shared network phase!)
            // Reflect effective network inertia (I_eff / r^2) and net torque (tau_net / r) onto THIS block's
            // local speed so Goggles always show the true inertia & energy for the shaft you're looking at!
            if (be instanceof DynamicKineticBlockEntityAccess access) {
                double rSq = Math.max(1.0e-6, r * r);
                double localNetInertia = solverState.effectiveInertiaKpgM2 / rSq;
                double localNetTorque = Math.abs(r) > 1.0e-4 ? (solverState.netTorqueRefPNm / r) : solverState.netTorqueRefPNm;
                access.cdt$setDynamicNetworkId(id);
                access.cdt$setDynamicGearRatio((float) r);
                access.cdt$setNetworkBaseRpm((float) baseRpm);
                access.cdt$setDynamicAngleDeg((float) localAngleDeg);
                access.cdt$setDynamicSpeed((float) localRpm);
                access.cdt$setDynamicAccelRpmPerSec((float) localAccel);
                access.cdt$setDynamicStalled(solverState.stalled);
                access.cdt$setNetworkEffectiveInertia((float) localNetInertia);
                access.cdt$setNetworkNetTorque((float) localNetTorque);
                access.cdt$setLastLocalTorquePNm((float) (localGenTorque != 0.0 ? localGenTorque : -localConsTorque));
                if (networkNeedsSync) {
                    access.cdt$forceSyncToVanillaClients();
                }
            }

            // Apply exact equal-and-opposite physical reaction impulse (-J) to Create: Aeronautics SwivelBearing SubLevel
            // and keep targetAngleDegrees aligned with our network's integrated position theta!
            if (aeroEnabled) {
                RotationalSolver.AngularCouplingSpec ac = activeAngularCouplings.get(be);
                if (ac != null) {
                    AeronauticsCompat.applySwivelBearingReactionAndSync(
                            be,
                            ac.appliedImpulseToNetPNmS,
                            solverState.baseAngleDeltaDegThisTick * r,
                            prevLocalRpm
                    );
                }
                double availableTorque = Math.max(Math.abs(solverState.totalGeneratorTorqueRefPNm), Math.abs(solverState.netTorqueRefPNm))
                        / Math.max(1e-4, Math.abs(r));
                AeronauticsCompat.applyFeedbackToBlockEntity(be, localRpm, availableTorque, localInertia * alphaRad);
            }
        }

        // O(N) spanning-tree transmitted torque & unified shaft shear check (skip on the exact tick
        // of a topology rebuild to prevent single-tick transient spikes from shattering healthy shafts)
        if (shearEnabled && maxShaftTorque > 0.0 && n > 1 && !level.isClientSide && !rebuiltThisTick) {
            runShearAnalysis(nodeDemandRef, maxShaftTorque);
        }
    }

    private void runShearAnalysis(double[] nodeDemandRef, double maxShaftTorque) {
        List<TorqueShearAnalyzer.EdgeTorqueResult> results =
                TorqueShearAnalyzer.computeTreeEdgeTorques(indexedNodes.size(), spanningTreeEdges, nodeDemandRef, maxShaftTorque);

        int graceTicks = DynamicTorqueConfig.SERVER.shearGraceTicks.get();
        KineticBlockEntity toBreak = null;
        double worstRatio = 1.0;

        for (TorqueShearAnalyzer.EdgeTorqueResult res : results) {
            KineticBlockEntity be = indexedNodes.get(res.childIndex());
            if (be == null || be.isRemoved()) continue;

            if (be instanceof DynamicKineticBlockEntityAccess access) {
                access.cdt$setLastTransmittedTorquePNm((float) res.transmittedTorquePNm());
            }

            if (res.loadRatio() > 1.0) {
                int count = overloadTicks.getOrDefault(be, 0) + 1;
                overloadTicks.put(be, count);
                if (count >= graceTicks && res.loadRatio() > worstRatio) {
                    worstRatio = res.loadRatio();
                    toBreak = be;
                }
            } else {
                overloadTicks.remove(be);
                if (res.loadRatio() >= 0.85 && level instanceof ServerLevel sl && sl.getGameTime() % 10 == 0) {
                    BlockPos pos = be.getBlockPos();
                    sl.sendParticles(ParticleTypes.SMOKE, pos.getX() + 0.5, pos.getY() + 0.5, pos.getZ() + 0.5, 2, 0.2, 0.2, 0.2, 0.01);
                    sl.playSound(null, pos, SoundEvents.WOOD_HIT, SoundSource.BLOCKS, 0.35f, 0.6f);
                }
            }
        }

        if (toBreak != null) {
            BlockPos pos = toBreak.getBlockPos();
            overloadTicks.remove(toBreak);
            if (level instanceof ServerLevel sl) {
                sl.playSound(null, pos, SoundEvents.ITEM_BREAK, SoundSource.BLOCKS, 1.0f, 0.7f);
                sl.sendParticles(ParticleTypes.CRIT, pos.getX() + 0.5, pos.getY() + 0.5, pos.getZ() + 0.5, 10, 0.3, 0.3, 0.3, 0.1);
            }
            level.destroyBlock(pos, true);
        }
    }
}
