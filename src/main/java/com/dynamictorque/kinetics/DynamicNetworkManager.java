package com.dynamictorque.kinetics;

import com.dynamictorque.config.DynamicTorqueConfig;
import com.dynamictorque.physics.GeneratorTorqueCurve;
import com.dynamictorque.physics.RotationalSolver;
import com.dynamictorque.physics.RotationalUnits;
import com.dynamictorque.physics.TorqueShearAnalyzer;
import com.simibubi.create.content.kinetics.KineticNetwork;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import net.minecraft.server.level.ServerLevel;
import net.minecraft.world.level.Level;

import java.util.*;
import java.util.concurrent.atomic.AtomicLong;

/**
 * Manages all DynamicKineticNetworks per Level (including Sable SubLevels!) and active slipping vanilla Clutches.
 * Uses WeakHashMap<Level, ...> so unloaded worlds and removed Sable SubLevels are garbage-collected cleanly.
 */
public final class DynamicNetworkManager {
    private static final WeakHashMap<Level, Map<Long, DynamicKineticNetwork>> NETWORKS = new WeakHashMap<>();
    private static final WeakHashMap<Level, Set<KineticBlockEntity>> ANALOG_CLUTCHES = new WeakHashMap<>();
    private static final AtomicLong COASTING_ID_SEQ = new AtomicLong(-1000L);

    private DynamicNetworkManager() {
    }

    public static Map<Long, DynamicKineticNetwork> getNetworksForLevel(Level level) {
        synchronized (NETWORKS) {
            return NETWORKS.computeIfAbsent(level, k -> new java.util.concurrent.ConcurrentHashMap<>());
        }
    }

    public static void clearLevel(Level level) {
        synchronized (NETWORKS) {
            NETWORKS.remove(level);
        }
        synchronized (ANALOG_CLUTCHES) {
            ANALOG_CLUTCHES.remove(level);
        }
    }

    public static void registerAnalogClutch(KineticBlockEntity clutch) {
        if (clutch == null || !(clutch instanceof AnalogClutchAccess) || clutch.getLevel() == null || clutch.getLevel().isClientSide) {
            return;
        }
        synchronized (ANALOG_CLUTCHES) {
            ANALOG_CLUTCHES.computeIfAbsent(clutch.getLevel(), k -> Collections.newSetFromMap(new IdentityHashMap<>())).add(clutch);
        }
    }

    public static void unregisterAnalogClutch(KineticBlockEntity clutch) {
        if (clutch == null || clutch.getLevel() == null) {
            return;
        }
        synchronized (ANALOG_CLUTCHES) {
            Set<KineticBlockEntity> set = ANALOG_CLUTCHES.get(clutch.getLevel());
            if (set != null) {
                set.remove(clutch);
            }
        }
    }

    public static DynamicKineticNetwork getOrCreateForCreateNetwork(Level level, KineticNetwork createNet) {
        if (level == null || createNet == null || createNet.id == null) {
            return null;
        }
        Map<Long, DynamicKineticNetwork> map = getNetworksForLevel(level);
        DynamicKineticNetwork existing = map.get(createNet.id);
        if (existing != null) {
            existing.setCreateNetwork(createNet);
            return existing;
        }

        // Start with 0.0 RPM and let the first rebuildTopologyBfs() project each member's real speed
        // through its exact BFS gear ratio (never mixing opposite-sign speeds across gearboxes/cogs!).
        DynamicKineticNetwork created = new DynamicKineticNetwork(createNet.id, level, createNet, 0.0);
        map.put(createNet.id, created);
        return created;
    }

    public static void onCreateNetworkChanged(Level level, KineticNetwork createNet) {
        if (level == null || level.isClientSide || createNet == null || createNet.id == null) {
            return;
        }
        if (createNet.members.isEmpty()) {
            getNetworksForLevel(level).remove(createNet.id);
            return;
        }
        DynamicKineticNetwork dyn = getOrCreateForCreateNetwork(level, createNet);
        if (dyn != null) {
            dyn.markTopologyDirty();
        }
    }

    /**
     * Marks any DynamicKineticNetwork owning the block at {@code pos} or its 6 immediate neighbors
     * as topology-dirty so opening/closing a Clutch or breaking a shaft immediately splits/merges branches.
     */
    public static void markAdjacentNetworksDirty(Level level, net.minecraft.core.BlockPos pos) {
        if (level == null || level.isClientSide || pos == null) {
            return;
        }
        if (level.getBlockEntity(pos) instanceof KineticBlockEntity center) {
            DynamicKineticNetwork net = findNetworkOf(level, center);
            if (net != null) net.markTopologyDirty();
        }
        for (net.minecraft.core.Direction dir : net.minecraft.core.Direction.values()) {
            if (level.getBlockEntity(pos.relative(dir)) instanceof KineticBlockEntity nb) {
                DynamicKineticNetwork net = findNetworkOf(level, nb);
                if (net != null) net.markTopologyDirty();
            }
        }
    }

    /**
     * Spawns an autonomous coasting DynamicKineticNetwork for a branch that lost its generator
     * (e.g. Clutch disengaged a spinning flywheel), restoring its exact pre-detach speeds!
     */
    public static void createCoastingNetworkWithSpeeds(Level level, Map<KineticBlockEntity, Float> savedSpeeds) {
        if (level == null || level.isClientSide || savedSpeeds.isEmpty()) {
            return;
        }
        double stopThreshold = DynamicTorqueConfig.SERVER.stopThresholdRpm.get();
        KineticBlockEntity anchor = null;
        double anchorRpm = 0.0;
        for (Map.Entry<KineticBlockEntity, Float> e : savedSpeeds.entrySet()) {
            KineticBlockEntity be = e.getKey();
            float spd = e.getValue() != null ? e.getValue() : 0.0f;
            if (be != null && !be.isRemoved() && Math.abs(spd) > stopThreshold) {
                anchor = be;
                anchorRpm = spd;
                break;
            }
        }
        if (anchor == null) {
            return;
        }
        long id = COASTING_ID_SEQ.decrementAndGet();
        DynamicKineticNetwork coast = new DynamicKineticNetwork(id, level, null, anchorRpm);
        coast.setInitialAnchor(anchor);
        for (Map.Entry<KineticBlockEntity, Float> e : savedSpeeds.entrySet()) {
            KineticBlockEntity be = e.getKey();
            float spd = e.getValue() != null ? e.getValue() : 0.0f;
            if (be != null && !be.isRemoved()) {
                double ratio = Math.abs(anchorRpm) > 1e-4 ? (spd / anchorRpm) : 1.0;
                if (Math.abs(ratio) < 1e-4) ratio = 1.0;
                if (be instanceof DynamicKineticBlockEntityAccess access) {
                    access.cdt$setDynamicSpeed(spd);
                }
                coast.addMember(be, ratio);
            }
        }
        getNetworksForLevel(level).put(id, coast);
    }

    public static void createCoastingNetwork(Level level, Collection<KineticBlockEntity> coastingMembers) {
        Map<KineticBlockEntity, Float> map = new IdentityHashMap<>();
        for (KineticBlockEntity be : coastingMembers) {
            if (be != null && !be.isRemoved()) {
                map.put(be, be.getSpeed());
            }
        }
        createCoastingNetworkWithSpeeds(level, map);
    }

    /**
     * Checks whether a KineticBlockEntity is currently actively owned and ticked by a live DynamicKineticNetwork.
     */
    public static boolean isBlockActivelyManaged(Level level, KineticBlockEntity be) {
        if (level == null || be == null || be.isRemoved()) {
            return false;
        }
        DynamicKineticNetwork net = findNetworkOf(level, be);
        return net != null && net.getMembersView().contains(be);
    }

    /**
     * Finds the dynamic network currently owning a given KineticBlockEntity (either Create-backed or coasting).
     */
    public static DynamicKineticNetwork findNetworkOf(Level level, KineticBlockEntity be) {
        if (level == null || be == null) {
            return null;
        }
        Map<Long, DynamicKineticNetwork> map = getNetworksForLevel(level);
        if (be.network != null) {
            DynamicKineticNetwork byId = map.get(be.network);
            if (byId != null) return byId;
        }
        if (be instanceof DynamicKineticBlockEntityAccess access) {
            long dynId = access.cdt$getDynamicNetworkId();
            if (dynId != 0L) {
                DynamicKineticNetwork byDynId = map.get(dynId);
                if (byDynId != null) return byDynId;
            }
        }
        return null;
    }

    /**
     * Checks whether connecting a newly placed block (or locked clutch) to neighboring kinetic blocks
     * violates the two-running-networks mismatch rule.
     * Properly projects each neighbor's speed through its gear ratio into the junction!
     * Stopped unlocked networks ALWAYS return ALLOW_MERGE!
     */
    public static TorqueShearAnalyzer.ConnectionVerdict checkJunctionCompatibility(
            Level level,
            KineticBlockEntity junction,
            List<KineticBlockEntity> connectedNeighbors
    ) {
        if (connectedNeighbors.size() < 2) {
            return TorqueShearAnalyzer.ConnectionVerdict.ALLOW_MERGE;
        }
        double stopThreshold = DynamicTorqueConfig.SERVER.stopThresholdRpm.get();
        double maxDiff = DynamicTorqueConfig.SERVER.maxConnectSpeedDiffRpm.get();

        Long firstNetId = null;
        double firstExpectedRpm = 0.0;
        boolean hasFirstRunning = false;

        for (KineticBlockEntity neighbor : connectedNeighbors) {
            if (neighbor == null || neighbor.isRemoved()) continue;

            float stepMod = com.dynamictorque.mixin.RotationPropagatorAccessor.invokeGetRotationSpeedModifier(neighbor, junction);
            if (Math.abs(stepMod) < 1e-5f) {
                continue; // Open clutch / non-transmitting face
            }

            long netId = neighbor.network != null
                    ? neighbor.network
                    : (neighbor instanceof DynamicKineticBlockEntityAccess a ? a.cdt$getDynamicNetworkId() : 0L);

            double projectedJunctionRpm = neighbor.getSpeed() * stepMod;
            if (Math.abs(projectedJunctionRpm) <= stopThreshold) {
                continue; // Stopped neighbor is ALWAYS allowed to merge!
            }
            if (!hasFirstRunning) {
                firstNetId = netId;
                firstExpectedRpm = projectedJunctionRpm;
                hasFirstRunning = true;
            } else if (netId == 0L || firstNetId == 0L || !Objects.equals(firstNetId, netId)) {
                TorqueShearAnalyzer.ConnectionVerdict verdict = TorqueShearAnalyzer.evaluateConnection(
                        firstExpectedRpm,
                        projectedJunctionRpm,
                        stopThreshold,
                        maxDiff,
                        false
                );
                if (verdict != TorqueShearAnalyzer.ConnectionVerdict.ALLOW_MERGE) {
                    return verdict;
                }
            }
        }
        return TorqueShearAnalyzer.ConnectionVerdict.ALLOW_MERGE;
    }

    /**
     * Called right after a KineticBlockEntity is placed/added in the world (or a Clutch locks at signal 0):
     * - Discovers ALL adjacent DynamicKineticNetworks (both real Create-backed and passive/coasting!).
     * - If 2+ networks meet spinning in the same direction (or stopped), cleanly MERGES them into a single
     *   unified network with energy-conserving speed equalization (no disconnected shafts, no false shattering!).
     * - If 1 network meets newly placed stationary blocks, attaches them seamlessly preserving total energy.
     */
    public static void onBlockAddedToWorld(Level level, KineticBlockEntity addedTE) {
        if (level == null || level.isClientSide || addedTE == null || addedTE.isRemoved()) {
            return;
        }
        if (addedTE instanceof AnalogClutchAccess clutch && !clutch.cdt$isRigidlyLocked()) {
            return;
        }
        List<KineticBlockEntity> neighbours = com.dynamictorque.mixin.RotationPropagatorAccessor.invokeGetConnectedNeighbours(addedTE);
        if (neighbours == null || neighbours.isEmpty()) {
            return;
        }

        // Collect ALL distinct adjacent DynamicKineticNetworks across transmitting faces,
        // along with each network's projected speed & inertia at the junction (addedTE).
        Map<DynamicKineticNetwork, KineticBlockEntity> adjacentNets = new LinkedHashMap<>();
        Map<DynamicKineticNetwork, Double> junctionModByNet = new IdentityHashMap<>();

        DynamicKineticNetwork ownNet = findNetworkOf(level, addedTE);
        if (ownNet != null) {
            adjacentNets.put(ownNet, addedTE);
            junctionModByNet.put(ownNet, 1.0);
        }

        for (KineticBlockEntity n : neighbours) {
            if (n == null || n.isRemoved()) continue;
            if (n instanceof AnalogClutchAccess clutch && !clutch.cdt$isRigidlyLocked()) continue;
            float mod = com.dynamictorque.mixin.RotationPropagatorAccessor.invokeGetRotationSpeedModifier(n, addedTE);
            if (Math.abs(mod) < 1e-5f) continue;
            DynamicKineticNetwork candidate = findNetworkOf(level, n);
            if (candidate != null && !adjacentNets.containsKey(candidate)) {
                adjacentNets.put(candidate, n);
                junctionModByNet.put(candidate, (double) mod);
            }
        }

        if (adjacentNets.isEmpty()) {
            return;
        }

        // Case 1: TWO OR MORE distinct networks are bridged by addedTE -> UNIFY them into one master network!
        if (adjacentNets.size() >= 2) {
            mergeNetworksAtJunction(level, addedTE, adjacentNets, junctionModByNet);
            return;
        }

        // Case 2: Single adjacent network -> attach addedTE and any newly connected stopped blocks cleanly!
        DynamicKineticNetwork targetNet = adjacentNets.keySet().iterator().next();
        if (targetNet.isCoastingOnly()) {
            double oldInertia = targetNet.getEffectiveInertia();
            double oldRpm = targetNet.getBaseRpm();
            double addedInertia = 0.0;

            Set<KineticBlockEntity> toAttach = Collections.newSetFromMap(new IdentityHashMap<>());
            ArrayDeque<KineticBlockEntity> queue = new ArrayDeque<>();
            toAttach.add(addedTE);
            queue.add(addedTE);
            while (!queue.isEmpty() && toAttach.size() < 256) {
                KineticBlockEntity cur = queue.poll();
                if (!targetNet.getMembersView().contains(cur)) {
                    targetNet.addMember(cur, 1.0);
                    addedInertia += InertiaRegistry.getInertiaKpgM2(cur);
                }
                List<KineticBlockEntity> adj = com.dynamictorque.mixin.RotationPropagatorAccessor.invokeGetConnectedNeighbours(cur);
                if (adj == null) continue;
                for (KineticBlockEntity nb : adj) {
                    if (nb == null || nb.isRemoved() || toAttach.contains(nb)) continue;
                    if (nb instanceof AnalogClutchAccess clutch && !clutch.cdt$isRigidlyLocked()) continue;
                    float mod = com.dynamictorque.mixin.RotationPropagatorAccessor.invokeGetRotationSpeedModifier(cur, nb);
                    if (Math.abs(mod) < 1e-5f) continue;
                    if (targetNet.getMembersView().contains(nb)) {
                        if (cur.source == null) {
                            cur.source = nb.getBlockPos();
                        }
                        continue;
                    }
                    if (nb.network == null && findNetworkOf(level, nb) == null) {
                        nb.source = cur.getBlockPos();
                        toAttach.add(nb);
                        queue.add(nb);
                    }
                }
            }
            if (addedInertia > 0.0 && oldInertia > 0.0) {
                targetNet.setBaseRpm(RotationalSolver.computeEnergyConservingMergedRpm(oldInertia, oldRpm, addedInertia, 0.0));
            }
            targetNet.markTopologyDirty();
        } else {
            // Real Create KineticNetwork: ensure addedTE (and any stopped blocks behind it) join Create's network!
            if (targetNet.getCreateNetwork() != null) {
                attachUnattachedBranchToCreateNetwork(level, targetNet, addedTE, neighbours);
            }
            targetNet.markTopologyDirty();
        }
    }

    /**
     * Merges 2+ distinct DynamicKineticNetworks bridged at {@code junction} into ONE unified network,
     * computing the exact energy-conserving equalized speed at the junction!
     */
    private static void mergeNetworksAtJunction(
            Level level,
            KineticBlockEntity junction,
            Map<DynamicKineticNetwork, KineticBlockEntity> adjacentNets,
            Map<DynamicKineticNetwork, Double> junctionModByNet
    ) {
        double stopThreshold = DynamicTorqueConfig.SERVER.stopThresholdRpm.get();

        // Pick master network: prefer a real Create-backed network (and among those, the largest one)
        DynamicKineticNetwork master = null;
        for (DynamicKineticNetwork net : adjacentNets.keySet()) {
            if (master == null) {
                master = net;
            } else {
                boolean netIsReal = net.getCreateNetwork() != null;
                boolean masterIsReal = master.getCreateNetwork() != null;
                if (netIsReal && !masterIsReal) {
                    master = net;
                } else if (netIsReal == masterIsReal && net.getMembersView().size() > master.getMembersView().size()) {
                    master = net;
                }
            }
        }
        if (master == null) {
            return;
        }

        // Accumulate total rotational kinetic energy (sum I_j * omega_j^2) and total inertia (sum I_j) at the junction!
        double totalJunctionInertia = InertiaRegistry.getInertiaKpgM2(junction);
        double totalEnergyNum = 0.0;
        double dominantSign = 0.0;
        double maxWeightedSpeed = 0.0;

        for (Map.Entry<DynamicKineticNetwork, KineticBlockEntity> e : adjacentNets.entrySet()) {
            DynamicKineticNetwork net = e.getKey();
            KineticBlockEntity contactNode = e.getValue();
            double modToJunction = junctionModByNet.getOrDefault(net, 1.0);
            if (Math.abs(modToJunction) < 1e-6) continue;

            double contactRatio = net.getGearRatio(contactNode);
            double totalRatioToJunction = contactRatio * modToJunction;
            if (Math.abs(totalRatioToJunction) < 1e-6) totalRatioToJunction = 1.0;

            double junctionRpm = net.getBaseRpm() * totalRatioToJunction;
            double junctionInertia = net.getEffectiveInertia() / (totalRatioToJunction * totalRatioToJunction);

            // Guard against opposite-direction running networks
            if (Math.abs(junctionRpm) > stopThreshold && dominantSign != 0.0 && (junctionRpm * dominantSign) < 0.0) {
                return;
            }

            totalJunctionInertia += junctionInertia;
            totalEnergyNum += junctionInertia * junctionRpm * junctionRpm;

            double weight = junctionInertia * Math.abs(junctionRpm);
            if (Math.abs(junctionRpm) > stopThreshold && weight >= maxWeightedSpeed) {
                maxWeightedSpeed = weight;
                dominantSign = Math.signum(junctionRpm);
            }
        }

        double mergedJunctionRpm = (totalJunctionInertia > 1e-6 && dominantSign != 0.0)
                ? dominantSign * Math.sqrt(Math.max(0.0, totalEnergyNum / totalJunctionInertia))
                : 0.0;

        Map<Long, DynamicKineticNetwork> levelMap = getNetworksForLevel(level);
        KineticNetwork masterCreateNet = master.getCreateNetwork();

        // Ensure junction itself is in master
        KineticBlockEntity masterContact = adjacentNets.get(master);
        if (junction.source == null && masterContact != null && masterContact != junction) {
            junction.source = masterContact.getBlockPos();
        }
        if (masterCreateNet != null) {
            if (!Objects.equals(junction.network, masterCreateNet.id)) {
                junction.setNetwork(masterCreateNet.id);
                masterCreateNet.add(junction);
            } else if (!masterCreateNet.members.containsKey(junction)) {
                masterCreateNet.add(junction);
            }
        } else {
            master.addMember(junction, 1.0);
        }

        // Absorb every secondary network completely into master!
        for (DynamicKineticNetwork sec : adjacentNets.keySet()) {
            if (sec == master) continue;
            List<KineticBlockEntity> secMembers = new ArrayList<>(sec.getMembersView());
            KineticNetwork secCreateNet = sec.getCreateNetwork();

            for (KineticBlockEntity m : secMembers) {
                if (m == null || m.isRemoved()) continue;
                if (secCreateNet != null && secCreateNet != masterCreateNet) {
                    secCreateNet.remove(m);
                }
                if (masterCreateNet != null) {
                    m.setNetwork(masterCreateNet.id);
                    if (m.source == null) {
                        m.source = junction.getBlockPos();
                    }
                    masterCreateNet.add(m);
                } else {
                    m.setNetwork(null);
                    if (m.source == null) {
                        m.source = junction.getBlockPos();
                    }
                    master.addMember(m, 1.0);
                }
                if (m instanceof DynamicKineticBlockEntityAccess access) {
                    access.cdt$setDynamicNetworkId(master.getId());
                }
            }
            levelMap.remove(sec.getId());
        }

        // Rebuild unified topology & apply the exact energy-conserving equalized speed immediately!
        master.markTopologyDirty();
        master.refreshMembersAndTopologyIfNeeded();
        double junctionRatioInMaster = master.getGearRatio(junction);
        if (Math.abs(junctionRatioInMaster) < 1e-6) {
            junctionRatioInMaster = 1.0;
        }
        double mergedBaseRpm = mergedJunctionRpm / junctionRatioInMaster;
        master.setBaseRpm(mergedBaseRpm);
        for (KineticBlockEntity m : master.getMembersView()) {
            if (m instanceof DynamicKineticBlockEntityAccess access) {
                double r = master.getGearRatio(m);
                double localRpm = mergedBaseRpm * r;
                access.cdt$setDynamicNetworkId(master.getId());
                access.cdt$setDynamicGearRatio((float) r);
                access.cdt$setNetworkBaseRpm((float) mergedBaseRpm);
                access.cdt$setDynamicSpeed((float) localRpm);
                access.cdt$forceSyncToVanillaClients();
            }
        }
    }

    /**
     * Merges two touching DynamicKineticNetworks discovered during periodic neighbor scan.
     */
    public static void mergeTwoTouchingNetworks(
            Level level,
            DynamicKineticNetwork netA,
            DynamicKineticNetwork netB,
            KineticBlockEntity nodeA,
            KineticBlockEntity nodeB,
            float modAtoB
    ) {
        if (level == null || level.isClientSide || netA == null || netB == null || netA == netB) {
            return;
        }
        Map<DynamicKineticNetwork, KineticBlockEntity> adj = new LinkedHashMap<>();
        Map<DynamicKineticNetwork, Double> mods = new IdentityHashMap<>();
        adj.put(netA, nodeA);
        mods.put(netA, (double) modAtoB);
        adj.put(netB, nodeB);
        mods.put(netB, 1.0);
        mergeNetworksAtJunction(level, nodeB, adj, mods);
    }

    private static void attachUnattachedBranchToCreateNetwork(
            Level level,
            DynamicKineticNetwork targetNet,
            KineticBlockEntity addedTE,
            List<KineticBlockEntity> neighbours
    ) {
        KineticNetwork createNet = targetNet.getCreateNetwork();
        if (createNet == null) return;

        double oldInertia = targetNet.getEffectiveInertia();
        double oldRpm = targetNet.getBaseRpm();
        double addedInertia = 0.0;

        if (addedTE.network == null) {
            for (KineticBlockEntity n : neighbours) {
                if (n != null && !n.isRemoved() && Objects.equals(n.network, createNet.id)) {
                    float mod = com.dynamictorque.mixin.RotationPropagatorAccessor.invokeGetRotationSpeedModifier(n, addedTE);
                    if (Math.abs(mod) > 1e-5f) {
                        addedTE.source = n.getBlockPos();
                        addedTE.setNetwork(createNet.id);
                        createNet.add(addedTE);
                        addedInertia += InertiaRegistry.getInertiaKpgM2(addedTE);
                        break;
                    }
                }
            }
        } else if (!createNet.members.containsKey(addedTE)) {
            createNet.add(addedTE);
        }

        // Also BFS-attach any stopped unattached blocks behind addedTE (e.g. a stopped branch connected via shaft!)
        Set<KineticBlockEntity> visited = Collections.newSetFromMap(new IdentityHashMap<>());
        ArrayDeque<KineticBlockEntity> queue = new ArrayDeque<>();
        visited.add(addedTE);
        queue.add(addedTE);
        while (!queue.isEmpty() && visited.size() < 256) {
            KineticBlockEntity cur = queue.poll();
            List<KineticBlockEntity> adj = com.dynamictorque.mixin.RotationPropagatorAccessor.invokeGetConnectedNeighbours(cur);
            if (adj == null) continue;
            for (KineticBlockEntity nb : adj) {
                if (nb == null || nb.isRemoved() || visited.contains(nb)) continue;
                if (nb instanceof AnalogClutchAccess clutch && !clutch.cdt$isRigidlyLocked()) continue;
                float mod = com.dynamictorque.mixin.RotationPropagatorAccessor.invokeGetRotationSpeedModifier(cur, nb);
                if (Math.abs(mod) < 1e-5f) continue;
                if (nb.network == null && findNetworkOf(level, nb) == null) {
                    nb.source = cur.getBlockPos();
                    nb.setNetwork(createNet.id);
                    createNet.add(nb);
                    addedInertia += InertiaRegistry.getInertiaKpgM2(nb);
                    visited.add(nb);
                    queue.add(nb);
                }
            }
        }

        if (addedInertia > 0.0 && oldInertia > 0.0) {
            targetNet.setBaseRpm(RotationalSolver.computeEnergyConservingMergedRpm(oldInertia, oldRpm, addedInertia, 0.0));
        }
    }

    /**
     * Advances all DynamicKineticNetworks and slipping vanilla Clutches in the given ServerLevel by 1 tick.
     */
    public static void tickServerLevel(ServerLevel level) {
        if (!DynamicTorqueConfig.SERVER.enabled.get()) {
            return;
        }
        Map<Long, DynamicKineticNetwork> map = getNetworksForLevel(level);

        // 1. FIRST wake spinning/twisted SwivelBearings AND collect active slipping Clutches
        //    so passive generator-less sides are created, registered, and protected from coasting-stop
        //    pruning BEFORE stepping!
        List<RotationalSolver.ClutchLink> clutchLinks = new ArrayList<>();
        List<AnalogClutchAccess> activeClutches = new ArrayList<>();
        Set<DynamicKineticNetwork> protectedFromPrune = Collections.newSetFromMap(new IdentityHashMap<>());

        com.dynamictorque.compat.aeronautics.AeronauticsCompat.wakeSpinningSwivelBearings(level, protectedFromPrune);

        synchronized (ANALOG_CLUTCHES) {
            Set<KineticBlockEntity> clutches = ANALOG_CLUTCHES.get(level);
            if (clutches != null && !clutches.isEmpty()) {
                clutches.removeIf(c -> c == null || c.isRemoved() || c.getLevel() != level);
                for (KineticBlockEntity clutchBe : clutches) {
                    if (clutchBe instanceof AnalogClutchAccess clutch) {
                        RotationalSolver.ClutchLink link = clutch.cdt$buildSolverLink(level, protectedFromPrune);
                        if (link != null) {
                            clutchLinks.add(link);
                            activeClutches.add(clutch);
                        }
                    }
                }
            }
        }

        if (map.isEmpty()) {
            return;
        }

        // 2. Refresh members & topology, prune dead/stopped coasting networks (except those coupled by a Clutch or SwivelBearing!)
        List<DynamicKineticNetwork> activeNetworks = new ArrayList<>(map.size());
        Iterator<Map.Entry<Long, DynamicKineticNetwork>> it = map.entrySet().iterator();
        double stopThreshold = DynamicTorqueConfig.SERVER.stopThresholdRpm.get();

        boolean segmentedMode = DynamicTorqueConfig.SERVER.useSegmentedDrivetrainSolver.get();

        while (it.hasNext()) {
            DynamicKineticNetwork dyn = it.next().getValue();
            dyn.refreshMembersAndTopologyIfNeeded();
            if (dyn.isEmpty()) {
                it.remove();
                continue;
            }
            boolean keepAlive = protectedFromPrune.contains(dyn);
            if (dyn.isCoastingOnly() && !keepAlive && Math.abs(dyn.getBaseRpm()) <= stopThreshold) {
                // Coasting network has come to a complete stop — force-sync 0 RPM to vanilla clients!
                for (KineticBlockEntity be : dyn.getMembersView()) {
                    if (be instanceof DynamicKineticBlockEntityAccess access) {
                        access.cdt$setDynamicSpeed(0.0f);
                        access.cdt$setDynamicAccelRpmPerSec(0.0f);
                        access.cdt$setDynamicNetworkId(0L);
                        access.cdt$setInertiaAnchor(false);
                        access.cdt$forceSyncToVanillaClients();
                    } else {
                        be.sendData();
                    }
                    be.source = null;
                }
                it.remove();
                continue;
            }
            if (segmentedMode) {
                dyn.prepareSegmentsForSolverStep();
            } else {
                dyn.prepareForSolverStep();
            }
            activeNetworks.add(dyn);
        }

        if (activeNetworks.isEmpty()) {
            return;
        }

        GeneratorTorqueCurve curve = DynamicTorqueConfig.createTorqueCurve();
        RotationalSolver.SolverConfig solverConfig = DynamicTorqueConfig.createSolverConfig();

        if (segmentedMode) {
            // 3A. Experimental Segmented Drivetrain mode: 1:1 physical segments coupled ONLY at reducers & clutches!
            List<com.dynamictorque.physics.SegmentedDrivetrainSolver.SegmentState> allSegments = new ArrayList<>();
            List<com.dynamictorque.physics.SegmentedDrivetrainSolver.ReducerLink> allReducers = new ArrayList<>();
            for (DynamicKineticNetwork dyn : activeNetworks) {
                allSegments.addAll(dyn.getSegmentsView());
                allReducers.addAll(dyn.getReducerLinksView());
            }
            com.dynamictorque.physics.SegmentedDrivetrainSolver.stepCoupledSegments(
                    allSegments, allReducers, clutchLinks, curve, solverConfig, RotationalUnits.TICK_DT_SECONDS
            );

            // 4. Write clutch diagnostics back to ClutchBlockEntities
            for (int i = 0; i < activeClutches.size(); i++) {
                activeClutches.get(i).cdt$recordSolverDiagnostics(clutchLinks.get(i));
            }

            // 5. Apply solved segment states back to all KineticBlockEntities & sync clients
            for (DynamicKineticNetwork dyn : activeNetworks) {
                dyn.applySolvedSegmentsAndSyncClients(curve);
            }
        } else {
            // 3B. Classic monolithic rigid-network solver (exact analytical I_eff = sum I_i * r_i^2)
            List<RotationalSolver.NetworkState> states = new ArrayList<>(activeNetworks.size());
            for (DynamicKineticNetwork dyn : activeNetworks) {
                states.add(dyn.getSolverState());
            }
            RotationalSolver.stepCoupled(states, clutchLinks, curve, solverConfig, RotationalUnits.TICK_DT_SECONDS);

            // 4. Write clutch diagnostics back to ClutchBlockEntities
            for (int i = 0; i < activeClutches.size(); i++) {
                activeClutches.get(i).cdt$recordSolverDiagnostics(clutchLinks.get(i));
            }

            // 5. Apply solved speeds back to all KineticBlockEntities & send throttled vanilla BlockEntity updates
            for (DynamicKineticNetwork dyn : activeNetworks) {
                dyn.applySolvedStateAndSyncClients(curve);
            }
        }
    }
}
