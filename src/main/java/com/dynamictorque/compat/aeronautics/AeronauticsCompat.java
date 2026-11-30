package com.dynamictorque.compat.aeronautics;

import com.dynamictorque.CreateDynamicTorque;
import com.dynamictorque.config.DynamicTorqueConfig;
import com.dynamictorque.kinetics.DynamicKineticNetwork;
import com.dynamictorque.kinetics.DynamicNetworkManager;
import com.dynamictorque.mixin.RotationPropagatorAccessor;
import com.dynamictorque.physics.RotationalSolver;
import com.dynamictorque.physics.RotationalUnits;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import dev.ryanhcode.sable.api.physics.handle.RigidBodyHandle;
import dev.ryanhcode.sable.api.physics.mass.MassData;
import net.minecraft.core.BlockPos;
import net.minecraft.core.Direction;
import net.minecraft.server.level.ServerLevel;
import net.minecraft.world.level.block.entity.BlockEntity;
import net.minecraft.world.level.block.state.BlockState;
import net.minecraft.world.level.block.state.properties.BlockStateProperties;
import org.joml.Matrix3dc;
import org.joml.Quaterniond;
import org.joml.Quaterniondc;
import org.joml.Vector3d;

import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.*;

/**
 * Compatibility bridge for Create: Aeronautics (Aeronautics, Simulated, Offroad) & Sable physics engine.
 * Integrates:
 * 1. Sable SubLevels: player tracking for network sync on moving ships/planes/contraptions, plus ticking.
 * 2. Simulated ExtraKinetics: distinguishes main BE (e.g. SwivelBearing central shaft) from ExtraKinetics
 *    sub-BE (SwivelBearingCogwheelBlockEntity / TorsionSpring$Output) sharing the same BlockPos!
 * 3. Swivel Bearing (Физический подшипник):
 *    - Central pass-through shaft (SwivelBearingBlockEntity <-> SwivelBearingPlateBlockEntity): passes rotation cleanly across SubLevels.
 *    - Side cogwheel (SwivelBearingCogwheelBlockEntity): reads real SubLevel inertia tensor (getMassTracker)
 *      AND real SubLevel angular velocity (latestAngularVelocity) along the bearing axis so physical forces
 *      rotating the contraption actively drive and load the kinetic network!
 * 4. Propeller & Gyroscopic Propeller Bearings (Aeronautics): blade inertia + aerodynamic drag torque ~ omega^2.
 * 5. Offroad Wheel Mount (Offroad): ground-traction load torque when tires contact terrain.
 * 6. Torsion Spring (Simulated): elastic restorative torque proportional to twist angle.
 */
public final class AeronauticsCompat {
    private static boolean initialized = false;

    // Sable SubLevelContainer & ServerSubLevel reflection handles
    private static Method getContainerMethod;
    private static Method getAllSubLevelsMethod;
    private static Method subLevelIsRemovedMethod;
    private static Method subLevelGetLevelMethod;
    private static Method serverSubLevelGetMassTrackerMethod;
    private static Field serverSubLevelLatestAngVelField;
    private static Class<?> serverSubLevelClassRef;
    private static Method rigidBodyHandleOfMethod;
    private static Method subLevelLogicalPoseMethod;
    private static Method poseOrientationMethod;

    // Simulated ExtraKinetics interfaces
    private static Class<?> extraKineticsInterface;
    private static Method extraKineticsGetMethod;
    private static Class<?> extraKineticsBEInterface;
    private static Method extraKineticsBEGetParentMethod;

    // SwivelBearingBlockEntity & SwivelBearingCogwheelBlockEntity
    private static Class<?> swivelClass;
    private static Class<?> swivelCogClass;
    private static Method swivelCogGetParent;
    private static Method swivelIsAssembled;
    private static Method swivelIsLocking;
    private static Method swivelGetAttachedSubLevel;
    private static Method swivelGetContainingSubLevel;
    private static Method swivelGetPlatePos;
    private static Field swivelCogField;
    private static Field swivelTargetAngleField;
    private static Field swivelLastTargetAngleField;

    // PropellerBearingBlockEntity
    private static Class<?> propellerClass;
    private static Field propSailPowerField;
    private static Method propIsActive;
    private static Method propGetAirflow;

    // WheelMountBlockEntity
    private static Class<?> wheelMountClass;
    private static Field wheelTouchingFrictionField;
    private static Field wheelLiftedUpField;

    // TorsionSpringBlockEntity
    private static Class<?> torsionClass;
    private static Method torsionGetAngle;

    // Track loaded SwivelBearings per ServerLevel so physical contraption spin can wake up passive kinetic networks!
    private static final WeakHashMap<ServerLevel, Set<KineticBlockEntity>> TRACKED_SWIVEL_COGS = new WeakHashMap<>();

    private AeronauticsCompat() {
    }

    public static void init() {
        if (initialized) {
            return;
        }
        initialized = true;

        try {
            Class<?> containerClass = Class.forName("dev.ryanhcode.sable.api.sublevel.SubLevelContainer");
            getContainerMethod = containerClass.getMethod("getContainer", ServerLevel.class);
            getAllSubLevelsMethod = containerClass.getMethod("getAllSubLevels");

            Class<?> subLevelClass = Class.forName("dev.ryanhcode.sable.sublevel.SubLevel");
            subLevelIsRemovedMethod = subLevelClass.getMethod("isRemoved");
            subLevelGetLevelMethod = subLevelClass.getMethod("getLevel");
            subLevelLogicalPoseMethod = subLevelClass.getMethod("logicalPose");

            Class<?> serverSubLevelClass = Class.forName("dev.ryanhcode.sable.sublevel.ServerSubLevel");
            serverSubLevelClassRef = serverSubLevelClass;
            serverSubLevelGetMassTrackerMethod = serverSubLevelClass.getMethod("getMassTracker");
            serverSubLevelLatestAngVelField = serverSubLevelClass.getField("latestAngularVelocity");
            rigidBodyHandleOfMethod = RigidBodyHandle.class.getMethod("of", serverSubLevelClass);
            CreateDynamicTorque.LOGGER.info("Hooked Sable SubLevelContainer & ServerSubLevel physics");
        } catch (Throwable ignored) {
            getContainerMethod = null;
        }

        try {
            extraKineticsInterface = Class.forName("dev.simulated_team.simulated.util.extra_kinetics.ExtraKinetics");
            extraKineticsGetMethod = extraKineticsInterface.getMethod("getExtraKinetics");
            extraKineticsBEInterface = Class.forName("dev.simulated_team.simulated.util.extra_kinetics.ExtraKinetics$ExtraKineticsBlockEntity");
            extraKineticsBEGetParentMethod = extraKineticsBEInterface.getMethod("getParentBlockEntity");
        } catch (Throwable ignored) {
            extraKineticsInterface = null;
            extraKineticsBEInterface = null;
            extraKineticsBEGetParentMethod = null;
        }

        try {
            swivelClass = Class.forName("dev.simulated_team.simulated.content.blocks.swivel_bearing.SwivelBearingBlockEntity");
            swivelCogClass = Class.forName("dev.simulated_team.simulated.content.blocks.swivel_bearing.SwivelBearingBlockEntity$SwivelBearingCogwheelBlockEntity");
            swivelCogGetParent = swivelCogClass.getMethod("getParentBlockEntity");
            swivelIsAssembled = swivelClass.getMethod("isAssembled");
            swivelIsLocking = swivelClass.getDeclaredMethod("isLocking");
            swivelIsLocking.setAccessible(true);
            swivelGetAttachedSubLevel = swivelClass.getDeclaredMethod("getAttachedSubLevel");
            swivelGetAttachedSubLevel.setAccessible(true);
            swivelGetContainingSubLevel = swivelClass.getDeclaredMethod("getContainingSubLevel");
            swivelGetContainingSubLevel.setAccessible(true);
            swivelGetPlatePos = swivelClass.getMethod("getPlatePos");
            swivelCogField = swivelClass.getDeclaredField("cogwheel");
            swivelCogField.setAccessible(true);
            swivelTargetAngleField = swivelClass.getDeclaredField("targetAngleDegrees");
            swivelTargetAngleField.setAccessible(true);
            swivelLastTargetAngleField = swivelClass.getDeclaredField("lastTargetAngleDegrees");
            swivelLastTargetAngleField.setAccessible(true);
            CreateDynamicTorque.LOGGER.info("Hooked Create: Aeronautics SwivelBearing & SwivelBearingCogwheel (angle+velocity)");
        } catch (Throwable ignored) {
            swivelClass = null;
            swivelCogClass = null;
        }

        try {
            propellerClass = Class.forName("dev.eriksonn.aeronautics.content.blocks.propeller.bearing.propeller_bearing.PropellerBearingBlockEntity");
            propSailPowerField = propellerClass.getField("totalSailPower");
            propIsActive = propellerClass.getMethod("isActive");
            propGetAirflow = propellerClass.getMethod("getAirflow");
            CreateDynamicTorque.LOGGER.info("Hooked Create: Aeronautics PropellerBearingBlockEntity");
        } catch (Throwable ignored) {
            propellerClass = null;
        }

        try {
            wheelMountClass = Class.forName("dev.ryanhcode.offroad.content.blocks.wheel_mount.WheelMountBlockEntity");
            wheelTouchingFrictionField = wheelMountClass.getDeclaredField("touchingFriction");
            wheelTouchingFrictionField.setAccessible(true);
            wheelLiftedUpField = wheelMountClass.getDeclaredField("liftedUp");
            wheelLiftedUpField.setAccessible(true);
            CreateDynamicTorque.LOGGER.info("Hooked Create: Offroad WheelMountBlockEntity");
        } catch (Throwable ignored) {
            wheelMountClass = null;
        }

        try {
            torsionClass = Class.forName("dev.simulated_team.simulated.content.blocks.torsion_spring.TorsionSpringBlockEntity");
            torsionGetAngle = torsionClass.getMethod("getAngle");
            CreateDynamicTorque.LOGGER.info("Hooked Create: Simulated TorsionSpringBlockEntity");
        } catch (Throwable ignored) {
            torsionClass = null;
        }
    }

    public static boolean isExtraKineticsBlockEntity(BlockEntity be) {
        if (!initialized) init();
        return extraKineticsBEInterface != null && be != null && extraKineticsBEInterface.isInstance(be);
    }

    public static boolean isSwivelBearingCogwheel(BlockEntity be) {
        if (!initialized) init();
        return swivelCogClass != null && be != null && swivelCogClass.isInstance(be);
    }

    public static KineticBlockEntity unwrapExtraKinetics(BlockEntity be) {
        if (!initialized) init();
        if (extraKineticsInterface != null && be != null && extraKineticsInterface.isInstance(be)) {
            try {
                Object extra = extraKineticsGetMethod.invoke(be);
                if (extra instanceof KineticBlockEntity kbe) {
                    return kbe;
                }
            } catch (Throwable ignored) {
            }
        }
        return null;
    }

    /**
     * Registers a SwivelBearing's side cogwheel when initialized so physical forces spinning an
     * assembled contraption can wake up and drive a generator-less kinetic network attached to the bearing!
     */
    public static void trackIfSwivelBearing(KineticBlockEntity be) {
        if (!initialized) init();
        if (be == null || !(be.getLevel() instanceof ServerLevel sl)) {
            return;
        }
        if (swivelClass != null && swivelClass.isInstance(be) && swivelCogField != null) {
            try {
                Object cogObj = swivelCogField.get(be);
                if (cogObj instanceof KineticBlockEntity cogBe) {
                    synchronized (TRACKED_SWIVEL_COGS) {
                        TRACKED_SWIVEL_COGS.computeIfAbsent(sl, k -> Collections.newSetFromMap(new IdentityHashMap<>())).add(cogBe);
                    }
                }
            } catch (Throwable ignored) {
            }
        } else if (swivelCogClass != null && swivelCogClass.isInstance(be)) {
            synchronized (TRACKED_SWIVEL_COGS) {
                TRACKED_SWIVEL_COGS.computeIfAbsent(sl, k -> Collections.newSetFromMap(new IdentityHashMap<>())).add(be);
            }
        }
    }

    /**
     * Returns the real world BlockEntity whose {@code sendData()} should be called to sync {@code be}
     * to vanilla clients. For Simulated ExtraKinetics sub-BEs (e.g. SwivelBearingCogwheelBlockEntity),
     * this returns the owning parent BlockEntity; for all normal Create blocks, returns {@code be}.
     */
    public static KineticBlockEntity getSyncTarget(KineticBlockEntity be) {
        if (!initialized) init();
        if (extraKineticsBEInterface != null && extraKineticsBEGetParentMethod != null
                && be != null && extraKineticsBEInterface.isInstance(be)) {
            try {
                Object parent = extraKineticsBEGetParentMethod.invoke(be);
                if (parent instanceof KineticBlockEntity kbe && !kbe.isRemoved()) {
                    return kbe;
                }
            } catch (Throwable ignored) {
            }
        }
        return be;
    }

    /**
     * Ticks any distinct Sable SubLevel server worlds.
     */
    public static void tickSubLevels(ServerLevel parentLevel) {
        if (!DynamicTorqueConfig.SERVER.enableAeronauticsIntegration.get()) {
            return;
        }
        if (!initialized) init();

        if (getContainerMethod == null) {
            return;
        }
        try {
            Object container = getContainerMethod.invoke(null, parentLevel);
            if (container == null) {
                return;
            }
            Object subs = getAllSubLevelsMethod.invoke(container);
            if (subs instanceof Collection<?> col) {
                for (Object sub : col) {
                    if (sub == null) continue;
                    boolean removed = (Boolean) subLevelIsRemovedMethod.invoke(sub);
                    if (removed) continue;
                    Object subLevelObj = subLevelGetLevelMethod.invoke(sub);
                    if (subLevelObj instanceof ServerLevel sl && sl != parentLevel) {
                        DynamicNetworkManager.tickServerLevel(sl);
                    }
                }
            }
        } catch (Throwable ignored) {
        }
    }

    /**
     * Wakes up generator-less kinetic networks attached to physically spinning or twisted SwivelBearings
     * BEFORE DynamicNetworkManager prunes stopped coasting networks, and marks actively coupled networks
     * so they are not pruned while being accelerated from 0 RPM (e.g. by the Creative Physics Wand!).
     */
    public static void wakeSpinningSwivelBearings(ServerLevel level, Set<DynamicKineticNetwork> activeCoupledOut) {
        if (!DynamicTorqueConfig.SERVER.enableAeronauticsIntegration.get()) {
            return;
        }
        if (!initialized) init();
        if (swivelCogClass == null) {
            return;
        }
        List<KineticBlockEntity> cogs;
        synchronized (TRACKED_SWIVEL_COGS) {
            Set<KineticBlockEntity> set = TRACKED_SWIVEL_COGS.get(level);
            if (set == null || set.isEmpty()) {
                return;
            }
            set.removeIf(c -> c == null || c.isRemoved() || c.getLevel() != level);
            cogs = new ArrayList<>(set);
        }

        for (KineticBlockEntity cog : cogs) {
            try {
                Object parentObj = swivelCogGetParent.invoke(cog);
                if (!(parentObj instanceof KineticBlockEntity parent) || parent.isRemoved()) continue;
                if (!(Boolean) swivelIsAssembled.invoke(parent)) continue;
                if (swivelIsLocking != null && !(Boolean) swivelIsLocking.invoke(parent)) continue;

                double physOmegaRad = readBearingRelativeOmegaRad(parent);
                double angleErrDeg = readSwivelAngleErrorCogDeg(parent);
                // Wake up passive kinetic branch whenever the contraption is EITHER spinning
                // OR being twisted against the locked servo (e.g. pulled by Creative Physics Wand!)
                if (Math.abs(physOmegaRad) < 0.03 && Math.abs(angleErrDeg) < 0.5) continue;

                DynamicKineticNetwork net = DynamicNetworkManager.findNetworkOf(level, cog);
                if (net == null) {
                    Set<KineticBlockEntity> branch = Collections.newSetFromMap(new IdentityHashMap<>());
                    ArrayDeque<KineticBlockEntity> queue = new ArrayDeque<>();
                    branch.add(cog);
                    queue.add(cog);
                    while (!queue.isEmpty() && branch.size() < 256) {
                        KineticBlockEntity cur = queue.poll();
                        List<KineticBlockEntity> nbs = RotationPropagatorAccessor.invokeGetConnectedNeighbours(cur);
                        if (nbs == null) continue;
                        for (KineticBlockEntity nb : nbs) {
                            if (nb == null || nb.isRemoved() || nb == parent) continue;
                            if (nb instanceof com.dynamictorque.kinetics.AnalogClutchAccess clutch && !clutch.cdt$isRigidlyLocked()) continue;
                            float mod = RotationPropagatorAccessor.invokeGetRotationSpeedModifier(cur, nb);
                            if (Math.abs(mod) < 1e-5f) continue;
                            if (nb.network != null) continue;
                            if (branch.add(nb)) {
                                queue.add(nb);
                            }
                        }
                    }
                    if (!branch.isEmpty()) {
                        long id = -Math.abs(cog.getBlockPos().asLong() ^ 0x6A09E667F3BCC909L);
                        if (id == 0L) id = -2L;
                        double initRpm = RotationalUnits.radPerSecToRpm(physOmegaRad);
                        net = new DynamicKineticNetwork(id, level, null, initRpm);
                        for (KineticBlockEntity m : branch) {
                            net.addMember(m, 1.0);
                        }
                        DynamicNetworkManager.getNetworksForLevel(level).put(id, net);
                    }
                }
                if (net != null && activeCoupledOut != null) {
                    activeCoupledOut.add(net);
                }
            } catch (Throwable ignored) {
            }
        }
    }

    /**
     * Samples a conservative two-body angular coupling for SwivelBearing physical contraptions.
     * With SwivelBearingBlockEntityMixin disabling Simulated's energy-draining absolute-velocity servo,
     * RotationalSolver computes an exact equal-and-opposite impulse (+J on kinetic network, -J on Sable rigid body)
     * that strictly conserves angular momentum and never steals kinetic energy when coasting!
     */
    public static RotationalSolver.AngularCouplingSpec sampleAngularCoupling(
            KineticBlockEntity be,
            double localRpm,
            double gearRatio
    ) {
        if (!initialized) init();
        if (be == null || swivelCogClass == null || !swivelCogClass.isInstance(be)) {
            return null;
        }
        try {
            Object parentObj = swivelCogGetParent.invoke(be);
            if (!(parentObj instanceof KineticBlockEntity parent) || parent.isRemoved()) {
                return null;
            }
            if (!(Boolean) swivelIsAssembled.invoke(parent)) {
                return null;
            }
            if (swivelIsLocking != null && !(Boolean) swivelIsLocking.invoke(parent)) {
                return null;
            }

            Object subObj = swivelGetAttachedSubLevel.invoke(parent);
            if (subObj == null || serverSubLevelClassRef == null || !serverSubLevelClassRef.isInstance(subObj)
                    || isSubLevelRemoved(subObj)) {
                return null;
            }

            double scale = Math.max(0.01, DynamicTorqueConfig.SERVER.swivelInertiaScale.get());
            double sableInertia = readSubLevelAxisInertia(subObj, parent);
            double bodyInertiaNet = Math.max(2.0, Math.min(2500.0, sableInertia * scale));

            double angleErrDeg = readSwivelAngleErrorCogDeg(parent);
            double angleErrRad = Math.toRadians(angleErrDeg);
            double physOmegaRad = readBearingRelativeOmegaRad(parent);

            // Critically damped (zeta = 1.0, omega_n = 7.0 rad/s) two-body coupling:
            // tight & responsive without overshoot, zero energy drain when network & contraption match speed!
            double maxTorque = Math.max(512.0, bodyInertiaNet * 40.0);

            return new RotationalSolver.AngularCouplingSpec(
                    angleErrRad,
                    physOmegaRad,
                    bodyInertiaNet,
                    7.0,
                    1.0,
                    maxTorque,
                    gearRatio
            );
        } catch (Throwable ignored) {
            return null;
        }
    }

    /**
     * Applies the EXACT equal-and-opposite angular impulse (-J / scale) to the attached Sable contraption
     * (and +J / scale to the containing SubLevel if the bearing sits on a ship!) while syncing
     * SwivelBearingBlockEntity.targetAngleDegrees to our network's integrated angle.
     */
    public static void applySwivelBearingReactionAndSync(
            KineticBlockEntity cogBe,
            double appliedImpulseToNetPNmS,
            double solvedCogDeltaDegThisTick,
            double prevCogRpm
    ) {
        if (!initialized) init();
        if (cogBe == null || swivelCogClass == null || !swivelCogClass.isInstance(cogBe)) {
            return;
        }
        try {
            Object parentObj = swivelCogGetParent.invoke(cogBe);
            if (!(parentObj instanceof KineticBlockEntity parent) || parent.isRemoved()) {
                return;
            }
            if (!(Boolean) swivelIsAssembled.invoke(parent)) {
                return;
            }
            if (swivelIsLocking != null && !(Boolean) swivelIsLocking.invoke(parent)) {
                return;
            }
            Direction facing = parent.getBlockState().hasProperty(BlockStateProperties.FACING)
                    ? parent.getBlockState().getValue(BlockStateProperties.FACING)
                    : Direction.UP;

            // 1. Apply exact equal-and-opposite physical angular impulse to Sable rigid bodies!
            //    Positive appliedImpulseToNetPNmS accelerated Body 1 (network) => apply NEGATIVE impulse to Body 2 (attached)!
            //    Negative appliedImpulseToNetPNmS braked Body 1 (e.g. Water Wheel driving contraption) => apply POSITIVE impulse to Body 2!
            if (Math.abs(appliedImpulseToNetPNmS) > 1.0e-7 && serverSubLevelClassRef != null && rigidBodyHandleOfMethod != null) {
                Object attachedObj = swivelGetAttachedSubLevel.invoke(parent);
                if (attachedObj != null && serverSubLevelClassRef.isInstance(attachedObj) && !isSubLevelRemoved(attachedObj)) {
                    double scale = Math.max(0.01, DynamicTorqueConfig.SERVER.swivelInertiaScale.get());
                    double impulseToAttachedSable = -appliedImpulseToNetPNmS / scale;

                    // Compute positive world axis (+X / +Y / +Z rotated by containing SubLevel if on a ship)
                    Direction.Axis axis = facing.getAxis();
                    Vector3d worldAxis = new Vector3d(
                            axis == Direction.Axis.X ? 1.0 : 0.0,
                            axis == Direction.Axis.Y ? 1.0 : 0.0,
                            axis == Direction.Axis.Z ? 1.0 : 0.0
                    );
                    Object containingObj = swivelGetContainingSubLevel.invoke(parent);
                    Object containing = (containingObj != null && serverSubLevelClassRef.isInstance(containingObj)
                            && !isSubLevelRemoved(containingObj)) ? containingObj : null;
                    if (containing != null) {
                        rotateBySubLevelOrientation(containing, worldAxis);
                    }

                    // Convert world impulse -> attached SubLevel's BODY-LOCAL space (matches ReactionWheelManager!)
                    Vector3d attachedLocalImpulse = new Vector3d(worldAxis).mul(impulseToAttachedSable);
                    Quaterniondc attachedOri = readSubLevelOrientation(attachedObj);
                    if (attachedOri != null) {
                        attachedOri.transformInverse(attachedLocalImpulse);
                    }
                    Object attachedHandleObj = rigidBodyHandleOfMethod.invoke(null, attachedObj);
                    if (attachedHandleObj instanceof RigidBodyHandle attachedHandle && attachedHandle.isValid()) {
                        attachedHandle.applyLinearAndAngularImpulse(new Vector3d(), attachedLocalImpulse, true);
                    }

                    // Newton's 3rd Law on the containing ship hull (if bearing is mounted on another SubLevel!)
                    if (containing != null) {
                        Vector3d containingLocalImpulse = new Vector3d(worldAxis).mul(-impulseToAttachedSable);
                        Quaterniondc containingOri = readSubLevelOrientation(containing);
                        if (containingOri != null) {
                            containingOri.transformInverse(containingLocalImpulse);
                        }
                        Object containingHandleObj = rigidBodyHandleOfMethod.invoke(null, containing);
                        if (containingHandleObj instanceof RigidBodyHandle containingHandle && containingHandle.isValid()) {
                            containingHandle.applyLinearAndAngularImpulse(new Vector3d(), containingLocalImpulse, true);
                        }
                    }
                }
            }

            // 2. Keep SwivelBearingBlockEntity.targetAngleDegrees synchronized with our network's angle theta
            if (swivelTargetAngleField != null) {
                double axisSign = facing.getAxisDirection() == Direction.AxisDirection.NEGATIVE ? -1.0 : 1.0;
                double clampedPrev = Math.max(-256.0, Math.min(256.0, prevCogRpm));
                double alreadyAddedDeg = axisSign * clampedPrev * 0.3;
                double desiredDeltaDeg = axisSign * solvedCogDeltaDegThisTick;
                double correctionDeg = desiredDeltaDeg - alreadyAddedDeg;

                double currentTarget = swivelTargetAngleField.getDouble(parent);
                double updatedTarget = (currentTarget + correctionDeg) % 360.0;
                swivelTargetAngleField.setDouble(parent, updatedTarget);
            }
        } catch (Throwable ignored) {
        }
    }

    private static double readSubLevelAxisInertia(Object attached, KineticBlockEntity parent) {
        try {
            MassData massData = tryGetMassData(attached);
            if (massData != null && !massData.isInvalid()) {
                Matrix3dc tensor = massData.getInertiaTensor();
                Direction facing = parent.getBlockState().hasProperty(BlockStateProperties.FACING)
                        ? parent.getBlockState().getValue(BlockStateProperties.FACING)
                        : Direction.UP;
                Vector3d axis = new Vector3d(facing.getStepX(), facing.getStepY(), facing.getStepZ());
                Vector3d temp = new Vector3d(axis);
                tensor.transform(temp);
                double projected = Math.abs(axis.dot(temp));
                if (Double.isFinite(projected) && projected > 0.1) {
                    return projected;
                }
            }
        } catch (Throwable ignored) {
        }
        return 100.0;
    }

    /**
     * Computes the exact signed angular error (bodyAngle - targetAngle) expressed in the cogwheel's
     * positive-speed convention (degrees in [-180, 180]), using the exact same quaternion projection as
     * SwivelBearingBlockEntity.setTargetAngleFromCurrentOrientation!
     */
    private static double readSwivelAngleErrorCogDeg(KineticBlockEntity parent) {
        try {
            if (swivelTargetAngleField == null || swivelGetPlatePos == null || subLevelLogicalPoseMethod == null) {
                return 0.0;
            }
            Object attached = swivelGetAttachedSubLevel.invoke(parent);
            if (attached == null || isSubLevelRemoved(attached)) {
                return 0.0;
            }
            Object platePosObj = swivelGetPlatePos.invoke(parent);
            if (!(platePosObj instanceof BlockPos platePos) || parent.getLevel() == null) {
                return 0.0;
            }
            BlockState plateState = parent.getLevel().getBlockState(platePos);
            if (!plateState.hasProperty(BlockStateProperties.FACING)
                    || !parent.getBlockState().hasProperty(BlockStateProperties.FACING)) {
                return 0.0;
            }
            Direction bearingFacing = parent.getBlockState().getValue(BlockStateProperties.FACING);
            Direction plateFacing = plateState.getValue(BlockStateProperties.FACING);

            Quaterniond qParent = new Quaterniond();
            Object containing = swivelGetContainingSubLevel.invoke(parent);
            if (containing != null && !isSubLevelRemoved(containing)) {
                Quaterniondc cq = readSubLevelOrientation(containing);
                if (cq != null) {
                    qParent.set(cq);
                }
            }
            Quaterniondc aq = readSubLevelOrientation(attached);
            if (aq == null) {
                return 0.0;
            }

            Quaterniond qBearing = new Quaterniond(bearingFacing.getRotation());
            Quaterniond qPlate = new Quaterniond(plateFacing.getRotation());
            Quaterniond qAttached = new Quaterniond(aq);

            Quaterniond qRel = new Quaterniond(qParent).mul(qBearing).conjugate()
                    .mul(new Quaterniond(qAttached).mul(qPlate));
            double bodyAngleDeg = -2.0 * Math.toDegrees(Math.atan2(-qRel.y, qRel.w));
            double targetAngleDeg = swivelTargetAngleField.getDouble(parent);

            double diffDeg = wrapDegrees180(bodyAngleDeg - targetAngleDeg);
            double axisSign = bearingFacing.getAxisDirection() == Direction.AxisDirection.NEGATIVE ? -1.0 : 1.0;
            double result = axisSign * diffDeg;
            return Double.isFinite(result) ? result : 0.0;
        } catch (Throwable ignored) {
            return 0.0;
        }
    }

    private static Quaterniondc readSubLevelOrientation(Object subLevel) {
        try {
            if (subLevelLogicalPoseMethod == null) return null;
            Object pose = subLevelLogicalPoseMethod.invoke(subLevel);
            if (pose == null) return null;
            if (poseOrientationMethod == null) {
                for (Method m : pose.getClass().getMethods()) {
                    if (Quaterniondc.class.isAssignableFrom(m.getReturnType()) && m.getParameterCount() == 0) {
                        poseOrientationMethod = m;
                        break;
                    }
                }
            }
            if (poseOrientationMethod != null) {
                Object qObj = poseOrientationMethod.invoke(pose);
                if (qObj instanceof Quaterniondc q) {
                    return q;
                }
            }
        } catch (Throwable ignored) {
        }
        return null;
    }

    private static double wrapDegrees180(double deg) {
        double d = (deg + 180.0) % 360.0;
        if (d < 0.0) d += 360.0;
        return d - 180.0;
    }

    /**
     * Samples external physical inertia, viscous drag, and torque from Create: Aeronautics
     * propellers, offroad wheels, and torsion springs. (SwivelBearings are handled via sampleAngularCoupling!)
     */
    public static RotationalSolver.ExternalLoadSpec sampleExternalLoad(
            KineticBlockEntity be,
            double localRpm,
            double gearRatio
    ) {
        if (!initialized) {
            init();
        }
        if (be == null) {
            return null;
        }

        // 1. Propeller Bearing / Gyroscopic Propeller Bearing
        if (propellerClass != null && propellerClass.isInstance(be)) {
            return samplePropellerBearing(be, localRpm, gearRatio);
        }

        // 2. Offroad Wheel Mount
        if (wheelMountClass != null && wheelMountClass.isInstance(be)) {
            return sampleWheelMount(be, localRpm, gearRatio);
        }

        // 3. Torsion Spring
        if (torsionClass != null && torsionClass.isInstance(be)) {
            return sampleTorsionSpring(be, gearRatio);
        }

        return null;
    }

    /**
     * Reads the relative physical angular velocity (rad/s) of the attached SubLevel around the SwivelBearing's world axis.
     */
    private static double readBearingRelativeOmegaRad(KineticBlockEntity swivelParent) {
        try {
            Object attached = swivelGetAttachedSubLevel.invoke(swivelParent);
            if (attached == null || isSubLevelRemoved(attached) || serverSubLevelLatestAngVelField == null) {
                return 0.0;
            }
            Direction facing = swivelParent.getBlockState().hasProperty(BlockStateProperties.FACING)
                    ? swivelParent.getBlockState().getValue(BlockStateProperties.FACING)
                    : Direction.UP;
            // Create kinetic speeds on cogwheel are ALWAYS signed along the POSITIVE axis (+X, +Y, +Z),
            // and SwivelBearingBlockEntity flips targetAngleDegrees by -1 when facing is NEGATIVE (NORTH/WEST/DOWN).
            // Therefore projecting onto the positive axis aligns physOmegaRad with cogwheel.getSpeed() for all 6 facings!
            Direction.Axis axis = facing.getAxis();
            Vector3d worldAxis = new Vector3d(
                    axis == Direction.Axis.X ? 1.0 : 0.0,
                    axis == Direction.Axis.Y ? 1.0 : 0.0,
                    axis == Direction.Axis.Z ? 1.0 : 0.0
            );

            // Rotate axis by containing SubLevel orientation if the bearing itself is mounted on a moving ship!
            Object containing = swivelGetContainingSubLevel.invoke(swivelParent);
            Vector3d parentAngVel = new Vector3d();
            if (containing != null && !isSubLevelRemoved(containing)) {
                rotateBySubLevelOrientation(containing, worldAxis);
                Object pVel = serverSubLevelLatestAngVelField.get(containing);
                if (pVel instanceof Vector3d v) {
                    parentAngVel.set(v);
                }
            }

            Object aVel = serverSubLevelLatestAngVelField.get(attached);
            if (aVel instanceof Vector3d attachedVel) {
                double relX = attachedVel.x - parentAngVel.x;
                double relY = attachedVel.y - parentAngVel.y;
                double relZ = attachedVel.z - parentAngVel.z;
                double proj = relX * worldAxis.x + relY * worldAxis.y + relZ * worldAxis.z;
                return Double.isFinite(proj) ? proj : 0.0;
            }
        } catch (Throwable ignored) {
        }
        return 0.0;
    }

    private static void rotateBySubLevelOrientation(Object subLevel, Vector3d vec) {
        try {
            if (subLevelLogicalPoseMethod == null) return;
            Object pose = subLevelLogicalPoseMethod.invoke(subLevel);
            if (pose == null) return;
            if (poseOrientationMethod == null) {
                for (Method m : pose.getClass().getMethods()) {
                    if (Quaterniondc.class.isAssignableFrom(m.getReturnType()) && m.getParameterCount() == 0) {
                        poseOrientationMethod = m;
                        break;
                    }
                }
            }
            if (poseOrientationMethod != null) {
                Object qObj = poseOrientationMethod.invoke(pose);
                if (qObj instanceof Quaterniondc q) {
                    q.transform(vec);
                }
            }
        } catch (Throwable ignored) {
        }
    }

    private static RotationalSolver.ExternalLoadSpec samplePropellerBearing(
            KineticBlockEntity be,
            double localRpm,
            double gearRatio
    ) {
        try {
            boolean active = (Boolean) propIsActive.invoke(be);
            if (!active) {
                return null;
            }
            float sailPower = Math.max(1.0f, propSailPowerField.getFloat(be));
            double airflow = Math.abs((Double) propGetAirflow.invoke(be));
            double omegaRad = RotationalUnits.rpmToRadPerSec(localRpm);

            double bladeInertia = 4.0 + sailPower * 2.5;
            double dragCoeff = DynamicTorqueConfig.SERVER.propellerAeroDragFactor.get() * sailPower * (1.0 + 0.05 * airflow);
            double aeroTorque = -dragCoeff * omegaRad * Math.abs(omegaRad);
            double linearDamp = 2.0 * dragCoeff * Math.abs(omegaRad);

            return new RotationalSolver.ExternalLoadSpec(aeroTorque, bladeInertia, linearDamp, gearRatio);
        } catch (Throwable ignored) {
            return null;
        }
    }

    private static RotationalSolver.ExternalLoadSpec sampleWheelMount(
            KineticBlockEntity be,
            double localRpm,
            double gearRatio
    ) {
        try {
            boolean lifted = wheelLiftedUpField.getBoolean(be);
            double friction = Math.max(0.0, wheelTouchingFrictionField.getDouble(be));
            if (lifted || friction <= 1.0e-4) {
                return new RotationalSolver.ExternalLoadSpec(0.0, 4.0, 0.2, gearRatio);
            }
            double scale = DynamicTorqueConfig.SERVER.wheelLoadTorqueScale.get();
            double omegaRad = RotationalUnits.rpmToRadPerSec(localRpm);
            double rollingTorque = -Math.signum(omegaRad) * (6.0 * friction * scale);
            double tractionDamping = 1.5 * friction * scale;
            return new RotationalSolver.ExternalLoadSpec(rollingTorque, 12.0 * scale, tractionDamping, gearRatio);
        } catch (Throwable ignored) {
            return null;
        }
    }

    private static RotationalSolver.ExternalLoadSpec sampleTorsionSpring(KineticBlockEntity be, double gearRatio) {
        try {
            float angleDeg = (Float) torsionGetAngle.invoke(be);
            if (Math.abs(angleDeg) < 0.01f) {
                return null;
            }
            double angleRad = Math.toRadians(angleDeg);
            double restorativeTorque = -12.0 * angleRad;
            return new RotationalSolver.ExternalLoadSpec(restorativeTorque, 2.0, 0.5, gearRatio);
        } catch (Throwable ignored) {
            return null;
        }
    }

    /**
     * Feedback hook back into Aeronautics bearings.
     * Deliberately leaves SwivelBearing's own Sable RotaryConstraintHandle.setMotor(...) intact
     * so free-spinning and locked modes behave cleanly without fighting Simulated's servo loop.
     */
    public static void applyFeedbackToBlockEntity(
            KineticBlockEntity be,
            double localRpm,
            double availableTorquePNm,
            double reactionTorquePNm
    ) {
        // SwivelBearing reads cogwheel.getSpeed() natively on every tick via updateServoCoefficients().
    }

    private static boolean isSubLevelRemoved(Object sub) {
        try {
            return subLevelIsRemovedMethod != null && (Boolean) subLevelIsRemovedMethod.invoke(sub);
        } catch (Throwable ignored) {
            return false;
        }
    }

    private static MassData tryGetMassData(Object sub) {
        try {
            if (serverSubLevelGetMassTrackerMethod != null && serverSubLevelGetMassTrackerMethod.getDeclaringClass().isInstance(sub)) {
                Object res = serverSubLevelGetMassTrackerMethod.invoke(sub);
                if (res instanceof MassData md) {
                    return md;
                }
            }
        } catch (Throwable ignored) {
        }
        return null;
    }
}
