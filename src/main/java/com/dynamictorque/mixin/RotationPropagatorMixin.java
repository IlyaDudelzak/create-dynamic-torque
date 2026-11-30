package com.dynamictorque.mixin;

import com.dynamictorque.config.DynamicTorqueConfig;
import com.dynamictorque.kinetics.DynamicKineticNetwork;
import com.dynamictorque.kinetics.DynamicNetworkManager;
import com.dynamictorque.physics.TorqueShearAnalyzer;
import com.simibubi.create.content.kinetics.RotationPropagator;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import net.minecraft.core.BlockPos;
import net.minecraft.core.particles.ParticleTypes;
import net.minecraft.server.level.ServerLevel;
import net.minecraft.sounds.SoundEvents;
import net.minecraft.sounds.SoundSource;
import net.minecraft.world.level.Level;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Shadow;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.Redirect;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

import java.util.ArrayList;
import java.util.List;

@Mixin(value = RotationPropagator.class, remap = false)
public abstract class RotationPropagatorMixin {

    @Shadow
    private static List<KineticBlockEntity> getConnectedNeighbours(KineticBlockEntity te) {
        throw new AssertionError();
    }

    /**
     * Safe-base connection check when a new block (or locked Fluid Clutch) bridges neighboring networks:
     * - Connecting a STOPPED unlocked network is ALWAYS allowed (merges smoothly by angular momentum).
     * - Connecting TWO ALREADY-RUNNING networks with opposite directions or speed mismatch > threshold breaks the junction.
     */
    @Inject(method = "handleAdded", at = @At("HEAD"), cancellable = true)
    private static void cdt$checkRunningNetworkJunction(Level worldIn, BlockPos pos, KineticBlockEntity addedTE, CallbackInfo ci) {
        if (worldIn == null || worldIn.isClientSide || addedTE == null || !DynamicTorqueConfig.SERVER.enabled.get()) {
            return;
        }
        List<KineticBlockEntity> neighbours = getConnectedNeighbours(addedTE);
        if (neighbours == null || neighbours.isEmpty()) {
            return;
        }
        TorqueShearAnalyzer.ConnectionVerdict verdict =
                DynamicNetworkManager.checkJunctionCompatibility(worldIn, addedTE, neighbours);
        if (verdict == TorqueShearAnalyzer.ConnectionVerdict.BREAK_SPEED_MISMATCH) {
            if (worldIn instanceof ServerLevel sl) {
                sl.playSound(null, pos, SoundEvents.ITEM_BREAK, SoundSource.BLOCKS, 1.0f, 0.75f);
                sl.sendParticles(ParticleTypes.CRIT, pos.getX() + 0.5, pos.getY() + 0.5, pos.getZ() + 0.5, 10, 0.25, 0.25, 0.25, 0.1);
            }
            worldIn.destroyBlock(pos, true);
            ci.cancel();
        }
    }

    /**
     * After Create's handleAdded finishes, attach newly placed blocks to any adjacent DynamicKineticNetwork
     * (including phantom-inertia coasting networks and passive Fluid Clutch branches!) and merge momentum.
     */
    @Inject(method = "handleAdded", at = @At("TAIL"))
    private static void cdt$attachNewBlockToDynamicNetwork(Level worldIn, BlockPos pos, KineticBlockEntity addedTE, CallbackInfo ci) {
        if (worldIn == null || worldIn.isClientSide || addedTE == null || addedTE.isRemoved() || !DynamicTorqueConfig.SERVER.enabled.get()) {
            return;
        }
        DynamicNetworkManager.onBlockAddedToWorld(worldIn, addedTE);
    }

    /**
     * Suppress vanilla Create's false-positive speed-mismatch block breaking inside propagateNewSource!
     * Because Dynamic Torque smoothly varies RPM every tick (so speed != getGeneratedSpeed()), vanilla Create's
     * strict float comparison (1/65536 tolerance) would otherwise randomly shatter newly placed blocks.
     * Real kinematic locks (contradictory gear loops) and running-network collisions are handled accurately by
     * DynamicNetworkManager & DynamicKineticNetwork.rebuildTopologyBfs().
     */
    @Redirect(
            method = "propagateNewSource",
            at = @At(value = "INVOKE", target = "Lnet/minecraft/world/level/Level;destroyBlock(Lnet/minecraft/core/BlockPos;Z)Z")
    )
    private static boolean cdt$suppressFalseSpeedDriftBreak(Level level, BlockPos pos, boolean dropBlock) {
        if (DynamicTorqueConfig.SERVER.enabled.get()) {
            return false;
        }
        return level.destroyBlock(pos, dropBlock);
    }

    @org.spongepowered.asm.mixin.Unique
    private static final ThreadLocal<java.util.Deque<java.util.Map<KineticBlockEntity, Float>>> CDT$SAVED_COASTING =
            ThreadLocal.withInitial(java.util.ArrayDeque::new);

    /**
     * When a generator or clutch is removed/disengaged, synchronously capture all spinning members
     * and their exact pre-detach speeds at HEAD, then IMMEDIATELY restore any orphaned branch
     * (m.network == null) into a coasting network at RETURN — before the next tick or analog Clutch
     * solver step can ever see a 0 RPM drop!
     */
    @Inject(method = "handleRemoved", at = @At("HEAD"))
    private static void cdt$captureCoastingBranchBeforeRemove(Level worldIn, BlockPos pos, KineticBlockEntity removedTE, CallbackInfo ci) {
        java.util.Map<KineticBlockEntity, Float> saved = null;
        if (worldIn != null && !worldIn.isClientSide && removedTE != null && DynamicTorqueConfig.SERVER.enabled.get()) {
            DynamicKineticNetwork dyn = DynamicNetworkManager.findNetworkOf(worldIn, removedTE);
            if (dyn != null && Math.abs(dyn.getBaseRpm()) > DynamicTorqueConfig.SERVER.stopThresholdRpm.get()) {
                saved = new java.util.IdentityHashMap<>();
                for (KineticBlockEntity member : dyn.getMembersView()) {
                    if (member != null && member != removedTE && !member.isRemoved()) {
                        saved.put(member, member.getSpeed());
                    }
                }
            }
        }
        CDT$SAVED_COASTING.get().push(saved != null ? saved : java.util.Collections.emptyMap());
    }

    @Inject(method = "handleRemoved", at = @At("RETURN"))
    private static void cdt$restoreCoastingBranchAfterRemove(Level worldIn, BlockPos pos, KineticBlockEntity removedTE, CallbackInfo ci) {
        java.util.Deque<java.util.Map<KineticBlockEntity, Float>> stack = CDT$SAVED_COASTING.get();
        if (stack.isEmpty()) {
            return;
        }
        java.util.Map<KineticBlockEntity, Float> savedSpeeds = stack.pop();
        if (savedSpeeds.isEmpty() || worldIn == null || worldIn.isClientSide) {
            return;
        }
        java.util.Map<KineticBlockEntity, Float> orphaned = new java.util.IdentityHashMap<>();
        java.util.Set<DynamicKineticNetwork> survivingNets = java.util.Collections.newSetFromMap(new java.util.IdentityHashMap<>());
        for (java.util.Map.Entry<KineticBlockEntity, Float> e : savedSpeeds.entrySet()) {
            KineticBlockEntity m = e.getKey();
            if (!m.isRemoved()) {
                if (m.network == null) {
                    orphaned.put(m, e.getValue());
                } else {
                    DynamicKineticNetwork surv = DynamicNetworkManager.findNetworkOf(worldIn, m);
                    if (surv != null) {
                        survivingNets.add(surv);
                    }
                }
            }
        }
        for (DynamicKineticNetwork surv : survivingNets) {
            surv.markTopologyDirty();
        }
        DynamicNetworkManager.markAdjacentNetworksDirty(worldIn, pos);
        if (!orphaned.isEmpty()) {
            DynamicNetworkManager.createCoastingNetworkWithSpeeds(worldIn, orphaned);
        }
    }
}
