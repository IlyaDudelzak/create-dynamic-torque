package com.dynamictorque.mixin;

import com.dynamictorque.config.DynamicTorqueConfig;
import com.dynamictorque.kinetics.AnalogClutchAccess;
import com.dynamictorque.kinetics.DynamicKineticNetwork;
import com.dynamictorque.kinetics.DynamicNetworkManager;
import com.dynamictorque.physics.RotationalSolver;
import com.dynamictorque.physics.RotationalUnits;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import com.simibubi.create.content.kinetics.transmission.ClutchBlock;
import com.simibubi.create.content.kinetics.transmission.ClutchBlockEntity;
import com.simibubi.create.content.kinetics.transmission.SplitShaftBlockEntity;
import net.minecraft.ChatFormatting;
import net.minecraft.core.BlockPos;
import net.minecraft.core.Direction;
import net.minecraft.core.HolderLookup;
import net.minecraft.core.particles.ParticleTypes;
import net.minecraft.nbt.CompoundTag;
import net.minecraft.network.chat.Component;
import net.minecraft.server.level.ServerLevel;
import net.minecraft.world.level.block.entity.BlockEntity;
import net.minecraft.world.level.block.entity.BlockEntityType;
import net.minecraft.world.level.block.state.BlockState;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Unique;

import java.util.*;

/**
 * Turns Create's vanilla ClutchBlockEntity (create:clutch) into a server-side analog slipping clutch:
 * - signal 0:     rigidly locked like a normal shaft (POWERED = false)
 * - signal 1..14: analog torque coupling with engagement = (15 - signal) / 15
 * - signal 15:    completely disconnected (0 torque transferred)
 *
 * Works 100% server-side — clients without this mod see smooth vanilla speed changes!
 */
@Mixin(value = ClutchBlockEntity.class, remap = false)
public abstract class ClutchBlockEntityMixin extends SplitShaftBlockEntity implements AnalogClutchAccess {

    @Unique
    private int cdt$rawSignal = 0;

    @Unique
    private float cdt$lastTransferredTorquePNm = 0.0f;

    @Unique
    private float cdt$lastSlipRpm = 0.0f;

    protected ClutchBlockEntityMixin(BlockEntityType<?> type, BlockPos pos, BlockState state) {
        super(type, pos, state);
    }

    @Override
    public void initialize() {
        super.initialize();
        if (level != null && !level.isClientSide) {
            cdt$rawSignal = level.getBestNeighborSignal(worldPosition);
            DynamicNetworkManager.registerAnalogClutch(this);
        }
    }

    @Override
    public void remove() {
        DynamicNetworkManager.unregisterAnalogClutch(this);
        super.remove();
    }

    @Override
    public void invalidate() {
        DynamicNetworkManager.unregisterAnalogClutch(this);
        super.invalidate();
    }

    @Override
    public void tick() {
        super.tick();
        if (level != null && !level.isClientSide && DynamicTorqueConfig.SERVER.enabled.get()) {
            // Keep raw analog signal fresh even if neighborChanged wasn't fired (e.g. chunk load)
            int liveSignal = level.getBestNeighborSignal(worldPosition);
            if (liveSignal != cdt$rawSignal) {
                cdt$rawSignal = liveSignal;
                sendData();
            }
            if (cdt$isSlippingCoupling() && level instanceof ServerLevel sl) {
                if (sl.getGameTime() % 5 == 0) {
                    sendData();
                }
                double slipPower = Math.abs(RotationalUnits.mechanicalPower(cdt$lastTransferredTorquePNm, cdt$lastSlipRpm));
                if (slipPower > 150.0 && sl.getGameTime() % 6 == 0) {
                    sl.sendParticles(ParticleTypes.CLOUD,
                            worldPosition.getX() + 0.5,
                            worldPosition.getY() + 0.75,
                            worldPosition.getZ() + 0.5,
                            1, 0.15, 0.1, 0.15, 0.01);
                }
            }
        }
    }

    @Override
    public int cdt$getRawSignal() {
        return cdt$rawSignal;
    }

    @Override
    public void cdt$setRawSignal(int signal) {
        this.cdt$rawSignal = Math.max(0, Math.min(15, signal));
    }

    @Override
    public boolean cdt$isRigidlyLocked() {
        return !getBlockState().getValue(ClutchBlock.POWERED);
    }

    @Override
    public boolean cdt$isSlippingCoupling() {
        return getBlockState().getValue(ClutchBlock.POWERED) && cdt$rawSignal >= 1 && cdt$rawSignal <= 14;
    }

    @Override
    public double cdt$getEngagementFraction() {
        if (cdt$isRigidlyLocked()) return 1.0;
        if (cdt$rawSignal >= 15) return 0.0;
        return (15 - Math.max(0, Math.min(15, cdt$rawSignal))) / 15.0;
    }

    @Override
    public RotationalSolver.ClutchLink cdt$buildSolverLink(ServerLevel sl, Set<DynamicKineticNetwork> coupledOut) {
        if (!cdt$isSlippingCoupling()) {
            cdt$lastTransferredTorquePNm = 0.0f;
            cdt$lastSlipRpm = 0.0f;
            return null;
        }
        Direction.Axis axis = getBlockState().getValue(ClutchBlock.AXIS);
        Direction posDir = Direction.fromAxisAndDirection(axis, Direction.AxisDirection.POSITIVE);
        Direction negDir = Direction.fromAxisAndDirection(axis, Direction.AxisDirection.NEGATIVE);

        BlockEntity beA = sl.getBlockEntity(worldPosition.relative(posDir));
        BlockEntity beB = sl.getBlockEntity(worldPosition.relative(negDir));
        if (!(beA instanceof KineticBlockEntity kbeA) || !(beB instanceof KineticBlockEntity kbeB)) {
            return null;
        }

        DynamicKineticNetwork netA = cdt$ensureSideNetwork(sl, kbeA, worldPosition);
        DynamicKineticNetwork netB = cdt$ensureSideNetwork(sl, kbeB, worldPosition);
        if (netA == null || netB == null || netA == netB) {
            return null;
        }

        coupledOut.add(netA);
        coupledOut.add(netB);

        netA.refreshMembersAndTopologyIfNeeded();
        netB.refreshMembersAndTopologyIfNeeded();

        double ratioA = netA.getLocalSolverRatioForMember(kbeA);
        double ratioB = netB.getLocalSolverRatioForMember(kbeB);
        double engagement = cdt$getEngagementFraction();

        return new RotationalSolver.ClutchLink(
                netA.getSolverStateForMember(kbeA),
                ratioA,
                netB.getSolverStateForMember(kbeB),
                ratioB,
                engagement,
                DynamicTorqueConfig.SERVER.fluidClutchMaxTorquePNm.get(),
                DynamicTorqueConfig.SERVER.fluidClutchViscousGain.get()
        );
    }

    @Unique
    private DynamicKineticNetwork cdt$ensureSideNetwork(ServerLevel sl, KineticBlockEntity sideStart, BlockPos excludeClutchPos) {
        DynamicKineticNetwork existing = DynamicNetworkManager.findNetworkOf(sl, sideStart);
        if (existing != null) {
            return existing;
        }
        Set<KineticBlockEntity> branch = Collections.newSetFromMap(new IdentityHashMap<>());
        ArrayDeque<KineticBlockEntity> queue = new ArrayDeque<>();
        branch.add(sideStart);
        queue.add(sideStart);
        while (!queue.isEmpty() && branch.size() < 256) {
            KineticBlockEntity cur = queue.poll();
            List<KineticBlockEntity> neighbours = RotationPropagatorAccessor.invokeGetConnectedNeighbours(cur);
            if (neighbours == null) continue;
            for (KineticBlockEntity nkbe : neighbours) {
                if (nkbe == null || nkbe.isRemoved() || nkbe.getBlockPos().equals(excludeClutchPos)) continue;
                if (nkbe instanceof AnalogClutchAccess otherClutch && !otherClutch.cdt$isRigidlyLocked()) continue;
                float mod = RotationPropagatorAccessor.invokeGetRotationSpeedModifier(cur, nkbe);
                if (Math.abs(mod) < 1e-5f) continue;
                if (branch.add(nkbe)) {
                    queue.add(nkbe);
                }
            }
        }
        long id = -Math.abs(sideStart.getBlockPos().asLong() ^ 0x5DEECE66DL);
        if (id == 0L) id = -1L;
        DynamicKineticNetwork passive = new DynamicKineticNetwork(id, sl, null, sideStart.getSpeed());
        for (KineticBlockEntity m : branch) {
            passive.addMember(m, 1.0);
        }
        passive.refreshMembersAndTopologyIfNeeded();
        DynamicNetworkManager.getNetworksForLevel(sl).put(id, passive);
        return passive;
    }

    @Override
    public void cdt$recordSolverDiagnostics(RotationalSolver.ClutchLink link) {
        this.cdt$lastTransferredTorquePNm = (float) link.lastTransferredTorquePNm;
        this.cdt$lastSlipRpm = (float) link.lastSlipRpm;
    }

    @Override
    public boolean addToGoggleTooltip(List<Component> tooltip, boolean isPlayerSneaking) {
        boolean res = super.addToGoggleTooltip(tooltip, isPlayerSneaking);
        if (!DynamicTorqueConfig.SERVER.enabled.get() || !DynamicTorqueConfig.isGogglesOverlayEnabled()) {
            return res;
        }
        int eff = 15 - Math.max(0, Math.min(15, cdt$rawSignal));
        double e = eff / 15.0;
        double pct = e * 100.0;
        double maxCap = DynamicTorqueConfig.SERVER.fluidClutchMaxTorquePNm.get() * e * e;

        tooltip.add(Component.literal("    ")
                .append(Component.translatable("createdynamictorque.tooltip.clutch_header").withStyle(ChatFormatting.GRAY)));
        if (eff <= 0) {
            tooltip.add(Component.literal("     ")
                    .append(Component.translatable("createdynamictorque.tooltip.clutch_disengaged").withStyle(ChatFormatting.DARK_GRAY)));
        } else if (eff >= 15) {
            tooltip.add(Component.literal("     ")
                    .append(Component.translatable("createdynamictorque.tooltip.clutch_locked").withStyle(ChatFormatting.GREEN)));
        } else {
            tooltip.add(Component.literal("     ")
                    .append(Component.translatable("createdynamictorque.tooltip.clutch_engagement",
                            String.format("%.0f%%", pct), eff).withStyle(ChatFormatting.GOLD)));
            tooltip.add(Component.literal("     ")
                    .append(Component.translatable("createdynamictorque.tooltip.clutch_torque_limit",
                            String.format("%.1f", Math.abs(cdt$lastTransferredTorquePNm)),
                            String.format("%.1f", maxCap)).withStyle(ChatFormatting.YELLOW)));
            tooltip.add(Component.literal("     ")
                    .append(Component.translatable("createdynamictorque.tooltip.clutch_slip",
                            String.format("%.1f", Math.abs(cdt$lastSlipRpm))).withStyle(ChatFormatting.GRAY)));
        }
        return true;
    }

    @Override
    protected void write(CompoundTag compound, HolderLookup.Provider registries, boolean clientPacket) {
        super.write(compound, registries, clientPacket);
        compound.putInt("cdt_csig", cdt$rawSignal);
        compound.putFloat("cdt_ctq", cdt$lastTransferredTorquePNm);
        compound.putFloat("cdt_csl", cdt$lastSlipRpm);
    }

    @Override
    protected void read(CompoundTag compound, HolderLookup.Provider registries, boolean clientPacket) {
        super.read(compound, registries, clientPacket);
        if (compound.contains("cdt_csig")) {
            cdt$rawSignal = compound.getInt("cdt_csig");
            cdt$lastTransferredTorquePNm = compound.getFloat("cdt_ctq");
            cdt$lastSlipRpm = compound.getFloat("cdt_csl");
        }
    }
}
