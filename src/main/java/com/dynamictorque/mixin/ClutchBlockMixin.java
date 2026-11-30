package com.dynamictorque.mixin;

import com.dynamictorque.config.DynamicTorqueConfig;
import com.dynamictorque.kinetics.AnalogClutchAccess;
import com.simibubi.create.content.kinetics.transmission.ClutchBlock;
import com.simibubi.create.content.kinetics.transmission.GearshiftBlock;
import net.minecraft.core.BlockPos;
import net.minecraft.world.level.Level;
import net.minecraft.world.level.block.Block;
import net.minecraft.world.level.block.entity.BlockEntity;
import net.minecraft.world.level.block.state.BlockState;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

/**
 * Enhances Create's vanilla ClutchBlock (create:clutch) so:
 * 1. Analog redstone levels 1..14 update the clutch's slip torque limit immediately.
 * 2. Transitioning from locked (signal 0, POWERED=false) to slipping/off (signal 1..15, POWERED=true)
 *    detaches kinetics BEFORE flipping POWERED so RotationPropagator cleanly splits the network
 *    while preserving full angular momentum on the coasting side (no instant stop!).
 */
@Mixin(value = ClutchBlock.class, remap = false)
public abstract class ClutchBlockMixin extends GearshiftBlock {

    protected ClutchBlockMixin(Properties properties) {
        super(properties);
    }

    @Inject(method = "neighborChanged", at = @At("HEAD"), cancellable = true)
    private void cdt$handleAnalogClutchSignal(
            BlockState state,
            Level level,
            BlockPos pos,
            Block neighborBlock,
            BlockPos neighborPos,
            boolean movedByPiston,
            CallbackInfo ci
    ) {
        if (level.isClientSide || !DynamicTorqueConfig.SERVER.enabled.get()) {
            return;
        }
        int signal = level.getBestNeighborSignal(pos);
        boolean wasPowered = state.getValue(POWERED);
        boolean shouldBePowered = signal > 0;

        BlockEntity be = level.getBlockEntity(pos);
        if (be instanceof AnalogClutchAccess clutchAccess) {
            clutchAccess.cdt$setRawSignal(signal);
        }

        if (wasPowered != shouldBePowered) {
            // CRITICAL: detach BEFORE flipping POWERED=false->true so handleRemoved traverses across
            // the still-engaged clutch and preserves full coasting momentum on the downstream side!
            detachKinetics(level, pos, true);
            level.setBlock(pos, state.setValue(POWERED, shouldBePowered), Block.UPDATE_CLIENTS | Block.UPDATE_KNOWN_SHAPE);
            com.dynamictorque.kinetics.DynamicNetworkManager.markAdjacentNetworksDirty(level, pos);
        }
        ci.cancel();
    }
}
