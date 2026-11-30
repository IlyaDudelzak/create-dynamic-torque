package com.dynamictorque.mixin;

import com.simibubi.create.content.kinetics.base.DirectionalShaftHalvesBlockEntity;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import net.minecraft.core.Direction;
import net.minecraft.world.level.block.state.BlockState;
import net.minecraft.world.level.block.state.properties.BlockStateProperties;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfoReturnable;

/**
 * Guards DirectionalShaftHalvesBlockEntity.getSourceFacing() against NullPointerException
 * when this.source is null (e.g., a Clutch/Gearshift sitting inside a generator-less inertia network
 * or queried by RotationPropagator.getConnectedNeighbours during topology rebuild).
 */
@Mixin(value = DirectionalShaftHalvesBlockEntity.class, remap = false)
public abstract class DirectionalShaftHalvesBlockEntityMixin {

    @Inject(method = "getSourceFacing", at = @At("HEAD"), cancellable = true)
    private void cdt$guardNullSourceFacing(CallbackInfoReturnable<Direction> cir) {
        KineticBlockEntity self = (KineticBlockEntity) (Object) this;
        if (self.source == null) {
            BlockState state = self.getBlockState();
            Direction.Axis axis = state.hasProperty(BlockStateProperties.AXIS)
                    ? state.getValue(BlockStateProperties.AXIS)
                    : Direction.Axis.Y;
            cir.setReturnValue(Direction.fromAxisAndDirection(axis, Direction.AxisDirection.POSITIVE));
        }
    }
}
