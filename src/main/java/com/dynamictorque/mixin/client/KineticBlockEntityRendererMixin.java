package com.dynamictorque.mixin.client;

import com.dynamictorque.client.ClientRotationClock;
import com.dynamictorque.config.DynamicTorqueConfig;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import com.simibubi.create.content.kinetics.base.KineticBlockEntityRenderer;
import net.minecraft.core.BlockPos;
import net.minecraft.core.Direction;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Shadow;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfoReturnable;

/**
 * Eliminates visual angle-snapping / flickering for non-Flywheel BlockEntityRenderers
 * (used when Flywheel is disabled or by custom kinetic renderers calling getAngleForBe).
 */
@Mixin(value = KineticBlockEntityRenderer.class, remap = false)
public abstract class KineticBlockEntityRendererMixin {

    @Shadow
    public static float getRotationOffsetForPosition(KineticBlockEntity be, BlockPos pos, Direction.Axis axis) {
        throw new AssertionError();
    }

    @Inject(method = "getAngleForBe", at = @At("HEAD"), cancellable = true)
    private static void cdt$smoothBerAngle(
            KineticBlockEntity be,
            BlockPos pos,
            Direction.Axis axis,
            CallbackInfoReturnable<Float> cir
    ) {
        if (be == null || !DynamicTorqueConfig.isSmoothRotationFixEnabled()) {
            return;
        }
        float staticOffset = getRotationOffsetForPosition(be, pos, axis);
        cir.setReturnValue(ClientRotationClock.computeSmoothBerAngleRadians(be, staticOffset));
    }
}
