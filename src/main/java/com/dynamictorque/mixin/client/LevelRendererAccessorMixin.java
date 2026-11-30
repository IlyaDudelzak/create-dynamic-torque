package com.dynamictorque.mixin.client;

import net.minecraft.client.renderer.LevelRenderer;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.gen.Accessor;

/**
 * Exposes LevelRenderer.ticks so our Flywheel phase-continuity math uses the exact same
 * render clock as Flywheel's FrameUniforms.writeTime (flw_renderSeconds = (ticks + partialTick) / 20f).
 */
@Mixin(LevelRenderer.class)
public interface LevelRendererAccessorMixin {
    @Accessor("ticks")
    int cdt$getTicks();
}
