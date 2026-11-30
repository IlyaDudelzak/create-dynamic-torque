package com.dynamictorque.client;

import com.dynamictorque.config.DynamicTorqueConfig;
import com.dynamictorque.kinetics.DynamicKineticBlockEntityAccess;
import com.dynamictorque.kinetics.InertiaRegistry;
import com.dynamictorque.physics.RotationalUnits;
import com.simibubi.create.content.kinetics.base.KineticBlockEntity;
import net.minecraft.ChatFormatting;
import net.minecraft.network.chat.Component;

import java.util.List;

/**
 * Formats Engineer's Goggles HUD info in Create: Aeronautics units:
 * - Torque: pN*m (пН·м)
 * - Angular Mass (Moment of Inertia): kpg*m^2 (кпг·м²)
 * - Speed & Acceleration trend (RPM, ▲/▼ RPM/s)
 * - Shaft load % relative to unified shear limit, and Stall warning.
 */
public final class GogglesTooltipHandler {

    private GogglesTooltipHandler() {
    }

    public static boolean appendKineticTooltip(KineticBlockEntity be, List<Component> tooltip, boolean sneaking) {
        if (!DynamicTorqueConfig.isGogglesOverlayEnabled() || !(be instanceof DynamicKineticBlockEntityAccess access)) {
            return false;
        }

        float rpm = be.getSpeed();
        float accel = access.cdt$getDynamicAccelRpmPerSec();
        float localTorque = access.cdt$getLastLocalTorquePNm();
        float transmittedTorque = access.cdt$getLastTransmittedTorquePNm();
        float netInertia = access.cdt$getNetworkEffectiveInertia();
        float netTorque = access.cdt$getNetworkNetTorque();
        double blockInertia = InertiaRegistry.getInertiaKpgM2(be);
        boolean stalled = access.cdt$isDynamicStalled();

        tooltip.add(Component.literal("    ")
                .append(Component.translatable("createdynamictorque.tooltip.header").withStyle(ChatFormatting.GRAY)));

        // Speed + acceleration trend (speed-magnitude rate: positive = speeding up, negative = slowing down)
        float speedRate = Math.abs(rpm) > 0.05f ? (Math.signum(rpm) * accel) : Math.abs(accel);
        String trend = "";
        ChatFormatting speedColor = ChatFormatting.AQUA;
        if (stalled) {
            speedColor = ChatFormatting.RED;
        } else if (speedRate > 0.4f) {
            trend = String.format(" ▲ +%.1f", speedRate);
            speedColor = ChatFormatting.GREEN;
        } else if (speedRate < -0.4f) {
            trend = String.format(" ▼ %.1f", speedRate);
            speedColor = ChatFormatting.GOLD;
        }
        tooltip.add(Component.literal("     ")
                .append(Component.translatable("createdynamictorque.tooltip.speed",
                        String.format("%.1f", Math.abs(rpm)), trend).withStyle(speedColor)));

        if (stalled) {
            tooltip.add(Component.literal("     ")
                    .append(Component.translatable("createdynamictorque.tooltip.stalled").withStyle(ChatFormatting.RED)));
        } else if (access.cdt$isInertiaAnchor()) {
            tooltip.add(Component.literal("     ")
                    .append(Component.translatable("createdynamictorque.tooltip.inertia_source").withStyle(ChatFormatting.DARK_AQUA)));
        }

        // Local generator / consumer torque (pN*m)
        if (Math.abs(localTorque) > 0.05f) {
            String key = localTorque > 0
                    ? "createdynamictorque.tooltip.gen_torque"
                    : "createdynamictorque.tooltip.load_torque";
            ChatFormatting color = localTorque > 0 ? ChatFormatting.GREEN : ChatFormatting.GOLD;
            tooltip.add(Component.literal("     ")
                    .append(Component.translatable(key, String.format("%.1f", Math.abs(localTorque))).withStyle(color)));
        }

        // Block & Network Angular Mass (kpg*m^2)
        tooltip.add(Component.literal("     ")
                .append(Component.translatable("createdynamictorque.tooltip.inertia",
                        String.format("%.1f", blockInertia),
                        String.format("%.1f", Math.max(blockInertia, netInertia))).withStyle(ChatFormatting.AQUA)));

        // Transmitted shaft torque & load percentage when significant
        double maxShaft = DynamicTorqueConfig.SERVER.maxShaftTorquePNm.get();
        if (DynamicTorqueConfig.SERVER.enableShaftShearing.get() && maxShaft > 0.0 && transmittedTorque > 1.0f) {
            double pct = (transmittedTorque / maxShaft) * 100.0;
            ChatFormatting loadColor = pct >= 85.0 ? ChatFormatting.RED
                    : (pct >= 60.0 ? ChatFormatting.GOLD : ChatFormatting.GRAY);
            tooltip.add(Component.literal("     ")
                    .append(Component.translatable("createdynamictorque.tooltip.shaft_load",
                            String.format("%.1f", transmittedTorque),
                            String.format("%.0f%%", pct)).withStyle(loadColor)));
        }

        // Sneaking details: Net network torque & stored rotational kinetic energy
        if (sneaking) {
            double energy = RotationalUnits.kineticEnergy(Math.max(blockInertia, netInertia), rpm);
            tooltip.add(Component.literal("     ")
                    .append(Component.translatable("createdynamictorque.tooltip.net_torque",
                            String.format("%+.1f", netTorque)).withStyle(ChatFormatting.DARK_AQUA)));
            tooltip.add(Component.literal("     ")
                    .append(Component.translatable("createdynamictorque.tooltip.kinetic_energy",
                            String.format("%.0f", energy)).withStyle(ChatFormatting.LIGHT_PURPLE)));
        }
        return true;
    }
}
