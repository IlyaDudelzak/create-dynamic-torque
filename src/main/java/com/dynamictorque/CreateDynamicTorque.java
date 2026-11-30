package com.dynamictorque;

import com.dynamictorque.client.ClientConfigSetup;
import com.dynamictorque.compat.aeronautics.AeronauticsCompat;
import com.dynamictorque.config.DynamicTorqueConfig;
import com.dynamictorque.kinetics.DynamicNetworkManager;
import com.mojang.logging.LogUtils;
import net.minecraft.server.level.ServerLevel;
import net.neoforged.bus.api.IEventBus;
import net.neoforged.fml.ModContainer;
import net.neoforged.fml.common.Mod;
import net.neoforged.fml.config.ModConfig;
import net.neoforged.fml.event.lifecycle.FMLCommonSetupEvent;
import net.neoforged.fml.loading.FMLEnvironment;
import net.neoforged.neoforge.common.NeoForge;
import net.neoforged.neoforge.event.level.LevelEvent;
import net.neoforged.neoforge.event.tick.LevelTickEvent;
import org.slf4j.Logger;

/**
 * Server-side compatible NeoForge 1.21.1 mod (zero custom blocks, items, or network packets!):
 * - Clients without this mod can join freely and see real-time changing speeds via vanilla BlockEntity updates.
 * - Clients that also install this mod get an optional smooth rotation visual fix (no angle-snap flickering)
 *   and Engineer's Goggles torque/inertia tooltips, configurable in-game.
 */
@Mod(CreateDynamicTorque.MOD_ID)
public class CreateDynamicTorque {
    public static final String MOD_ID = "createdynamictorque";
    public static final Logger LOGGER = LogUtils.getLogger();

    public CreateDynamicTorque(IEventBus modEventBus, ModContainer modContainer) {
        LOGGER.info("Initializing Create: Dynamic Torque");

        modContainer.registerConfig(ModConfig.Type.SERVER, DynamicTorqueConfig.SERVER_SPEC);
        if (FMLEnvironment.dist.isClient()) {
            ClientConfigSetup.register(modContainer);
        }
        modEventBus.addListener(this::onCommonSetup);

        NeoForge.EVENT_BUS.addListener(this::onLevelTick);
        NeoForge.EVENT_BUS.addListener(this::onLevelUnload);
    }

    private void onCommonSetup(FMLCommonSetupEvent event) {
        event.enqueueWork(AeronauticsCompat::init);
    }

    private void onLevelTick(LevelTickEvent.Post event) {
        if (event.getLevel() instanceof ServerLevel serverLevel) {
            DynamicNetworkManager.tickServerLevel(serverLevel);
            AeronauticsCompat.tickSubLevels(serverLevel);
        }
    }

    private void onLevelUnload(LevelEvent.Unload event) {
        if (event.getLevel() instanceof ServerLevel serverLevel) {
            DynamicNetworkManager.clearLevel(serverLevel);
        }
    }
}
