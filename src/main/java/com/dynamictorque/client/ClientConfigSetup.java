package com.dynamictorque.client;

import com.dynamictorque.config.DynamicTorqueConfig;
import net.neoforged.fml.ModContainer;
import net.neoforged.fml.config.ModConfig;
import net.neoforged.neoforge.client.gui.ConfigurationScreen;
import net.neoforged.neoforge.client.gui.IConfigScreenFactory;

/**
 * Isolated client-only bootstrap: registers the optional CLIENT config and in-game NeoForge
 * ConfigurationScreen (Mods -> Create: Dynamic Torque -> Config).
 * Never class-loaded on a Dedicated Server.
 */
public final class ClientConfigSetup {

    private ClientConfigSetup() {
    }

    public static void register(ModContainer modContainer) {
        modContainer.registerConfig(ModConfig.Type.CLIENT, DynamicTorqueConfig.CLIENT_SPEC);
        modContainer.registerExtensionPoint(IConfigScreenFactory.class, ConfigurationScreen::new);
    }
}
