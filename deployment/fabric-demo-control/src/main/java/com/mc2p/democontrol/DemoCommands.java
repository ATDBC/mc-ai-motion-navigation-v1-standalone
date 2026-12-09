package com.mc2p.democontrol;

import com.mojang.brigadier.CommandDispatcher;
import com.mojang.brigadier.arguments.DoubleArgumentType;
import java.util.List;
import java.util.Map;
import java.util.function.Consumer;
import net.fabricmc.fabric.api.client.command.v2.FabricClientCommandSource;
import net.minecraft.text.Text;
import static net.fabricmc.fabric.api.client.command.v2.ClientCommandManager.literal;
import static net.fabricmc.fabric.api.client.command.v2.ClientCommandManager.argument;

/** Client-only commands submit bounded user intents; they never query player/world state. */
public final class DemoCommands {
    public record DemoCommand(String kind, String mode, Double distanceBlocks, String scene) {
        public DemoCommand(String kind, String mode, Double distanceBlocks) {
            this(kind, mode, distanceBlocks, null);
        }
    }
    static final List<String> SCENES = List.of("flat", "corner", "stairs", "ledge", "corridor");
    static final Map<String, String> FIGHTS = Map.ofEntries(
        Map.entry("zombies_corner", "Watch the robot handle two zombies around a corner."),
        Map.entry("zombies_front", "Watch the robot make space against two approaching zombies."),
        Map.entry("creeper", "Watch the robot hit once and back out of blast range."),
        Map.entry("creeper_lit", "A creeper starts close behind the robot and can ignite quickly."),
        Map.entry("skeleton", "Watch the robot close the distance under fire."),
        Map.entry("skeleton_shield", "Watch the robot raise its shield before the skeleton fires."),
        Map.entry("skeleton_wall", "Watch the robot use the wall as cover on approach."),
        Map.entry("skeleton_stuck", "The skeleton holds its position behind the wall."),
        Map.entry("mixed", "Watch how the robot handles a zombie, a skeleton, and a creeper."),
        Map.entry("low_health_retreat", "Watch the 8-HP robot retreat from four zombies and a skeleton."),
        Map.entry("bow_pillar", "Watch the robot use a bow against the zombie on the pillar."),
        Map.entry("bow_cow", "Watch the robot shoot at a fleeing cow across uneven ground."),
        Map.entry("bow_leader_line", "Walk into the line of fire to see whether the robot holds its shot.")
    );
    private DemoCommands() {}
    public static void register(CommandDispatcher<FabricClientCommandSource> dispatcher, Consumer<DemoCommand> submit) {
        var modes = literal("mode");
        for (String mode : new String[]{"slow", "normal", "fast", "max", "auto"})
            modes.then(literal(mode).executes(context -> {
                submit.accept(new DemoCommand("follow_mode", mode, null)); return 1;
            }));
        var follow = literal("follow")
            .then(literal("start").executes(context -> { submit.accept(new DemoCommand("follow_start", null, null)); return 1; }))
            .then(literal("stop").executes(context -> { submit.accept(new DemoCommand("follow_stop", null, null)); return 1; }))
            .then(literal("status").executes(context -> { submit.accept(new DemoCommand("follow_status", null, null)); return 1; }))
            .then(modes)
            .then(literal("distance").then(argument("blocks", DoubleArgumentType.doubleArg(1.5, 6)).executes(context -> {
                submit.accept(new DemoCommand("follow_distance", null, DoubleArgumentType.getDouble(context, "blocks"))); return 1;
            })));
        var scenes = literal("scene");
        for (String scene : SCENES)
            scenes.then(literal(scene).executes(context -> {
                submit.accept(new DemoCommand("scene_select", null, null, scene)); return 1;
            }));
        var fights = literal("fight").then(literal("list").executes(context -> {
            FIGHTS.entrySet().stream().sorted(Map.Entry.comparingByKey()).forEach(entry ->
                context.getSource().sendFeedback(Text.literal(entry.getKey() + " - " + entry.getValue())));
            return 1;
        }));
        for (String name : FIGHTS.keySet())
            fights.then(literal(name).executes(context -> {
                submit.accept(new DemoCommand("fight_select", null, null, name)); return 1;
            }));
        dispatcher.register(literal("bot").then(follow).then(scenes).then(fights)
            .then(literal("restart").executes(context -> { submit.accept(new DemoCommand("scene_restart", null, null)); return 1; }))
            .then(literal("melee")
                .then(literal("zombie").executes(context -> { submit.accept(new DemoCommand("melee_zombie", null, null)); return 1; }))
                .then(literal("stop").executes(context -> { submit.accept(new DemoCommand("melee_stop", null, null)); return 1; })))
            .then(literal("status").executes(context -> { submit.accept(new DemoCommand("status", null, null)); return 1; }))
            .then(literal("demo").then(literal("stop").executes(context -> {
                submit.accept(new DemoCommand("demo_stop", null, null)); return 1;
            }))));
    }
}
