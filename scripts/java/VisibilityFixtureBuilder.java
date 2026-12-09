import java.nio.file.Files;
import java.nio.file.LinkOption;
import java.nio.file.Path;
import java.nio.file.FileAlreadyExistsException;
import net.minecraft.Bootstrap;
import net.minecraft.SharedConstants;
import net.minecraft.block.Block;
import net.minecraft.block.BlockState;
import net.minecraft.block.Blocks;
import net.minecraft.entity.boss.dragon.EnderDragonFight;
import net.minecraft.nbt.*;
import net.minecraft.util.math.ChunkPos;
import net.minecraft.world.World;
import net.minecraft.world.chunk.PalettedContainer;
import net.minecraft.world.storage.RegionFile;
import net.minecraft.world.storage.StorageKey;

/** Offline test save generator. Never compiled into an actor, bridge, or Minecraft runtime. */
public final class VisibilityFixtureBuilder {
    private VisibilityFixtureBuilder() {}

    public static void main(String[] args) throws Exception {
        if (args.length != 4) throw new IllegalArgumentException("recipe destination seed level-name required");
        if (args[0].equals("--verify-level")) {
            verifyLevel(Path.of(args[1]), Long.parseLong(args[2]), args[3]);
            System.out.println("VISIBILITY_FIXTURE_IDENTITY_OK");
            return;
        }
        SharedConstants.createGameVersion();
        Bootstrap.initialize();
        create(Path.of(args[0]), Path.of(args[1]), Long.parseLong(args[2]), args[3]);
        System.out.println("VISIBILITY_FIXTURE_BUILT");
    }

    public static void create(Path recipe, Path destination, long seed, String levelName) throws Exception {
        if (!levelName.matches("mc2p-visibility-[a-z0-9-]{1,80}")) throw new IllegalArgumentException("invalid fixture name");
        Path target = destination.toAbsolutePath().normalize();
        if (Files.exists(target, LinkOption.NOFOLLOW_LINKS)) throw new FileAlreadyExistsException(target.toString());
        if (!target.getParent().toRealPath().equals(target.getParent())) throw new IllegalArgumentException("indirect output parent");
        NbtCompound root = StringNbtReader.parse(Files.readString(recipe));
        NbtCompound data = root.getCompound("Data");
        if (data.getInt("DataVersion") != 3953 || !data.getCompound("Version").getString("Name").equals("1.21"))
            throw new IllegalArgumentException("fixture recipe must target Minecraft 1.21 data version 3953");
        data.putString("LevelName", levelName);
        data.remove("Player");
        data.put("DragonFight", EnderDragonFight.Data.CODEC.encodeStart(NbtOps.INSTANCE, EnderDragonFight.Data.DEFAULT).getOrThrow());
        data.getCompound("WorldGenSettings").putLong("seed", seed);
        Files.createDirectory(target);
        NbtIo.writeCompressed(root, target.resolve("level.dat"));
        Files.createDirectory(target.resolve("region"));
        Files.createDirectory(target.resolve("entities"));
        for (int chunkX : new int[] {-1, 0}) {
            writeChunk(target, "region", chunkX, 0, terrain(chunkX));
            writeChunk(target, "entities", chunkX, 0, entities(chunkX, seed));
        }
        verifyLevel(target.resolve("level.dat"), seed, levelName);
    }

    private static void verifyLevel(Path level, long seed, String levelName) throws Exception {
        NbtCompound data = NbtIo.readCompressed(level, NbtSizeTracker.of(4194304)).getCompound("Data");
        if (data.getInt("DataVersion") != 3953 || data.getCompound("Version").getInt("Id") != 3953
                || !data.getCompound("Version").getString("Name").equals("1.21")
                || !data.getString("LevelName").equals(levelName)
                || !data.getCompound("WorldGenSettings").contains("seed", NbtElement.LONG_TYPE)
                || data.getCompound("WorldGenSettings").getLong("seed") != seed) {
            throw new IllegalArgumentException("native saved identity differs from fixture manifest");
        }
    }

    private static NbtCompound terrain(int chunkX) {
        NbtCompound chunk = new NbtCompound();
        chunk.putInt("DataVersion", 3953);
        chunk.putInt("xPos", chunkX);
        chunk.putInt("yPos", -4);
        chunk.putInt("zPos", 0);
        chunk.putString("Status", "minecraft:full");
        chunk.putLong("LastUpdate", 0);
        chunk.putLong("InhabitedTime", 0);
        chunk.putBoolean("isLightOn", false); // Let the actual server recompute native lighting.
        NbtList sections = new NbtList();
        var codec = PalettedContainer.createPalettedContainerCodec(Block.STATE_IDS, BlockState.CODEC,
                PalettedContainer.PaletteProvider.BLOCK_STATE, Blocks.AIR.getDefaultState());
        for (int sectionY = -4; sectionY < 20; sectionY++) {
            var states = new PalettedContainer<BlockState>(Block.STATE_IDS, Blocks.AIR.getDefaultState(),
                    PalettedContainer.PaletteProvider.BLOCK_STATE);
            if (sectionY == -4) {
                for (int x = 0; x < 16; x++) for (int z = 0; z < 16; z++) {
                    states.set(x, 0, z, Blocks.BEDROCK.getDefaultState());
                    states.set(x, 1, z, Blocks.DIRT.getDefaultState());
                    states.set(x, 2, z, Blocks.DIRT.getDefaultState());
                    states.set(x, 3, z, Blocks.GRASS_BLOCK.getDefaultState());
                }
                if (chunkX == 0) {
                    states.set(1, 4, 3, Blocks.STONE.getDefaultState());
                    for (int x = 2; x <= 4; x++) for (int y = 4; y <= 7; y++)
                        states.set(x, y, 3, Blocks.STONE.getDefaultState());
                } else {
                    states.set(14, 3, 3, Blocks.DIAMOND_ORE.getDefaultState());
                    states.set(14, 4, 0, Blocks.CHEST.getDefaultState());
                }
            }
            NbtCompound section = new NbtCompound();
            section.putByte("Y", (byte) sectionY);
            section.put("block_states", codec.encodeStart(NbtOps.INSTANCE, states).getOrThrow());
            NbtCompound biomes = new NbtCompound();
            NbtList biomePalette = new NbtList();
            biomePalette.add(NbtString.of("minecraft:plains"));
            biomes.put("palette", biomePalette);
            section.put("biomes", biomes);
            sections.add(section);
        }
        chunk.put("sections", sections);
        chunk.put("Heightmaps", new NbtCompound()); // Native deserializer populates missing required maps.
        chunk.put("block_ticks", new NbtList());
        chunk.put("fluid_ticks", new NbtList());
        chunk.put("PostProcessing", new NbtList());
        NbtCompound structures = new NbtCompound();
        structures.put("starts", new NbtCompound());
        structures.put("References", new NbtCompound());
        chunk.put("structures", structures);
        NbtList blockEntities = new NbtList();
        if (chunkX == -1) {
            NbtCompound chest = new NbtCompound();
            chest.putString("id", "minecraft:chest");
            chest.putInt("x", -2); chest.putInt("y", -60); chest.putInt("z", 0);
            NbtCompound item = new NbtCompound();
            item.putByte("Slot", (byte) 0);
            item.putString("id", "minecraft:stone");
            item.putInt("count", 16);
            NbtList items = new NbtList(); items.add(item);
            chest.put("Items", items);
            blockEntities.add(chest);
        }
        chunk.put("block_entities", blockEntities);
        return chunk;
    }

    private static NbtCompound entities(int chunkX, long seed) {
        NbtCompound chunk = new NbtCompound();
        chunk.putInt("DataVersion", 3953);
        chunk.putIntArray("Position", new int[] {chunkX, 0});
        NbtCompound entity = new NbtCompound();
        boolean anchor = chunkX == 0;
        entity.putString("id", anchor ? "minecraft:armor_stand" : "minecraft:cow");
        entity.put("Pos", doubles(anchor ? 0.5 : -4.5, -60, 6.5));
        entity.put("Motion", doubles(0, 0, 0));
        NbtList rotation = new NbtList(); rotation.add(NbtFloat.of(0)); rotation.add(NbtFloat.of(0));
        entity.put("Rotation", rotation);
        entity.putIntArray("UUID", new int[] {0x4d433250, (int) (seed >>> 32), (int) seed, anchor ? 1 : 2});
        entity.putBoolean("NoGravity", true);
        entity.putBoolean("OnGround", true);
        entity.putBoolean("PersistenceRequired", true);
        entity.putBoolean("NoAI", true);
        entity.putFloat("Health", 20);
        entity.putString("CustomName", "{\"text\":\"" + (anchor ? "visible-anchor" : "target-only-name") + "\"}");
        entity.putBoolean("CustomNameVisible", anchor);
        if (anchor) {
            entity.putBoolean("ShowArms", false);
            NbtCompound sword = new NbtCompound();
            sword.putString("id", "minecraft:diamond_sword"); sword.putInt("count", 1);
            NbtCompound components = new NbtCompound(); components.putInt("minecraft:damage", 137);
            sword.put("components", components);
            NbtList hands = new NbtList(); hands.add(sword); hands.add(new NbtCompound());
            entity.put("HandItems", hands);
        } else {
            // CowEntityRenderer has no held-item/armor feature: cached equipment is not visible.
            NbtCompound axe = new NbtCompound();
            axe.putString("id", "minecraft:iron_axe"); axe.putInt("count", 1);
            NbtList hands = new NbtList(); hands.add(axe); hands.add(new NbtCompound());
            entity.put("HandItems", hands);
        }
        NbtList entities = new NbtList(); entities.add(entity);
        chunk.put("Entities", entities);
        return chunk;
    }

    private static NbtList doubles(double x, double y, double z) {
        NbtList values = new NbtList();
        values.add(NbtDouble.of(x)); values.add(NbtDouble.of(y)); values.add(NbtDouble.of(z));
        return values;
    }

    private static void writeChunk(Path world, String kind, int x, int z, NbtCompound nbt) throws Exception {
        Path directory = world.resolve(kind);
        try (RegionFile region = new RegionFile(new StorageKey("mc2p_visibility_fixture", World.OVERWORLD, kind),
                directory.resolve("r." + Math.floorDiv(x, 32) + "." + Math.floorDiv(z, 32) + ".mca"), directory, true)) {
            try (var output = region.getChunkOutputStream(new ChunkPos(x, z))) { NbtIo.writeCompound(nbt, output); }
            region.sync();
        }
    }
}
