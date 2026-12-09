import java.nio.file.*;
import java.nio.charset.StandardCharsets;
import java.util.UUID;
import net.minecraft.nbt.*;

/** Offline demo-only normal player initializer, never part of the actor or a server mod. */
public final class VisualViewerInitializer {
    private static UUID id(String name) {
        return UUID.nameUUIDFromBytes(("OfflinePlayer:"+name).getBytes(StandardCharsets.UTF_8));
    }
    public static void main(String[] args) throws Exception {
        if (args.length != 2) throw new IllegalArgumentException("fresh demo world and seed required");
        Path world = Path.of(args[0]); long seed = Long.parseLong(args[1]);
        if (seed < 21001 || seed > 21003) throw new IllegalArgumentException("undeclared seed");
        NbtCompound level = NbtIo.readCompressed(world.resolve("level.dat"),NbtSizeTracker.of(4194304)).getCompound("Data");
        if (!level.getString("LevelName").equals("mc2p-follow-"+seed+"-moving") || level.getBoolean("allowCommands"))
            throw new IllegalArgumentException("not a fresh declared demo world");
        NbtCompound player = NbtIo.readCompressed(world.resolve("playerdata/"+id("MC2PLeader")+".dat"),NbtSizeTracker.of(4194304));
        if (!player.getUuid("UUID").equals(id("MC2PLeader")) || player.getInt("playerGameType") != 0
                || !player.getList("Inventory",NbtElement.COMPOUND_TYPE).isEmpty())
            throw new IllegalArgumentException("unexpected source player state");
        player.putUuid("UUID",id("MC2PViewer"));
        NbtList position = new NbtList();
        for (double value: new double[]{12.5+seed-21001,-60,4.5}) position.add(NbtDouble.of(value));
        player.put("Pos",position);
        NbtList rotation = new NbtList(); rotation.add(NbtFloat.of(90)); rotation.add(NbtFloat.of(0));
        player.put("Rotation",rotation);
        Path target = world.resolve("playerdata/"+id("MC2PViewer")+".dat");
        if (Files.exists(target,LinkOption.NOFOLLOW_LINKS)) throw new FileAlreadyExistsException(target.toString());
        NbtIo.writeCompressed(player,target);
        if (!NbtIo.readCompressed(target,NbtSizeTracker.of(4194304)).equals(player))
            throw new IllegalArgumentException("viewer NBT round trip changed");
        System.out.println("VISUAL_VIEWER_FIXTURE_OK");
    }
}
