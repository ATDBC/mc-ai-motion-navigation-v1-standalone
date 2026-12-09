import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.mc2p.observation.ClientBlockObservationV3;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Comparator;
import java.util.List;
import net.minecraft.util.math.BlockPos;

/** Production compact encoding at negative, fractional and live maze coordinates. */
public final class CompactAirCoordinateTest {
    public static void main(String[] args) throws Exception {
        double[][] bodies = {
            {-1.2, 64.9, -.1}, {-5633.5, -36.25, -4097.01},
            {.25, 64.125, 3.75}, {5633.5, 36., 4097.5},
            {6145.5, 36., 4097.5}, {5633.530981586329, 36., 4097.592970904446}
        };
        var rows = new JsonArray();
        for (double[] body : bodies) {
            BlockPos origin = BlockPos.ofFloored(body[0], body[1], body[2]);
            var positions = List.of(origin.add(0, 1, 2), origin.add(-1, 2, 3), origin.add(4, 0, 5));
            var row = new JsonObject();
            var position = new JsonArray();
            for (double value : body) position.add(value);
            row.add("body", position);
            row.add("compact", ClientBlockObservationV3.encodeVisibleAirCells(origin, positions));
            var expected = new JsonArray();
            positions.stream().sorted(Comparator.comparingInt(BlockPos::getX)
                    .thenComparingInt(BlockPos::getY).thenComparingInt(BlockPos::getZ)).forEach(cell -> {
                var coordinate = new JsonArray();
                coordinate.add(cell.getX()); coordinate.add(cell.getY()); coordinate.add(cell.getZ());
                expected.add(coordinate);
            });
            row.add("expected", expected);
            rows.add(row);
        }
        Files.writeString(Path.of(args[0]), rows.toString(), StandardCharsets.UTF_8);
        System.out.println("COMPACT_AIR_COORDINATES_OK");
    }
}
