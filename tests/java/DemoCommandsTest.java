import com.mc2p.democontrol.DemoCommands;
import com.mojang.brigadier.CommandDispatcher;
import com.mojang.brigadier.exceptions.CommandSyntaxException;
import com.mojang.brigadier.suggestion.Suggestion;
import net.fabricmc.fabric.api.client.command.v2.FabricClientCommandSource;
import net.minecraft.text.Text;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.TreeSet;

public class DemoCommandsTest {
    public static void main(String[] args) throws Exception {
        var dispatcher = new CommandDispatcher<FabricClientCommandSource>();
        var submitted = new ArrayList<DemoCommands.DemoCommand>();
        DemoCommands.register(dispatcher, submitted::add);
        String[] commands = {"bot follow start", "bot follow stop", "bot follow status", "bot demo stop",
            "bot restart", "bot melee zombie", "bot melee stop", "bot status"};
        String[] kinds = {"follow_start", "follow_stop", "follow_status", "demo_stop",
            "scene_restart", "melee_zombie", "melee_stop", "status"};
        for (int i = 0; i < commands.length; i++) {
            dispatcher.execute(commands[i], null);
            if (!submitted.getLast().equals(new DemoCommands.DemoCommand(kinds[i], null, null)))
                throw new AssertionError("wrong command");
        }
        for (String scene : new String[]{"flat", "corner", "stairs", "ledge", "corridor"}) {
            dispatcher.execute("bot scene " + scene, null);
            if (!submitted.getLast().equals(new DemoCommands.DemoCommand("scene_select", null, null, scene)))
                throw new AssertionError("wrong scene");
        }
        for (String mode : new String[]{"slow", "normal", "fast", "max", "auto"}) {
            dispatcher.execute("bot follow mode " + mode, null);
            if (!submitted.getLast().kind().equals("follow_mode") || !submitted.getLast().mode().equals(mode))
                throw new AssertionError("wrong fixed/auto mode");
        }
        for (double distance : new double[]{1.5, 3, 6}) {
            dispatcher.execute("bot follow distance " + distance, null);
            if (submitted.getLast().distanceBlocks() != distance) throw new AssertionError("wrong distance");
        }
        var expectedSuggestions = new TreeSet<String>();
        expectedSuggestions.add("list");
        for (String line : args) {
            String name = line.split(" - ", 2)[0];
            expectedSuggestions.add(name);
            dispatcher.execute("bot fight " + name, null);
            if (!submitted.getLast().equals(new DemoCommands.DemoCommand("fight_select", null, null, name)))
                throw new AssertionError("wrong fight: " + name);
        }
        var suggestions = dispatcher.getCompletionSuggestions(dispatcher.parse("bot fight ", null)).get();
        var actualSuggestions = new TreeSet<>(suggestions.getList().stream().map(Suggestion::getText).toList());
        if (!expectedSuggestions.equals(actualSuggestions)) throw new AssertionError("wrong fight completion");
        int count = submitted.size();
        var feedback = new ArrayList<String>();
        var source = (FabricClientCommandSource) Proxy.newProxyInstance(
            FabricClientCommandSource.class.getClassLoader(), new Class<?>[]{FabricClientCommandSource.class},
            (proxy, method, arguments) -> {
                if (!method.getName().equals("sendFeedback")) throw new AssertionError(method.getName());
                feedback.add(((Text) arguments[0]).getString());
                return null;
            });
        dispatcher.execute("bot fight list", source);
        if (!feedback.equals(Arrays.asList(args))) throw new AssertionError("wrong fight help: " + feedback);
        for (String bad : new String[]{"bot tp", "bot follow mode turbo", "bot follow distance 1.49",
                "bot follow distance 6.01", "bot follow distance NaN", "bot follow start extra", "bot follow",
                "bot scene", "bot scene desert", "bot scene flat extra", "bot melee",
                "bot melee skeleton", "bot melee zombie extra", "bot restart extra", "bot status extra",
                "bot fight", "bot fight flat", "bot fight mixed extra", "bot fight list extra"}) {
            try { dispatcher.execute(bad, null); throw new AssertionError("bad command accepted: " + bad); }
            catch (CommandSyntaxException expected) {}
        }
        if (count != submitted.size()) throw new AssertionError("invalid command emitted intent");
        System.out.println("DEMO_COMMANDS_OK");
    }
}
