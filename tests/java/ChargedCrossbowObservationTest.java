import com.google.gson.JsonObject;
import com.mc2p.observation.ClientObservationCollector;
import java.lang.reflect.Method;
import java.util.List;
import net.minecraft.Bootstrap;
import net.minecraft.SharedConstants;
import net.minecraft.component.DataComponentTypes;
import net.minecraft.component.type.ChargedProjectilesComponent;
import net.minecraft.item.ItemStack;
import net.minecraft.item.Items;

public final class ChargedCrossbowObservationTest {
    public static void main(String[] args) throws Exception {
        SharedConstants.createGameVersion();
        Bootstrap.initialize();
        Method inventory = ClientObservationCollector.class.getDeclaredMethod("inventoryItem", ItemStack.class);
        inventory.setAccessible(true);
        Method visible = ClientObservationCollector.class.getDeclaredMethod("visibleEquipmentItem", ItemStack.class);
        visible.setAccessible(true);
        Method gui = ClientObservationCollector.class.getDeclaredMethod("item", ItemStack.class);
        gui.setAccessible(true);
        ItemStack crossbow = new ItemStack(Items.CROSSBOW);
        ItemStack bow = new ItemStack(Items.BOW);
        ItemStack arrow = new ItemStack(Items.ARROW);
        String key = "charged_projectile_count";
        requireAbsent(inventory, crossbow, key);
        requireAbsent(inventory, ItemStack.EMPTY, key);
        ChargedProjectilesComponent projectiles = ChargedProjectilesComponent.of(List.of(
                arrow, arrow.copy(), new ItemStack(Items.FIREWORK_ROCKET)));
        crossbow.set(DataComponentTypes.CHARGED_PROJECTILES, projectiles);
        if (((JsonObject) inventory.invoke(null, crossbow)).get(key).getAsInt() != 3)
            throw new AssertionError("charged projectile count did not include all loaded projectiles");
        bow.set(DataComponentTypes.CHARGED_PROJECTILES, projectiles);
        requireAbsent(inventory, bow, key);
        requireAbsent(visible, crossbow, key);
        requireAbsent(gui, crossbow, key);
        System.out.println("CHARGED_CROSSBOW_OBSERVATION_OK");
    }

    private static void requireAbsent(Method project, ItemStack stack, String key) throws Exception {
        if (((JsonObject) project.invoke(null, stack)).has(key))
            throw new AssertionError(project.getName() + " exposed " + key + " for " + stack);
    }
}
