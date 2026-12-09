import com.mc2p.actions.ClientBehaviorExecutor;
import com.mc2p.actions.ClientUseLease;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import net.minecraft.Bootstrap;
import net.minecraft.SharedConstants;

public final class InstantCrossbowUseTest {
    public static void main(String[] args) throws Exception {
        SharedConstants.createGameVersion();
        Bootstrap.initialize();
        var executor = new ClientBehaviorExecutor();
        Method finish = ClientBehaviorExecutor.class.getDeclaredMethod(
                "finishInstantItemUse", boolean.class, boolean.class, boolean.class);
        finish.setAccessible(true);
        Field itemUse = field("itemUse");
        Field status = field("status");
        Field reason = field("reason");
        // Vanilla 1.21 client: a loaded crossbow use returns CONSUME but the stack stays loaded locally.
        finish.invoke(executor, true, true, false);
        requireReceipt(executor, status, reason, "executed", "item_used_instant");
        var lease = (ClientUseLease<?>) itemUse.get(executor);
        if (lease.hand() != null || lease.cancel(1))
            throw new AssertionError("instant crossbow shot installed a cancellable use lease");

        finish.invoke(executor, false, true, false);
        requireReceipt(executor, status, reason, "rejected", "item_use_not_started");
        finish.invoke(executor, true, false, false);
        requireReceipt(executor, status, reason, "rejected", "item_use_not_started");
        finish.invoke(executor, true, true, true);
        requireReceipt(executor, status, reason, "rejected", "item_use_not_started");
        System.out.println("INSTANT_CROSSBOW_USE_OK");
    }

    private static Field field(String name) throws Exception {
        Field field = ClientBehaviorExecutor.class.getDeclaredField(name);
        field.setAccessible(true);
        return field;
    }

    private static void requireReceipt(ClientBehaviorExecutor executor, Field status, Field reason,
                                       String expectedStatus, String expectedReason) throws Exception {
        if (!expectedStatus.equals(status.get(executor)) || !expectedReason.equals(reason.get(executor)))
            throw new AssertionError(status.get(executor) + ":" + reason.get(executor));
    }
}
