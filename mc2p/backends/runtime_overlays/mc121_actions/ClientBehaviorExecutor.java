package com.mc2p.actions;

import com.google.gson.JsonNull;
import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.mc2p.diagnostics.ClientControlDiagnostics;
import com.mc2p.diagnostics.ClientFtickDiagnostics;
import com.mc2p.observation.ClientObservationCollector;
import java.util.LinkedHashSet;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.gui.screen.ingame.CreativeInventoryScreen;
import net.minecraft.client.gui.screen.ingame.HandledScreen;
import net.minecraft.client.gui.screen.ingame.InventoryScreen;
import net.minecraft.screen.ScreenHandler;
import net.minecraft.screen.slot.SlotActionType;
import net.minecraft.client.input.Input;
import net.minecraft.client.network.ClientPlayerEntity;
import net.minecraft.item.CrossbowItem;
import net.minecraft.item.ItemStack;
import net.minecraft.item.Items;
import net.minecraft.util.Hand;
import net.minecraft.util.math.MathHelper;
import net.minecraft.util.hit.BlockHitResult;
import net.minecraft.util.hit.EntityHitResult;
import net.minecraft.util.hit.HitResult;

/** Shared normal-client behavior executor. Bridges provide only transport/tick lifecycle. */
public final class ClientBehaviorExecutor {
    private record PendingAttack(String episode, long sequence, String entityRef,
                                 float minimumCooldownProgress) {}

    private final ClientRequestGate gate = new ClientRequestGate();
    private final LinkedHashSet<Long> respawnCancelledSequences = new LinkedHashSet<>();
    private long latestObservation = -1;
    private long observationAnchorNs;
    private ClientActionRequest lastRequest;
    private String status = "idle", reason = "none";
    private String executionThread = "none";
    private boolean onClientThread;
    private boolean dispatching;
    private boolean requestAdmitted;
    private boolean requestTimingInstalledThisCall;
    private long keyboardCallbacks, mouseCallbacks;
    private long handledScreenRenderAttempts, handledScreenRenderCompletions;
    private ClientBehaviorInput input;
    private long sampleCountBase;
    private Input previousInput;
    private ClientPlayerEntity inputPlayer;
    private final ClientMiningLoop mining = new ClientMiningLoop();
    private final ClientUseLease<Hand> itemUse = new ClientUseLease<>();
    private ClientMiningDriver miningDriver;
    private boolean miningEnabled;
    private PendingAttack pendingAttack;
    private String actionSchemaVersion = "mc2p.client_action.v1";

    public void configureActionSchema(MinecraftClient client, String schema) {
        requireClientThread(client);
        if (!java.util.Set.of("mc2p.client_action.v1", "mc2p.client_action.v2", "mc2p.client_action.v3")
                .contains(schema))
            throw new IllegalArgumentException("unsupported action schema");
        actionSchemaVersion = schema;
    }

    public void keyboardCallback() { if (dispatching) keyboardCallbacks++; }
    public void mouseCallback() { if (dispatching) mouseCallbacks++; }
    public void handledScreenRenderAttempt() { handledScreenRenderAttempts++; }
    public void handledScreenRenderCompletion() { handledScreenRenderCompletions++; }

    public void reset(MinecraftClient client) {
        requireClientThread(client);
        miningDriver = null;
        mining.reset(() -> {
            releaseInput();
            sampleCountBase = 0;
            pendingAttack = null;
            gate.reset();
            respawnCancelledSequences.clear();
            latestObservation = -1;
            lastRequest = null;
            requestTimingInstalledThisCall = false;
            status = "idle";
            reason = "none";
            keyboardCallbacks = mouseCallbacks = 0;
            handledScreenRenderAttempts = handledScreenRenderCompletions = 0;
        });
    }

    private void requireClientThread(MinecraftClient client) {
        gate.requireOwnerThread();
        if (!client.isOnThread()) throw new IllegalStateException("behavior executed off client thread");
    }

    public void tick(MinecraftClient client) {
        requireClientThread(client);
        itemUse.expire(System.nanoTime(), client.player == inputPlayer && client.player != null
                && client.player.isAlive() && client.player.isUsingItem()
                && client.player.getActiveHand() == itemUse.hand());
        if (client.currentScreen != null) itemUse.stop();
        if (input != null) input.expireOnClientTick();
        if (pendingAttack != null && !gate.leaseActive(System.nanoTime())) {
            pendingAttack = null;
            reject("deadline_exceeded");
        }
        try { mining.expire(!gate.wallClockExpired(System.nanoTime())); }
        finally { if (!mining.active()) miningDriver = null; }
    }

    public void enableMining(MinecraftClient client) { requireClientThread(client); miningEnabled = true; }

    public void onPlayerRespawn(MinecraftClient client) {
        requireClientThread(client);
        var previous = input;
        miningDriver = null;
        mining.reset(() -> {
            if (itemUse.hand() != null) rememberRespawnCancellation(itemUse.owner());
            if (lastRequest != null) {
                gate.cancel(lastRequest.sequence());
                rememberRespawnCancellation(lastRequest.sequence());
            }
            if (previous != null) rememberRespawnCancellation(previous.releaseForRespawn());
            releaseInput();
        });
        if (previous != null || lastRequest != null) acquireInput(client);
        if (previous != null) input.inheritSampleHistory(previous);
        if (miningEnabled) enableMining(client);
    }

    private void rememberRespawnCancellation(long sequence) {
        if (sequence < 0) return;
        respawnCancelledSequences.remove(sequence);
        respawnCancelledSequences.add(sequence);
        if (respawnCancelledSequences.size() > 4) respawnCancelledSequences.removeFirst();
    }

    public void advance(MinecraftClient client) {
        requireClientThread(client);
        dispatching = true;
        try {
            itemUse.endTick();
            mining.advance(gate.leaseActive(System.nanoTime()));
            if (miningEnabled && !mining.active() && client.player != null && client.world != null
                    && client.interactionManager != null && client.currentScreen == null) {
                // Vanilla's unheld path clears screen attack suppression and cancels breaking.
                // Owned input skips handleInputEvents; preserve its release behavior, not its key polling.
                ((ClientBehaviorAccess) client).mc2p$handleBlockBreaking(false);
            }
        }
        finally { dispatching = false; if (!mining.active()) miningDriver = null; }
    }

    private void stopMining() {
        miningDriver = null;
        mining.stop();
    }

    public void execute(MinecraftClient client, byte[] payload) {
        execute(client, payload, false);
    }

    public void execute(MinecraftClient client, byte[] payload, boolean playerRespawned) {
        requireClientThread(client);
        requestTimingInstalledThisCall = false;
        try {
            executeOnce(client, payload, playerRespawned);
        } finally {
            requestTimingInstalledThisCall = false;
        }
    }

    private void executeOnce(MinecraftClient client, byte[] payload, boolean playerRespawned) {
        requestAdmitted = false;
        ClientActionRequest action = ClientActionRequest.decode(payload, actionSchemaVersion);
        lastRequest = action;
        executionThread = Thread.currentThread().getName();
        onClientThread = client.isOnThread();
        long now = System.nanoTime();
        ClientFtickDiagnostics.frameReceived(
                action.episode(), action.observation(), action.sequence(), now);
        long budget = ClientRequestGate.remainingBudget(action.budgetNs(), action.observationBudgetNs(),
                                                         now - observationAnchorNs);
        if (playerRespawned && action.cancel() == null) {
            // Consume the request identity without applying a command based on the old body.
            gate.validate(action.episode(), action.sequence(), action.observation(), latestObservation,
                    budget, action.ticks());
            acquireInput(client);
            status = "pending_confirmation";
            reason = "player_respawned";
            return;
        }
        boolean windowed = action.firstEffectWindow() != null;
        long nextMovementTick = (input == null ? sampleCountBase : input.sampleCount()) + 1L;
        boolean timedAdmission = action.cancel() == null && (windowed || action.safeDefault() != null);
        ClientTimingAdmission.Result timingAdmission = timedAdmission
                ? ClientTimingAdmission.admit(gate, action, latestObservation, budget, now, nextMovementTick)
                : null;
        String denied = action.cancel() == null
                ? (timedAdmission ? timingAdmission.denial()
                   : gate.admit(action.episode(), action.sequence(), action.observation(), latestObservation,
                                budget, action.ticks(), now))
                : gate.validate(action.episode(), action.sequence(), action.observation(), latestObservation,
                                budget, action.ticks());
        if (denied != null) {
            reject(denied, windowed
                    ? ClientTimingAdmission.RejectionDisposition.HOLD_INCUMBENT
                    : ClientTimingAdmission.RejectionDisposition.NONE);
            return;
        }
        requestAdmitted = true;
        if (windowed) {
            if (input == null) acquireInput(client);
            if (client.player == null || client.world == null || client.interactionManager == null) {
                reject("no_world", ClientTimingAdmission.RejectionDisposition.HARD_RELEASE); return;
            }
            if (!client.player.isAlive()) {
                reject("player_dead", ClientTimingAdmission.RejectionDisposition.HARD_RELEASE); return;
            }
            boolean controls = action.forward() != 0 || action.strafe() != 0 || action.jump() || action.sneak()
                    || action.sprint() || action.yawDelta() != 0 || action.pitchDelta() != 0;
            if (controls && client.currentScreen != null) {
                reject("screen_conflict", ClientTimingAdmission.RejectionDisposition.HARD_RELEASE); return;
            }
            if (controls && !ClientOperationCompatibility.allowsControls(action.operationKind())) {
                reject("unsupported_control_operation_combination"); return;
            }
            long deadlineNs = timingAdmission.deadlineNs();
            var window = action.firstEffectWindow();
            ClientTimingSchedule.DefaultPlan nextDefault = null;
            if (action.safeDefault() != null) {
                if (budget < action.requiredSafeDefaultBudgetNs(input.sampleCount() + 1L)) {
                    reject("safe_default_budget_insufficient",
                            ClientTimingAdmission.RejectionDisposition.HOLD_INCUMBENT); return;
                }
                var fallback = action.safeDefault();
                var movement = fallback.movement();
                nextDefault = new ClientTimingSchedule.DefaultPlan(fallback.activationTick(),
                        new ClientTimingSchedule.Movement(movement.forward(), movement.strafe(), movement.jump(),
                                movement.sneak(), movement.sprint()),
                        fallback.validForTicks(), fallback.wallBudgetNs());
            }
            input.stageWindowed(action.episode(), action.sequence(), input.sampleCount(),
                    window.earliestTick(), window.latestTick(),
                    deadlineNs, action.ticks(), action.forward(), action.strafe(), action.jump(), action.sneak(),
                    action.sprint(), action, nextDefault);
            requestTimingInstalledThisCall = true;
            status = "pending_confirmation";
            reason = "window_pending";
            requestAdmitted = false;
            return;
        }
        if (action.cancel() == null) {
            pendingAttack = null;
            if (input != null) input.beginSnapshot();
            if (!action.operationKind().equals("mine_block")) stopMining();
        }
        if (client.player == null || client.world == null || client.interactionManager == null) {
            reject("no_world"); return;
        }
        if (!client.player.isAlive()) { reject("player_dead"); return; }
        if (action.cancel() != null) {
            boolean timingOwned = input != null && input.timingOwns(action.cancel());
            boolean owned = gate.cancel(action.cancel()) || timingOwned;
            boolean useCancelled = itemUse.cancel(action.cancel());
            boolean releasedOnRespawn = respawnCancelledSequences.remove(action.cancel());
            if (owned && input != null) {
                input.clearTiming();
                input.bindAcceptedRequest(action.episode(), action.sequence());
                input.clear();
            }
            if (owned) {
                pendingAttack = null;
                stopMining();
            }
            boolean cancelled = owned || useCancelled || releasedOnRespawn;
            status = cancelled ? "cancelled" : "rejected";
            reason = cancelled ? (playerRespawned ? "player_respawned" : "cancelled_by_request")
                               : "not_current_owner";
            return;
        }
        boolean controls = action.forward() != 0 || action.strafe() != 0 || action.jump() || action.sneak()
                || action.sprint() || action.yawDelta() != 0 || action.pitchDelta() != 0;
        if (controls && client.currentScreen != null) { reject("screen_conflict"); return; }
        if (controls && !ClientOperationCompatibility.allowsControls(action.operationKind())) {
            stopMining();
            reject("unsupported_control_operation_combination"); return;
        }
        if (!gate.leaseActive(System.nanoTime())) { reject("deadline_exceeded"); return; }
        dispatching = true;
        try {
            acquireInput(client);
            if (action.safeDefault() != null) {
                var fallback = action.safeDefault();
                long required = action.requiredSafeDefaultBudgetNs(input.sampleCount() + 1L);
                if (budget < required) { reject("safe_default_budget_insufficient"); return; }
                var movement = fallback.movement();
                input.armDefault(action.episode(), action.sequence(), fallback.activationTick(),
                        movement.forward(), movement.strafe(), movement.jump(), movement.sneak(), movement.sprint(),
                        fallback.validForTicks(), fallback.wallBudgetNs());
                requestTimingInstalledThisCall = true;
            } else {
                input.clearTiming();
            }
            input.set(action.forward(), action.strafe(), action.jump(), action.sneak(), action.sprint());
            dispatchAcceptedEffects(client, action);
            input.bindDispatchedRequest(action.episode(), action.sequence(), status);
        } finally {
            dispatching = false;
        }
    }

    private void dispatchAcceptedEffects(MinecraftClient client, ClientActionRequest action) {
            applyLook(client, action);
            dispatchOperation(client, action);
    }

    private void applyLook(MinecraftClient client, ClientActionRequest action) {
            if (action.yawDelta() != 0 || action.pitchDelta() != 0) {
                client.player.setYaw(MathHelper.wrapDegrees(client.player.getYaw() + action.yawDelta()));
                client.player.setPitch(MathHelper.clamp(client.player.getPitch() + action.pitchDelta(), -90, 90));
                client.gameRenderer.updateCrosshairTarget(1.0f);
                ClientControlDiagnostics.lookApplied(
                        client, action.episode(), action.sequence(), System.nanoTime());
            }
    }

    private void dispatchOperation(MinecraftClient client, ClientActionRequest action) {
            boolean controls = action.forward() != 0 || action.strafe() != 0 || action.jump() || action.sneak()
                    || action.sprint() || action.yawDelta() != 0 || action.pitchDelta() != 0;
            switch (action.operationKind()) {
                case "neutral" -> { status = "executed"; reason = controls ? "controls_applied" : "neutral"; }
                case "open_inventory" -> {
                    if (client.currentScreen instanceof InventoryScreen
                            || client.currentScreen instanceof CreativeInventoryScreen) {
                        status = "executed"; reason = "already_open";
                    } else if (client.currentScreen != null) {
                        reject("screen_conflict");
                    } else if (client.interactionManager.hasRidingInventory()) {
                        // Do not silently replace a personal-inventory request with a mount container.
                        reject("riding_inventory_conflict");
                    } else {
                        client.getTutorialManager().onInventoryOpened();
                        client.setScreen(new InventoryScreen(client.player));
                        status = "executed"; reason = "opened_locally";
                    }
                }
                case "close_screen" -> {
                    if (client.currentScreen == null) {
                        status = "executed"; reason = "already_closed";
                    } else if (client.currentScreen instanceof HandledScreen<?>) {
                        client.currentScreen.close();
                        status = "executed"; reason = "closed_normally";
                    } else {
                        reject("screen_conflict");
                    }
                }
                case "select_hotbar" -> {
                    if (client.currentScreen != null) { reject("screen_conflict"); break; }
                    var player = client.player;
                    var inventory = player.getInventory();
                    int slot = action.operation().get("slot").getAsInt();
                    // Vanilla syncs the slot on the interaction manager tick. The server clears
                    // main-hand use on that packet. End the local lease without sending RELEASE_USE_ITEM.
                    itemUse.abortOnSlotChange(Hand.MAIN_HAND, inventory.selectedSlot, slot, () -> {
                        if (player.isUsingItem() && player.getActiveHand() == Hand.MAIN_HAND)
                            player.clearActiveItem();
                    });
                    inventory.selectedSlot = slot;
                    status = "pending_confirmation"; reason = "selected_locally";
                }
                case "click_slot" -> clickSlot(client, action.operation());
                case "interact_block" -> interactBlock(client, action.operation());
                case "mine_block" -> mineBlock(client, action.operation());
                case "use_item" -> useItem(client, action);
                case "release_use_item" -> {
                    itemUse.stop();
                    status = "pending_confirmation"; reason = "item_use_released";
                }
                case "attack_entity" -> stageAttack(client, action, action.operation());
                default -> reject("unsupported_operation");
            }
    }

    private boolean activateTimedEffects(MinecraftClient client, Object payload) {
        if (!(payload instanceof ClientActionRequest action))
            throw new IllegalStateException("missing pending action payload");
        lastRequest = action;
        // The schedule owns rollback until this callback returns true. Rejection
        // must not clear the incumbent fallback through reject().
        requestAdmitted = false;
        dispatching = true;
        try {
            if (client.player == null || client.world == null || client.interactionManager == null) {
                reject("no_world"); return false;
            }
            if (!client.player.isAlive()) { reject("player_dead"); return false; }
            boolean controls = action.forward() != 0 || action.strafe() != 0 || action.jump() || action.sneak()
                    || action.sprint() || action.yawDelta() != 0 || action.pitchDelta() != 0;
            if (controls && client.currentScreen != null) { reject("screen_conflict"); return false; }
            dispatchOperation(client, action);
            if (status.equals("rejected") || status.equals("operation_rejected")) return false;
            applyLook(client, action);
            input.bindDispatchedRequest(action.episode(), action.sequence(), status);
            return true;
        } finally {
            requestAdmitted = false;
            dispatching = false;
        }
    }

    private void reject(String code) {
        reject(code, ClientTimingAdmission.RejectionDisposition.NONE);
    }

    private void reject(String code, ClientTimingAdmission.RejectionDisposition disposition) {
        pendingAttack = null;
        status = "rejected";
        reason = code;
        if (lastRequest != null && input != null) {
            if (lastRequest.firstEffectWindow() != null) {
                input.reportNotApplied(
                        input.sampleCount() + 1L,
                        lastRequest.episode(), lastRequest.sequence());
            }
            boolean timingInstalled = input.rejectTimingForRequest(
                    lastRequest.sequence(), requestTimingInstalledThisCall);
            if (!timingInstalled && disposition == ClientTimingAdmission.RejectionDisposition.HOLD_INCUMBENT)
                input.holdRejectedResponseForFallback();
            if (requestAdmitted) input.rejectAdmittedRequest(lastRequest.sequence());
        }
        requestAdmitted = false;
    }

    private void rejectAttackOnly(String code) {
        pendingAttack = null;
        if ("screen_conflict".equals(code) || "no_world".equals(code)
                || "player_dead".equals(code) || "deadline_exceeded".equals(code)) {
            reject(code);
            return;
        }
        // The control frame was admitted and may still be sampled this tick.
        // Reject only the guarded attack operation; keep the movement lease and
        // its diagnostic owner so Python can observe the exact applied input.
        status = "operation_rejected";
        reason = code;
        requestAdmitted = false;
    }

    private void mineBlock(MinecraftClient client, JsonObject op) {
        if (!miningEnabled) { reject("unsupported_operation"); return; }
        var target = new ClientBlockGuard.Target(op.get("block_x").getAsInt(), op.get("block_y").getAsInt(),
                op.get("block_z").getAsInt(), op.get("face").getAsString());
        String denied = ClientMiningDriver.denial(client, target);
        if (denied == null && ((ClientBehaviorAccess) client).mc2p$attackCooldown() > 0) denied = "attack_cooldown";
        if (denied != null) { stopMining(); reject(denied); return; }
        if (miningDriver == null || !miningDriver.sameTarget(target) || !miningDriver.valid()) {
            stopMining();
            miningDriver = new ClientMiningDriver(client, target);
            mining.request(miningDriver);
        }
        status = "pending_confirmation";
        reason = "mining_requested";
    }

    private void interactBlock(MinecraftClient client, JsonObject op) {
        if (client.currentScreen != null) { reject("screen_conflict"); return; }
        if (client.player.isRiding()) { reject("riding_conflict"); return; }
        if (client.player.isUsingItem()) { reject("item_use_in_progress"); return; }
        if (client.interactionManager.isBreakingBlock()) { reject("block_break_in_progress"); return; }
        ClientBehaviorAccess access = (ClientBehaviorAccess) client;
        if (access.mc2p$itemUseCooldown() > 0) { reject("use_cooldown"); return; }
        // Refresh even for a neutral look request: other entities/world changes can occlude the old hit.
        client.gameRenderer.updateCrosshairTarget(1.0f);
        BlockHitResult hit = client.crosshairTarget instanceof BlockHitResult block
                && block.getType() == HitResult.Type.BLOCK ? block : null;
        var expected = new ClientBlockGuard.Target(op.get("block_x").getAsInt(), op.get("block_y").getAsInt(),
                op.get("block_z").getAsInt(), op.get("face").getAsString());
        var actual = hit == null ? null : new ClientBlockGuard.Target(hit.getBlockPos().getX(),
                hit.getBlockPos().getY(), hit.getBlockPos().getZ(), hit.getSide().asString());
        String denied = ClientBlockGuard.validate(expected, actual,
                hit == null ? 0 : client.player.getCameraPosVec(1.0f).distanceTo(hit.getPos()),
                client.player.getBlockInteractionRange());
        if (denied != null) { reject(denied); return; }
        if (!client.world.getWorldBorder().contains(hit.getBlockPos())) { reject("outside_world_border"); return; }
        if (!gate.leaseActive(System.nanoTime())) { reject("deadline_exceeded"); return; }
        // Vanilla selects main/off hand, normal interactBlock/item fallback, cooldown and swing.
        // A chest screen can only arrive through the server's normal handler-open packet.
        var player = client.player;
        var manager = client.interactionManager;
        boolean released = ClientUsePulse.dispatch(access::mc2p$useItem,
                () -> client.player == player && player.isUsingItem(), () -> manager.stopUsingItem(player));
        status = "pending_confirmation";
        reason = released ? "block_use_dispatched_sustained_fallback_released" : "block_use_dispatched";
    }

    private void useItem(MinecraftClient client, ClientActionRequest action) {
        if (client.currentScreen != null) { reject("screen_conflict"); return; }
        if (client.interactionManager.isBreakingBlock()) { reject("block_break_in_progress"); return; }
        var player = client.player;
        var manager = client.interactionManager;
        Hand hand = action.operation().get("hand").getAsString().equals("off_hand")
                ? Hand.OFF_HAND : Hand.MAIN_HAND;
        long now = System.nanoTime();
        long budget = gate.remainingWallBudgetNs(now);
        if (budget <= 0) { reject("deadline_exceeded"); return; }
        if (itemUse.hand() == null) {
            if (player.isUsingItem()) { reject("item_use_in_progress"); return; }
            boolean wasCharged = isLoadedCrossbow(player.getStackInHand(hand));
            var result = manager.interactItem(player, hand);
            if (result.shouldSwingHand()) player.swingHand(hand);
            if (!player.isUsingItem() || player.getActiveHand() != hand) {
                finishInstantItemUse(wasCharged, result.isAccepted(), player.isUsingItem());
                return;
            }
        }
        // Skipping handleInputEvents also skips its !useKey stopUsingItem branch.
        // Vanilla ticks the active item normally, so renewal needs no use packet or key event.
        if (!itemUse.install(hand, action.sequence(), now, budget, action.ticks(),
                () -> {
                    if (client.player == player && player.isUsingItem() && player.getActiveHand() == hand)
                        manager.stopUsingItem(player);
                })) {
            reject("item_use_hand_conflict"); return;
        }
        status = "pending_confirmation";
        reason = "item_use_held";
    }

    private static boolean isLoadedCrossbow(ItemStack stack) {
        return stack.isOf(Items.CROSSBOW) && CrossbowItem.isCharged(stack);
    }

    // The client never unloads: vanilla clears CHARGED_PROJECTILES on the server and syncs it back.
    // This receipt only proves the shot was dispatched; observation confirms unload, arrow and hit.
    private void finishInstantItemUse(boolean wasCharged, boolean accepted, boolean usingItem) {
        if (wasCharged && accepted && !usingItem) {
            status = "executed";
            reason = "item_used_instant";
        } else {
            reject("item_use_not_started");
        }
    }

    private String attackDenial(MinecraftClient client, PendingAttack attack) {
        if (client.currentScreen != null) return "screen_conflict";
        if (client.player == null || client.world == null || client.interactionManager == null) return "no_world";
        if (!client.player.isAlive()) return "player_dead";
        if (client.player.isRiding()) return "riding_conflict";
        if (client.player.isUsingItem()) return "item_use_in_progress";
        if (client.interactionManager.isBreakingBlock()) return "block_break_in_progress";
        ClientBehaviorAccess access = (ClientBehaviorAccess) client;
        if (access.mc2p$attackCooldown() > 0) return "attack_click_cooldown";
        if (!ClientOperationCompatibility.cooldownSatisfied(
                client.player.getAttackCooldownProgress(0.0f), attack.minimumCooldownProgress()))
            return "attack_strength_cooldown";
        client.gameRenderer.updateCrosshairTarget(1.0f);
        EntityHitResult hit = client.crosshairTarget instanceof EntityHitResult entity
                && entity.getType() == HitResult.Type.ENTITY ? entity : null;
        String actualTrack = hit == null ? null
                : ClientObservationCollector.currentTrackId(hit.getEntity());
        String denied = ClientEntityGuard.validate(
                attack.entityRef(), actualTrack,
                hit == null ? 0.0 : client.player.getCameraPosVec(1.0f).distanceTo(hit.getPos()),
                client.player.getEntityInteractionRange());
        if (denied != null) return denied;
        return gate.leaseActive(System.nanoTime()) ? null : "deadline_exceeded";
    }

    private void stageAttack(MinecraftClient client, ClientActionRequest action, JsonObject op) {
        var attack = new PendingAttack(action.episode(), action.sequence(),
                op.get("entity_ref").getAsString(),
                op.get("minimum_cooldown_progress").getAsFloat());
        String denied = attackDenial(client, attack);
        if (denied != null) { rejectAttackOnly(denied); return; }
        pendingAttack = attack;
        status = "pending_confirmation";
        reason = "entity_attack_scheduled";
    }

    private void dispatchPendingAttack(MinecraftClient client) {
        PendingAttack attack = pendingAttack;
        if (attack == null) return;
        pendingAttack = null;
        String denied = attackDenial(client, attack);
        if (denied != null) { rejectAttackOnly(denied); return; }
        dispatching = true;
        try {
        // Vanilla returns false after a normal entity attack; this boolean is
        // the block-breaking continuation signal, not dispatch confirmation.
            ((ClientBehaviorAccess) client).mc2p$attack();
            ClientControlDiagnostics.attackDispatched(
                    client, attack.episode(), attack.sequence(), System.nanoTime(),
                    attack.entityRef());
            status = "pending_confirmation";
            reason = "entity_attack_dispatched";
            requestAdmitted = false;
        } finally {
            dispatching = false;
        }
    }

    private void acquireInput(MinecraftClient client) {
        if (inputPlayer == client.player && input != null && inputPlayer.input == input) return;
        releaseInput();
        inputPlayer = client.player;
        previousInput = inputPlayer.input;
        final var world = client.world;
        input = new ClientBehaviorInput(gate, System::nanoTime, () ->
                client.player == inputPlayer && client.world == world && inputPlayer.isAlive()
                && client.currentScreen == null,
                () -> ClientObservationCollector.diagnosticSampleClock().sampledAtMonotonicNs(),
                () -> dispatchPendingAttack(client),
                payload -> activateTimedEffects(client, payload),
                sample -> {
                    if (sample.episodeId() != null) ClientControlDiagnostics.inputConsumed(
                            client, sample.episodeId(), sample.requestSequenceId(),
                            sample.sampledAtJvmNs(), sample.state(), sample.forward(),
                            sample.strafe(), sample.jump(), sample.sneak(), sample.sprint());
                }, sampleCountBase);
        input.setTimingRejectionObserver(this::rejectTiming);
        inputPlayer.input = input;
    }

    private void rejectTiming(String code) {
        pendingAttack = null;
        status = "rejected";
        reason = code;
        if (lastRequest != null && lastRequest.firstEffectWindow() != null && input != null) {
            input.reportNotApplied(
                    input.sampleCount() + 1L,
                    lastRequest.episode(), lastRequest.sequence());
        }
        requestAdmitted = false;
    }

    private void releaseInput() {
        itemUse.stop();
        pendingAttack = null;
        if (input != null) {
            sampleCountBase = Math.max(sampleCountBase, input.sampleCount());
            input.clear();
            input.clearTiming();
        }
        if (inputPlayer != null && inputPlayer.input == input) inputPlayer.input = previousInput;
        input = null; inputPlayer = null; previousInput = null;
    }

    private void clickSlot(MinecraftClient client, JsonObject op) {
        if (!(client.currentScreen instanceof HandledScreen<?> screen)
                || client.currentScreen instanceof CreativeInventoryScreen) {
            reject("screen_conflict"); return;
        }
        ScreenHandler handler = screen.getScreenHandler();
        if (handler != client.player.currentScreenHandler) { reject("stale_handler"); return; }
        if (client.player.isSpectator()) { reject("spectator_read_only"); return; }
        int slot = op.get("slot").getAsInt();
        boolean enabled = slot >= 0 && slot < handler.slots.size() && handler.getSlot(slot).isEnabled();
        String denied = ClientSlotGuard.validate(op.get("gui_session_id").getAsString(),
                op.get("sync_id").getAsInt(), op.get("expected_revision").getAsInt(), slot,
                ClientObservationCollector.currentGuiSessionId(client), handler.syncId,
                handler.getRevision(), handler.slots.size(), enabled);
        if (denied != null) { reject(denied); return; }
        if (!handler.canUse(client.player)) { reject("container_unavailable"); return; }
        if (!gate.leaseActive(System.nanoTime())) { reject("deadline_exceeded"); return; }
        SlotActionType type = SlotActionType.valueOf(op.get("click_type").getAsString().toUpperCase(java.util.Locale.ROOT));
        // Vanilla owns prediction, canTake/canInsert restrictions, revision and packet contents.
        // Do not mutate stacks or manufacture a ScreenHandler/ClickSlotC2SPacket here.
        client.interactionManager.clickSlot(handler.syncId, slot, op.get("button").getAsInt(), type, client.player);
        status = "pending_confirmation";
        reason = "slot_click_sent";
    }

    public JsonObject observe(MinecraftClient client, long generation) {
        requireClientThread(client);
        if (generation == 0) reset(client);
        latestObservation = generation;
        observationAnchorNs = System.nanoTime();
        if (lastRequest != null && status.equals("executed")) {
            boolean open = client.currentScreen instanceof InventoryScreen
                    || client.currentScreen instanceof CreativeInventoryScreen;
            if (lastRequest.operationKind().equals("open_inventory") && open
                    || lastRequest.operationKind().equals("close_screen") && client.currentScreen == null) {
                status = "confirmed_local";
            }
        }
        JsonObject result = new JsonObject();
        result.addProperty("schema_version", actionSchemaVersion.equals("mc2p.client_action.v3")
                ? "mc2p.client_action_receipt.v5" : actionSchemaVersion.equals("mc2p.client_action.v2")
                ? "mc2p.client_action_receipt.v4" : "mc2p.client_action_receipt.v3");
        result.addProperty("generation_id", generation);
        result.addProperty("execution_path", "client_behavior_v1");
        result.add("episode_id", lastRequest == null ? JsonNull.INSTANCE
                : new com.google.gson.JsonPrimitive(lastRequest.episode()));
        result.add("request_sequence_id", lastRequest == null ? JsonNull.INSTANCE
                : new com.google.gson.JsonPrimitive(lastRequest.sequence()));
        result.addProperty("status", status);
        result.addProperty("reason", reason);
        result.addProperty("execution_thread", executionThread);
        result.addProperty("on_client_thread", onClientThread);
        result.addProperty("execution_phase", "client_tick_action_boundary");
        result.addProperty("world_tick", client.world == null ? 0L : client.world.getTime());
        result.addProperty("action_keyboard_callbacks", keyboardCallbacks);
        result.addProperty("action_mouse_callbacks", mouseCallbacks);
        result.addProperty("handled_screen_render_attempts", handledScreenRenderAttempts);
        result.addProperty("handled_screen_render_completions", handledScreenRenderCompletions);
        result.addProperty("input_samples", input == null ? sampleCountBase : input.sampleCount());
        result.addProperty("leased_input_samples", input == null ? 0 : input.leasedSampleCount());
        result.addProperty("dropped_input_samples", input == null ? 0 : input.droppedSampleCount());
        result.addProperty("oldest_retained_input_tick",
                input == null ? 0 : input.oldestRetainedMovementTick());
        var applications = new JsonArray();
        for (var sample : input == null ? java.util.List.<ClientBehaviorInput.Sample>of()
                                        : input.drainSamples()) {
            var applied = new JsonObject();
            applied.addProperty("schema_version", "mc2p.input-application.v1");
            applied.addProperty("movement_tick_id", sample.movementTickId());
            if (sample.episodeId() == null || sample.requestSequenceId() < 0) {
                applied.add("episode_id", JsonNull.INSTANCE);
                applied.add("request_sequence_id", JsonNull.INSTANCE);
            } else {
                applied.addProperty("episode_id", sample.episodeId());
                applied.addProperty("request_sequence_id", sample.requestSequenceId());
            }
            applied.addProperty("sampled_at_jvm_ns", sample.sampledAtJvmNs());
            applied.addProperty("state", sample.state());
            applied.addProperty("forward", sample.forward());
            applied.addProperty("strafe", sample.strafe());
            applied.addProperty("jump", sample.jump());
            applied.addProperty("sneak", sample.sneak());
            applied.addProperty("sprint", sample.sprint());
            applications.add(applied);
        }
        result.add("input_applications", applications);
        if (actionSchemaVersion.equals("mc2p.client_action.v2")
                || actionSchemaVersion.equals("mc2p.client_action.v3")) {
            var timingEvents = new JsonArray();
            for (var event : input == null ? java.util.List.<ClientTimingSchedule.Event>of()
                                           : input.drainTimingEvents()) {
                var item = new JsonObject();
                item.addProperty("status", event.status());
                item.addProperty("movement_tick_id", event.movementTickId());
                item.addProperty("episode_id", event.episodeId());
                item.addProperty("request_sequence_id", event.requestSequenceId());
                timingEvents.add(item);
            }
            result.add("timing_events", timingEvents);
        }
        if (lastRequest != null) {
            var lastSample = input == null ? null : input.lastSample();
            ClientFtickDiagnostics.observationSent(
                    lastRequest.episode(), lastRequest.observation(),
                    lastRequest.sequence(), generation,
                    lastSample == null ? null : lastSample.movementTickId(),
                    System.nanoTime());
        }
        return result;
    }

    /** A transport must not acknowledge a coupled operation before its input sample. */
    public boolean receiptReady() {
        gate.requireOwnerThread();
        return pendingAttack == null && (input == null || input.timingResponseReady());
    }
}
