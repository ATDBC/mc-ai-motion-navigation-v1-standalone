import com.mc2p.deployment.DeploymentFrameTelemetry;

public final class DeploymentFrameTelemetryTest {
    public static void main(String[] args) {
        DeploymentFrameTelemetry.inputSampled(5, 10_000_000L, 3);
        DeploymentFrameTelemetry.inputSampled(6, 60_000_000L, 3);
        var first = DeploymentFrameTelemetry.sample("jvm:test", 65_000_000L, 66_000_000L, 67_000_000L);
        if (!first.get("clock_id").getAsString().equals("jvm:test")) throw new AssertionError("clock");
        var movements = first.getAsJsonArray("movement_samples");
        if (movements.size() != 2) throw new AssertionError("every movement sample");
        var second = movements.get(1).getAsJsonObject();
        if (second.get("interval_ns").getAsLong() != 50_000_000L
                || second.get("tick_delta").getAsLong() != 1) throw new AssertionError("movement interval");
        if (!DeploymentFrameTelemetry.sample("jvm:test", 70, 71, 72)
                .getAsJsonArray("movement_samples").isEmpty()) throw new AssertionError("incremental report");
        DeploymentFrameTelemetry.inputSampled(7, 110_000_000L, 4);
        var next = DeploymentFrameTelemetry.sample("jvm:test", 115_000_000L, 116_000_000L, 117_000_000L);
        if (next.getAsJsonArray("movement_samples").get(0).getAsJsonObject()
                .get("interval_ns").getAsLong() != 50_000_000L) throw new AssertionError("cross-frame interval");
        System.out.println("DEPLOYMENT_FRAME_TELEMETRY_OK");
    }
}
