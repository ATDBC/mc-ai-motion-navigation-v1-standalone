package com.mc2p.observation;

/** Subtitle direction and gain bands at the player, independent of the audio listener. */
public final class HeardSoundQuantization {
    private HeardSoundQuantization() {}

    public static Bands classify(double dx, double dy, double dz, double yaw,
                                 double volume, double attenuation, boolean noFalloff) {
        double horizontal = Math.sqrt(dx * dx + dz * dz);
        if (horizontal < 0.5) return null;

        double gain = Math.max(0.0, Math.min(1.0, volume));
        if (!noFalloff) {
            if (attenuation <= 0) return null;
            double radius = Math.max(1.0, volume) * attenuation;
            double distance = Math.sqrt(dx * dx + dy * dy + dz * dz);
            gain *= Math.max(0.0, 1.0 - distance / radius);
        }
        if (!(gain > 0)) return null;

        double radians = Math.toRadians(yaw);
        double sin = Math.sin(radians);
        double cos = Math.cos(radians);
        double forward = -dx * sin + dz * cos;
        double right = -dx * cos - dz * sin;
        String direction;
        // Vanilla draws neither arrow at zero side projection, including directly behind.
        // Ignore roundoff at that zero when the player's yaw rotates the source vector.
        if (forward > 0.5 * horizontal || Math.abs(right) <= 1e-15 * horizontal) {
            direction = "front";
        } else {
            direction = right > 0 ? "right" : "left";
        }
        String loudness = gain >= 2.0 / 3.0 ? "loud" : gain >= 1.0 / 3.0 ? "medium" : "faint";
        return new Bands(direction, loudness);
    }

    public record Bands(String direction, String loudness) {}
}
