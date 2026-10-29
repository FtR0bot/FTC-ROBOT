package org.firstinspires.ftc.teamcode.subsystems;

// Limiteaza cat de repede poate se poate schimba o valoare (de exemplu puterea motoarelor).
// posToNegRateLimitPerSec = viteza maxima de scadere a valorii (unitati pe secunda)
// negToPosRateLimitPerSec = viteza maxima de crestere a valorii (unitati pe secunda)
public class SlewRateLimiter {
    private final double posToNegRateLimitPerSec;
    private final double negToPosRateLimitPerSec;
    private double lastValue = 0.0;
    private long lastTimeNanos = System.nanoTime();

    public SlewRateLimiter(double posToNegRateLimitPerSec, double negToPosRateLimitPerSec) {
        this.posToNegRateLimitPerSec = posToNegRateLimitPerSec;
        this.negToPosRateLimitPerSec = negToPosRateLimitPerSec;
    }

    public double calculate(double input) {
        long now = System.nanoTime();
        double dt = (now - lastTimeNanos) / 1e9;
        lastTimeNanos = now;

        double maxUp = negToPosRateLimitPerSec * dt;
        double maxDown = posToNegRateLimitPerSec * dt;
        double change = input - lastValue;

        if (change > maxUp) {
            change = maxUp;
        } else if (change < -maxDown) {
            change = -maxDown;
        }

        lastValue += change;
        return lastValue;
    }

    public void reset(double value) {
        lastValue = value;
        lastTimeNanos = System.nanoTime();
    }
}
