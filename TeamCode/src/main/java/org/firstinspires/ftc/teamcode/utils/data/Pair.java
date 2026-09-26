package org.firstinspires.ftc.teamcode.utils.data;

public record Pair<K, V> (K one, V two) {
    @Override
    public String toString() {
        return "Pair{" +
                "one=" + one.toString() +
                ", two=" + two.toString() +
                '}';
    }
}
