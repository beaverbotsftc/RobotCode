package org.firstinspires.ftc.teamcode.beaver.util;

public class HugeGrid {
    public final long[] grid;
    public final int[] size;
    public final int precision;

    public HugeGrid(long[] grid, int[] size, int precision) {
        this.grid = grid;
        this.size = size;
        this.precision = precision;

        if (precision < 1 || precision > 64) {
            throw new IllegalArgumentException("Precision must be between 1 and 64, got " + precision);
        }
    }

    public long get(int[] index) {
        long flatIndex = 0;
        for (int i = size.length - 1; i >= 0; i--) {
            flatIndex = flatIndex * size[i] + index[i];
        }

        long bitIndex = flatIndex * precision;
        int wordIndex = (int) (bitIndex / 64);
        int bitOffset = (int) (bitIndex % 64);

        long mask = (precision == 64) ? -1L : (1L << precision) - 1L;
        long value = grid[wordIndex] >>> bitOffset;

        if (bitOffset + precision > 64) {
            value |= grid[wordIndex + 1] << (64 - bitOffset);
        }

        return value & mask;
    }
}
