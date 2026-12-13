package org.firstinspires.ftc.teamcode.beaver.util;

import org.firstinspires.ftc.teamcode.beaver.command.HardwareManager;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;

public class Assets {
    public static String read(String filename) {
        StringBuilder out = new StringBuilder();

        try (
                InputStream stream = HardwareManager.getContext().getAssets().open(filename);
                BufferedReader reader = new BufferedReader(new InputStreamReader(stream, StandardCharsets.UTF_8))
        ) {

            String line;
            while ((line = reader.readLine()) != null) {
                out.append(line).append('\n');
            }
        } catch (IOException e) {
            e.printStackTrace();
            return null;
        }

        return out.toString();
    }
}
