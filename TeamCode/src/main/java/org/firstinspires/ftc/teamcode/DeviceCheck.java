package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.Set;
import java.util.TreeSet;

/*
 * DeviceCheck - explains WHY a servo the code asks for was not found, so the Driver Hub
 * says what to fix in the configuration instead of just "not found".
 */
public final class DeviceCheck {

    private DeviceCheck() {}

    /** Short Spanish explanation of why hardwareMap has no positional Servo with this name. */
    public static String whyNoServo(HardwareMap hw, String name) {
        try {
            if (hw.tryGet(CRServo.class, name) != null) {
                return "'" + name + "' esta como Continuous Rotation Servo: cambia su tipo a Servo";
            }
            HardwareDevice other = hw.tryGet(HardwareDevice.class, name);
            if (other != null) {
                return "'" + name + "' existe pero es otro tipo (" + other.getDeviceName() + "): cambialo a Servo";
            }
            Set<String> servos = new TreeSet<>();
            servos.addAll(hw.getAllNames(Servo.class));
            servos.addAll(hw.getAllNames(CRServo.class));
            for (String configured : servos) {
                if (normalize(configured).equals(normalize(name))) {
                    return "en la configuracion dice '" + configured + "' (espacio, mayuscula o l en vez de 1):"
                            + " escribelo exacto '" + name + "'";
                }
            }
            return "'" + name + "' no esta en la configuracion activa. Servos que si estan: " + join(servos);
        } catch (RuntimeException e) {
            return "'" + name + "' no encontrado";
        }
    }

    /** Catches the usual typing slips: spaces, capitals, l vs 1, O vs 0, - vs _. */
    private static String normalize(String s) {
        return s.trim().toLowerCase().replace(' ', '_').replace('-', '_').replace('l', '1').replace('o', '0');
    }

    private static String join(Set<String> names) {
        if (names.isEmpty()) return "(ninguno)";
        StringBuilder sb = new StringBuilder();
        for (String n : names) sb.append(sb.length() == 0 ? "" : ", ").append('\'').append(n).append('\'');
        return sb.toString();
    }
}
