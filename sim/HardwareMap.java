package com.qualcomm.robotcore.hardware;

import java.util.HashMap;
import java.util.Map;

/** SIM STUB. get() throws if a device is missing (like the real one), tryGet() returns null. */
public class HardwareMap {
    private final Map<String, Object> devices = new HashMap<>();

    public void put(String name, Object device) { devices.put(name, device); }

    public <T> T tryGet(Class<? extends T> cls, String name) {
        Object d = devices.get(name);
        if (d == null || !cls.isInstance(d)) return null;
        return cls.cast(d);
    }

    public <T> T get(Class<? extends T> cls, String name) {
        T d = tryGet(cls, name);
        if (d == null) throw new IllegalArgumentException("Unable to find a hardware device with name \"" + name + "\" and type " + cls.getSimpleName());
        return d;
    }
}
