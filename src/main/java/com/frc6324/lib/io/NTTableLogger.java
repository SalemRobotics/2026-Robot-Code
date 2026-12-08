package com.frc6324.lib.io;

import edu.wpi.first.networktables.NetworkTableEvent;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTableListenerPoller;
import edu.wpi.first.networktables.NetworkTableValue;
import java.util.EnumSet;
import org.littletonrobotics.junction.Logger;

public final class NTTableLogger {
  private final NetworkTableListenerPoller poller =
      new NetworkTableListenerPoller(NetworkTableInstance.getDefault());

  public NTTableLogger(String prefix) {
    poller.addListener(new String[] {prefix}, EnumSet.of(NetworkTableEvent.Kind.kValueAll));
  }

  public void periodic() {
    for (NetworkTableEvent event : poller.readQueue()) {
      String key = "NT" + event.valueData.getTopic().getName();
      NetworkTableValue value = event.valueData.value;
      switch (value.getType()) {
        case kBoolean -> Logger.recordOutput(key, value.getBoolean());
        case kInteger -> Logger.recordOutput(key, value.getInteger());
        case kFloat -> Logger.recordOutput(key, value.getFloat());
        case kDouble -> Logger.recordOutput(key, value.getDouble());
        case kString -> Logger.recordOutput(key, value.getString());
        case kRaw -> Logger.recordOutput(key, value.getRaw());
        case kBooleanArray -> Logger.recordOutput(key, value.getBooleanArray());
        case kIntegerArray -> Logger.recordOutput(key, value.getIntegerArray());
        case kFloatArray -> Logger.recordOutput(key, value.getFloatArray());
        case kDoubleArray -> Logger.recordOutput(key, value.getDoubleArray());
        case kStringArray -> Logger.recordOutput(key, value.getStringArray());
        default -> {}
      }
    }
  }
}
