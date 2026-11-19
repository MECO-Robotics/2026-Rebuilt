package frc.robot.util;

import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTableValue;
import java.util.Locale;
import java.util.StringJoiner;

/**
 * Read-only telemetry mirrors for Elastic text widgets, which do not round
 * numbers.
 */
public final class IitsecDisplay {
	private record Reading(String source, String label, int decimals) {
	}

	private static final Reading[] READINGS = {
			new Reading("/AdvantageKit/RealOutputs/IntakeRack/GoalPosition", "IntakeRack/GoalPosition", 3),
			new Reading("/AdvantageKit/RealOutputs/Vision/LastAbsoluteCorrectionAgeSeconds",
					"Vision/LastAbsoluteCorrectionAgeSeconds", 1),
			new Reading("/AdvantageKit/ShooterFlywheel/DesiredVelocity", "ShooterFlywheel/DesiredVelocity", 1),
			new Reading("/AdvantageKit/ShooterFlywheel/Velocity", "ShooterFlywheel/Velocity", 1),
			new Reading("/AdvantageKit/IntakeRack/OutputPosition", "IntakeRack/OutputPosition", 3),
			new Reading("/AdvantageKit/Hood/OutputPosition", "Hood/OutputPosition", 3),
			new Reading("/AdvantageKit/RealOutputs/Conveyor/CommandedVoltage", "Conveyor/CommandedVoltage", 1),
			new Reading("/AdvantageKit/RealOutputs/BottomIndexer/CommandedVoltage", "BottomIndexer/CommandedVoltage",
					1),
			new Reading("/AdvantageKit/RealOutputs/TopIndexer/CommandedVoltage", "TopIndexer/CommandedVoltage", 1),
			new Reading("/AdvantageKit/RealOutputs/IntakeRoller/CommandedVoltage", "IntakeRoller/CommandedVoltage", 1),
			new Reading("/AdvantageKit/RealOutputs/Hood/GoalPosition", "Hood/GoalPosition", 3),
			new Reading("/Pose/Robot", "Pose/Robot", 2),
			new Reading("/AdvantageKit/RealOutputs/ShooterFlywheel/CommandedVoltage",
					"ShooterFlywheel/CommandedVoltage", 1),
			new Reading("/AdvantageKit/ShooterFlywheel/MotorVoltages", "ShooterFlywheel/MotorVoltages", 1),
			new Reading("/AdvantageKit/ShooterFlywheel/MotorCurrents", "ShooterFlywheel/MotorCurrents", 1),
			new Reading("/AdvantageKit/BottomIndexer/Velocity", "BottomIndexer/Velocity", 1),
			new Reading("/AdvantageKit/BottomIndexer/MotorVoltages", "BottomIndexer/MotorVoltages", 1),
			new Reading("/AdvantageKit/BottomIndexer/MotorCurrents", "BottomIndexer/MotorCurrents", 1),
			new Reading("/AdvantageKit/TopIndexer/Velocity", "TopIndexer/Velocity", 1),
			new Reading("/AdvantageKit/TopIndexer/MotorVoltages", "TopIndexer/MotorVoltages", 1),
			new Reading("/AdvantageKit/TopIndexer/MotorCurrents", "TopIndexer/MotorCurrents", 1),
			new Reading("/AdvantageKit/Conveyor/Velocity", "Conveyor/Velocity", 1),
			new Reading("/AdvantageKit/Conveyor/MotorVoltages", "Conveyor/MotorVoltages", 1),
			new Reading("/AdvantageKit/Conveyor/MotorCurrents", "Conveyor/MotorCurrents", 1)};
	private final NetworkTableEntry[] sources = new NetworkTableEntry[READINGS.length];
	private final NetworkTableEntry[] displays = new NetworkTableEntry[READINGS.length];
	private long lastUpdateNanos;

	public IitsecDisplay(NetworkTableInstance instance) {
		for (int i = 0; i < READINGS.length; i++) {
			sources[i] = instance.getEntry(READINGS[i].source());
			displays[i] = instance.getEntry("/SmartDashboard/IITSEC/Display/" + READINGS[i].label());
		}
	}

	/**
	 * Updates at most ten times per second in enabled and disabled modes. Never
	 * writes source topics.
	 */
	public void periodic() {
		long now = System.nanoTime();
		if (now - lastUpdateNanos < 100_000_000L) {
			return;
		}
		lastUpdateNanos = now;
		update();
	}

	void update() {
		for (int i = 0; i < READINGS.length; i++) {
			NetworkTableValue value = sources[i].getValue();
			int decimals = READINGS[i].decimals();
			String text = "—";
			if (value.isDouble()) {
				text = format(value.getDouble(), decimals);
			} else if (value.isDoubleArray()) {
				StringJoiner elements = new StringJoiner(", ", "[", "]");
				for (double element : value.getDoubleArray()) {
					elements.add(format(element, decimals));
				}
				text = elements.toString();
			}
			displays[i].setString(text);
		}
	}

	static String format(double value, int decimals) {
		if (!Double.isFinite(value)) {
			return "—";
		}
		// Avoid displaying negative zero when a tiny negative measurement rounds to
		// zero.
		if (Math.abs(value) < 0.5 / Math.pow(10, decimals)) {
			value = 0.0;
		}
		return String.format(Locale.ROOT, "%." + decimals + "f", value);
	}
}
