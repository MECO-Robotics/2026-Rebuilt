package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.networktables.NetworkTableInstance;
import org.junit.jupiter.api.Test;

class IitsecDisplayTest {

	@Test
	void formatsNumbersWithoutNegativeZeroOrNonfiniteValues() {
		assertEquals("42.1", IitsecDisplay.format(42.123456789, 1));
		assertEquals("0.137", IitsecDisplay.format(0.136789, 3));
		assertEquals("-10.0", IitsecDisplay.format(-10, 1));
		assertEquals("0.0", IitsecDisplay.format(-0.00001, 1));
		assertEquals("—", IitsecDisplay.format(Double.NaN, 1));
		assertEquals("—", IitsecDisplay.format(Double.POSITIVE_INFINITY, 1));
	}

	@Test
	void mirrorsScalarsAndArraysWithoutChangingSourceMeasurements() {
		try (NetworkTableInstance instance = NetworkTableInstance.create()) {
			var speed = instance.getEntry("/AdvantageKit/ShooterFlywheel/Velocity");
			var volts = instance.getEntry("/AdvantageKit/BottomIndexer/MotorVoltages");
			speed.setDouble(42.123456789);
			volts.setDoubleArray(new double[]{-9.987654, 10.123456});
			IitsecDisplay display = new IitsecDisplay(instance);
			display.update();
			assertEquals("42.1",
					instance.getEntry("/SmartDashboard/IITSEC/Display/ShooterFlywheel/Velocity").getString("missing"));
			assertEquals("[-10.0, 10.1]", instance
					.getEntry("/SmartDashboard/IITSEC/Display/BottomIndexer/MotorVoltages").getString("missing"));
			assertEquals("—",
					instance.getEntry("/SmartDashboard/IITSEC/Display/Hood/OutputPosition").getString("missing"));
			assertEquals(42.123456789, speed.getDouble(0));
			assertEquals(-9.987654, volts.getDoubleArray(new double[0])[0]);
			speed.setDouble(8.7654321);
			display.update();
			assertEquals("8.8",
					instance.getEntry("/SmartDashboard/IITSEC/Display/ShooterFlywheel/Velocity").getString("missing"));
		}
	}
}
