// Copyright ATDev. All Rights Reserved.

#include "RammsNineAxisIMUComponent.h"

#include "RammsSensorUtils.h"

#define LOCTEXT_NAMESPACE "RammsNineAxisIMU"

namespace RammsNineAxisIMU
{
	enum class EReading : uint8
	{
		AccelX, AccelY, AccelZ,
		GyroX, GyroY, GyroZ,
		MagX, MagY, MagZ,
		Roll, Pitch, Heading,
	};

	struct FReadingDesc
	{
		const TCHAR*	   Id;
		FText			   Label;
		ERammsControlUnits Units;
		EReading		   Reading;
	};

	// Units the panel has no suffix for (m/s^2, deg/s, uT) are named in the label instead.
	static const TArray<FReadingDesc>& Readings()
	{
		static const TArray<FReadingDesc> Table = {
			{ TEXT("imu.accel.x"), LOCTEXT("AccelX", "Accel X (m/s²)"), ERammsControlUnits::None, EReading::AccelX },
			{ TEXT("imu.accel.y"), LOCTEXT("AccelY", "Accel Y (m/s²)"), ERammsControlUnits::None, EReading::AccelY },
			{ TEXT("imu.accel.z"), LOCTEXT("AccelZ", "Accel Z (m/s²)"), ERammsControlUnits::None, EReading::AccelZ },
			{ TEXT("imu.gyro.x"), LOCTEXT("GyroX", "Gyro X (deg/s)"), ERammsControlUnits::None, EReading::GyroX },
			{ TEXT("imu.gyro.y"), LOCTEXT("GyroY", "Gyro Y (deg/s)"), ERammsControlUnits::None, EReading::GyroY },
			{ TEXT("imu.gyro.z"), LOCTEXT("GyroZ", "Gyro Z (deg/s)"), ERammsControlUnits::None, EReading::GyroZ },
			{ TEXT("imu.mag.x"), LOCTEXT("MagX", "Mag X (µT)"), ERammsControlUnits::None, EReading::MagX },
			{ TEXT("imu.mag.y"), LOCTEXT("MagY", "Mag Y (µT)"), ERammsControlUnits::None, EReading::MagY },
			{ TEXT("imu.mag.z"), LOCTEXT("MagZ", "Mag Z (µT)"), ERammsControlUnits::None, EReading::MagZ },
			{ TEXT("imu.roll"), LOCTEXT("Roll", "Roll"), ERammsControlUnits::Degrees, EReading::Roll },
			{ TEXT("imu.pitch"), LOCTEXT("Pitch", "Pitch"), ERammsControlUnits::Degrees, EReading::Pitch },
			{ TEXT("imu.heading"), LOCTEXT("Heading", "Heading"), ERammsControlUnits::Degrees, EReading::Heading },
		};
		return Table;
	}
} // namespace RammsNineAxisIMU

URammsNineAxisIMUComponent::URammsNineAxisIMUComponent()
{
	// Light smoothing so the panel is readable: the accelerometer differentiates the
	// physics velocity, which jitters from step to step. Set both to 0 for raw output.
	AccelSmoothingFactor = 0.5f;
	GyroSmoothingFactor = 0.3f;
}

void URammsNineAxisIMUComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	// The base class produces accelerometer / gyroscope / orientation at UpdateRateHz.
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	// Sample the magnetometer alongside, only when the base produced a new sample.
	if (CurrentData.Timestamp == LastSampleTimestamp)
	{
		return;
	}
	LastSampleTimestamp = CurrentData.Timestamp;

	const FVector LocalField = GetComponentQuat().UnrotateVector(GetWorldMagneticField());
	MagneticField = RammsSensorUtils::AddVectorNoise(LocalField + MagHardIronBias, MagNoiseStdDev);
}

FVector URammsNineAxisIMUComponent::GetWorldMagneticField() const
{
	const FVector North = FRotator(0.0f, MagneticNorthYawDeg, 0.0f).Vector();
	const float	  DipRad = FMath::DegreesToRadians(MagneticInclinationDeg);
	// Horizontal part toward north, vertical part down for a positive inclination.
	return MagneticFieldStrength * (FMath::Cos(DipRad) * North - FMath::Sin(DipRad) * FVector::UpVector);
}

float URammsNineAxisIMUComponent::GetHeadingDegrees() const
{
	// Unreal yaw grows clockwise seen from above, as a compass heading does.
	const float Yaw = CurrentData.Orientation.Rotator().Yaw;
	return FRotator::ClampAxis(Yaw - MagneticNorthYawDeg);
}

void URammsNineAxisIMUComponent::DescribeControls(FRammsControlSurface& OutSurface) const
{
	if (!bShowInControlPanel)
	{
		return;
	}

	int32 Order = 0;
	for (const RammsNineAxisIMU::FReadingDesc& R : RammsNineAxisIMU::Readings())
	{
		FRammsControlAxis Axis;
		Axis.Id = FName(R.Id);
		Axis.Group = PanelGroup;
		Axis.DisplayName = R.Label;
		Axis.Kind = ERammsControlKind::Position;
		Axis.Units = R.Units;
		Axis.Range = FVector2D(0.0, 0.0); // unbounded: a reading, never commanded
		Axis.bReadback = true;
		Axis.bReadOnly = true;
		Axis.Order = Order++;
		OutSurface.Add(Axis);
	}
}

bool URammsNineAxisIMUComponent::ReadControl(FName Id, float& OutValue) const
{
	using namespace RammsNineAxisIMU;

	const FReadingDesc* R = Readings().FindByPredicate([Id](const FReadingDesc& D) { return Id == FName(D.Id); });
	if (!R)
	{
		return false;
	}

	const FVector  Accel = GetAccelerationMetersPerSecondSquared();
	const FVector& Gyro = CurrentData.AngularVelocity;
	const FRotator Rot = CurrentData.Orientation.Rotator();

	switch (R->Reading)
	{
		case EReading::AccelX: OutValue = Accel.X; break;
		case EReading::AccelY: OutValue = Accel.Y; break;
		case EReading::AccelZ: OutValue = Accel.Z; break;
		case EReading::GyroX: OutValue = Gyro.X; break;
		case EReading::GyroY: OutValue = Gyro.Y; break;
		case EReading::GyroZ: OutValue = Gyro.Z; break;
		case EReading::MagX: OutValue = MagneticField.X; break;
		case EReading::MagY: OutValue = MagneticField.Y; break;
		case EReading::MagZ: OutValue = MagneticField.Z; break;
		case EReading::Roll: OutValue = Rot.Roll; break;
		case EReading::Pitch: OutValue = Rot.Pitch; break;
		case EReading::Heading: OutValue = GetHeadingDegrees(); break;
		default: return false;
	}
	return true;
}

#undef LOCTEXT_NAMESPACE
