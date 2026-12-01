// Copyright ATDev. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "RammsControlContributor.h"
#include "RammsIMUSensorComponent.h"
#include "RammsNineAxisIMUComponent.generated.h"

/**
 * A 9-axis IMU: the RammsCore IMU (3-axis accelerometer + 3-axis gyroscope) plus a
 * simulated 3-axis magnetometer measuring a configurable Earth magnetic field.
 *
 * It is also a control contributor: its readings appear as read-only rows in an
 * "IMU" group on the robot's control surface, so the HUD's control panel shows
 * them live with no extra UI code (and scripts can read them by id through the
 * surface: imu.accel.x, imu.gyro.z, imu.mag.y, imu.roll, ...).
 *
 * Frames and units (sensor-local, Unreal axes: +X forward, +Y right, +Z up):
 *  - accelerometer in m/s^2 (specific force: reads about +9.8 on Z when level and still)
 *  - gyroscope in deg/s
 *  - magnetometer in uT
 *  - roll / pitch / heading in degrees (heading measured from magnetic north)
 */
UCLASS(ClassGroup = (Ramms), meta = (BlueprintSpawnableComponent))
class RAMMS_API URammsNineAxisIMUComponent : public URammsIMUSensorComponent, public IRammsControlContributor
{
	GENERATED_BODY()

public:
	URammsNineAxisIMUComponent();

	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

	// ========== Magnetometer ==========

	/** Total strength of the simulated Earth magnetic field (uT). Earth: about 25-65. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "IMU|Magnetometer", meta = (ClampMin = "0.0"))
	float MagneticFieldStrength = 50.0f;

	/** Inclination (dip) of the field below the horizon, in degrees. Positive points down
	 *  (northern hemisphere), negative up (southern hemisphere). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "IMU|Magnetometer", meta = (ClampMin = "-90.0", ClampMax = "90.0", Units = "Degrees"))
	float MagneticInclinationDeg = 60.0f;

	/** World yaw of magnetic north in degrees (0 = world +X). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "IMU|Magnetometer", meta = (Units = "Degrees"))
	float MagneticNorthYawDeg = 0.0f;

	/** Constant hard-iron offset added in the sensor frame (uT). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "IMU|Magnetometer")
	FVector MagHardIronBias = FVector::ZeroVector;

	/** Magnetometer Gaussian noise standard deviation (uT per axis). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "IMU|Magnetometer", meta = (ClampMin = "0.0"))
	float MagNoiseStdDev = 0.0f;

	// ========== Panel ==========

	/** Show the readings as read-only rows on the robot's control panel. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "IMU|Panel")
	bool bShowInControlPanel = true;

	/** Group (panel section) the readings are listed under. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "IMU|Panel")
	FName PanelGroup = TEXT("IMU");

	// ========== State ==========

	/** Latest magnetometer reading in the sensor frame (uT). */
	UPROPERTY(BlueprintReadOnly, Category = "IMU|State")
	FVector MagneticField = FVector::ZeroVector;

	/** Latest accelerometer reading in m/s^2 (sensor frame). */
	UFUNCTION(BlueprintPure, Category = "Ramms|Sensors|IMU")
	FVector GetAccelerationMetersPerSecondSquared() const { return CurrentData.LinearAcceleration / 100.0f; }

	/** Latest gyroscope reading in deg/s (sensor frame). */
	UFUNCTION(BlueprintPure, Category = "Ramms|Sensors|IMU")
	FVector GetAngularVelocityDegreesPerSecond() const { return CurrentData.AngularVelocity; }

	/** Latest magnetometer reading in uT (sensor frame). */
	UFUNCTION(BlueprintPure, Category = "Ramms|Sensors|IMU")
	FVector GetMagneticFieldMicrotesla() const { return MagneticField; }

	/** Heading from magnetic north in degrees, 0..360, clockwise seen from above. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Sensors|IMU")
	float GetHeadingDegrees() const;

	// ========== IRammsControlContributor ==========

	virtual void DescribeControls(FRammsControlSurface& OutSurface) const override;
	virtual bool ApplyControl(FName Id, float Value) override { return false; } // readings only
	virtual bool ReadControl(FName Id, float& OutValue) const override;
	virtual int32 GetControlOrder() const override { return 900; } // after the robot's own controls

private:
	/** The Earth field in world space (uT). */
	FVector GetWorldMagneticField() const;

	/** Timestamp of the base sample the magnetometer was last computed for. */
	float LastSampleTimestamp = -1.0f;
};
