#pragma once

#include "CoreMinimal.h"
#include "RingTrack.h"

/**
 * Setup for a Mercedes-AMG GT3. Published: V8 6.2 l, about 650 Nm, six-speed sequential.
 * Everything else (inertia, gearing, springs, aero, tyres) is an engineering estimate: tune here.
 */
struct FGT3Setup
{
	double Mass = 1360.0;                          // kg, with driver and fuel
	FVector Inertia = FVector(550.0, 1750.0, 1950.0); // roll, pitch, yaw (kg m^2)
	double Wheelbase = 2.63;
	double FrontWeight = 0.48;
	double TrackFront = 1.69;
	double TrackRear = 1.66;
	double CgHeight = 0.42;
	double RadiusFront = 0.34;
	double RadiusRear = 0.355;

	double SpringFront = 190000.0, SpringRear = 205000.0;   // N/m at the wheel
	double DamperFront = 10500.0, DamperRear = 11500.0;     // N s/m
	double ArbFront = 90000.0, ArbRear = 55000.0;           // N/m

	double Mu = 1.64;                              // slick peak friction at nominal load
	double RearGrip = 1.04;                        // larger rear tyres
	double LoadSensitivity = 0.10;
	double NominalLoad = 3500.0;
	double PeakSlipRatio = 0.10;
	double PeakSlipAngle = 0.115;                  // rad, about 6.6 degrees
	double RelaxationLength = 0.30;

	double CdA = 1.06;                             // drag coefficient x area
	double ClA = 3.10;                             // downforce coefficient x area
	double AeroFront = 0.43;

	double IdleRpm = 1500.0, RedlineRpm = 7500.0;
	double Gears[6] = { 10.6, 7.9, 6.2, 5.0, 4.15, 3.50 }; // overall ratios
	double ShiftTime = 0.05;
	double DriveEfficiency = 0.90;
	double EngineInertia = 0.18;
	double WheelInertia = 1.6;

	double BrakeTorque = 11000.0;                  // total at full pedal
	double BrakeBias = 0.60;
	double MaxSteer = 0.42;                        // rad at the road wheels
	double DiffPreload = 80.0, DiffLock = 0.22;
};

struct FGT3Input
{
	double Throttle = 0.0;  // 0..1
	double Brake = 0.0;     // 0..1
	double Steer = 0.0;     // -1..1, positive right
	bool bHandbrake = false;
};

struct FGT3Wheel
{
	FVector Mount = FVector::ZeroVector; // body frame, relative to the centre of gravity
	double Omega = 0.0;
	double Compression = 0.0;
	double Drop = 0.42;                  // mount to ground along body down
	double Load = 0.0;
	double SlipRatio = 0.0;
	double SlipAngle = 0.0;
	double Spin = 0.0;                   // visual rotation, rad
	double Steer = 0.0;
	ERingSurface Surface = ERingSurface::Asphalt;
};

/** Self-contained rigid body car model, integrated at a fixed 1 kHz. */
class FGT3Physics
{
public:
	static constexpr double Step = 0.001;

	FGT3Setup Setup;
	FGT3Wheel Wheels[4]; // FL, FR, RL, RR

	FVector Position = FVector::ZeroVector; // centre of gravity, metres
	FQuat Rotation = FQuat::Identity;
	FVector Velocity = FVector::ZeroVector;
	FVector AngularVelocity = FVector::ZeroVector;

	int32 Gear = 1;          // -1 reverse, 1..6
	double Rpm = 1500.0;
	bool bAutomatic = true;
	bool bTractionControl = true;
	bool bAbs = true;
	bool bTcActive = false, bAbsActive = false;
	double LongG = 0.0, LatG = 0.0;

	void Init(const FRingTrack* InTrack);
	void Reset(double S);
	void StepOnce(const FGT3Input& Input);
	void ShiftUp();
	void ShiftDown();

	double ForwardSpeed() const { return FVector::DotProduct(Velocity, Rotation.GetForwardVector()); }
	/** Throttle actually reaching the engine, for sound. */
	double EngineThrottle() const { return ShiftTimer > 0 ? 0.0 : AppliedThrottle; }
	double SpeedKmh() const { return Velocity.Size() * 3.6; }
	double EngineTorque(double AtRpm) const;
	const FRingQuery& Centre() const { return CentreQuery; }

private:
	const FRingTrack* Track = nullptr;
	int32 Hint = INDEX_NONE;
	int32 WheelHint[4] = { INDEX_NONE, INDEX_NONE, INDEX_NONE, INDEX_NONE };
	FRingQuery CentreQuery;
	double ShiftTimer = 0.0;
	double AbsFactor[4] = { 1, 1, 1, 1 };
	double TcFactor = 1.0;
	double AppliedThrottle = 0.0;
};
