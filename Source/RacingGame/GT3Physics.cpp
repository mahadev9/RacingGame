#include "GT3Physics.h"

namespace
{
	constexpr double Gravity = 9.81;
	constexpr double AirDensity = 1.18;

	// Simplified magic formula: peak of 1 at normalised slip 1, falling to about 0.8 when sliding.
	double TyreCurve(double Sigma)
	{
		constexpr double C = 1.4;
		constexpr double B = 2.07;
		return FMath::Sin(C * FMath::Atan(B * Sigma));
	}
}

void FGT3Physics::Init(const FRingTrack* InTrack)
{
	Track = InTrack;
	const double A = Setup.Wheelbase * (1.0 - Setup.FrontWeight); // CG to front axle
	const double B = Setup.Wheelbase - A;
	Wheels[0].Mount = FVector(A, -Setup.TrackFront / 2, 0);
	Wheels[1].Mount = FVector(A, Setup.TrackFront / 2, 0);
	Wheels[2].Mount = FVector(-B, -Setup.TrackRear / 2, 0);
	Wheels[3].Mount = FVector(-B, Setup.TrackRear / 2, 0);
}

void FGT3Physics::Reset(double S)
{
	FVector Pos, Tan;
	Track->PointAt(S, Pos, Tan);
	Position = Pos + FVector(0, 0, Setup.CgHeight + 0.01);
	Rotation = FRotationMatrix::MakeFromXZ(Tan, FVector::UpVector).ToQuat();
	Velocity = FVector::ZeroVector;
	AngularVelocity = FVector::ZeroVector;
	Gear = 1;
	Rpm = Setup.IdleRpm;
	ShiftTimer = 0;
	LongG = LatG = 0;
	TcFactor = 1;
	Hint = INDEX_NONE;
	for (int32 i = 0; i < 4; ++i)
	{
		WheelHint[i] = INDEX_NONE;
		AbsFactor[i] = 1;
		Wheels[i].Omega = 0;
		Wheels[i].SlipAngle = 0;
		Wheels[i].SlipRatio = 0;
		Wheels[i].Compression = 0;
	}
	CentreQuery = Track->Query(Position, Hint);
}

double FGT3Physics::EngineTorque(double AtRpm) const
{
	// rpm, Nm: air-restricted 6.2 V8, about 405 kW near 6500 rpm
	static const double Map[][2] = {
		{ 1000, 380 }, { 2000, 500 }, { 3000, 580 }, { 4000, 635 }, { 4750, 650 },
		{ 5500, 630 }, { 6500, 595 }, { 7000, 545 }, { 7500, 480 }, { 8000, 0 } };
	constexpr int32 N = UE_ARRAY_COUNT(Map);
	if (AtRpm <= Map[0][0]) { return Map[0][1]; }
	for (int32 i = 1; i < N; ++i)
	{
		if (AtRpm <= Map[i][0])
		{
			return FMath::Lerp(Map[i - 1][1], Map[i][1], (AtRpm - Map[i - 1][0]) / (Map[i][0] - Map[i - 1][0]));
		}
	}
	return 0.0;
}

void FGT3Physics::ShiftUp()
{
	if (ShiftTimer > 0) { return; }
	if (Gear == -1) { Gear = 1; }
	else if (Gear < 6) { ++Gear; }
	else { return; }
	ShiftTimer = Setup.ShiftTime;
}

void FGT3Physics::ShiftDown()
{
	if (ShiftTimer > 0) { return; }
	if (Gear > 1)
	{
		// Refuse a downshift that would over-rev the engine.
		const double Wheel = 0.5 * (Wheels[2].Omega + Wheels[3].Omega);
		if (Wheel * Setup.Gears[Gear - 2] * 60.0 / UE_TWO_PI > Setup.RedlineRpm + 200) { return; }
		--Gear;
	}
	else if (Gear == 1 && FMath::Abs(ForwardSpeed()) < 2.0) { Gear = -1; }
	else { return; }
	ShiftTimer = Setup.ShiftTime;
}

void FGT3Physics::StepOnce(const FGT3Input& Input)
{
	const double Dt = Step;
	const FVector Fwd = Rotation.GetForwardVector();
	const FVector Right = Rotation.GetRightVector();
	const FVector Up = Rotation.GetUpVector();

	FVector Force(0, 0, -Setup.Mass * Gravity);
	FVector Torque = FVector::ZeroVector;
	auto Apply = [&](const FVector& F, const FVector& At)
	{
		Force += F;
		Torque += FVector::CrossProduct(At - Position, F);
	};
	auto PointVelocity = [&](const FVector& At)
	{
		return Velocity + FVector::CrossProduct(AngularVelocity, At - Position);
	};

	CentreQuery = Track->Query(Position, Hint);

	// Suspension geometry
	FRingQuery Ground[4];
	double Rate[4];
	for (int32 i = 0; i < 4; ++i)
	{
		FGT3Wheel& W = Wheels[i];
		const bool bFront = i < 2;
		const FVector Mount = Position + Rotation.RotateVector(W.Mount);
		Ground[i] = Track->Query(Mount, WheelHint[i]);
		W.Surface = Ground[i].Surface;

		double Height = Ground[i].Height;
		const double Off = FMath::Abs(Ground[i].Lateral);
		if (W.Surface == ERingSurface::Kerb)
		{
			Height += 0.025 + 0.008 * FMath::Sin(Ground[i].S * UE_TWO_PI / 0.9);
		}
		else if (W.Surface == ERingSurface::Grass && Off < 60)
		{
			Height += 0.006 * FMath::Sin(Ground[i].S * 2.3) * FMath::Sin(Off * 1.7);
		}

		const double Spring = bFront ? Setup.SpringFront : Setup.SpringRear;
		const double StaticLoad = Setup.Mass * Gravity * (bFront ? Setup.FrontWeight : 1 - Setup.FrontWeight) / 2;
		const double FreeLength = Setup.CgHeight + StaticLoad / Spring;
		W.Drop = (Mount.Z - Height) / FMath::Max(Up.Z, 0.35);

		const double Previous = W.Compression;
		W.Compression = FMath::Clamp(FreeLength - W.Drop, 0.0, 0.14);
		Rate[i] = FMath::Clamp((W.Compression - Previous) / Dt, -3.0, 3.0);
	}

	// Steering with some Ackermann
	const double Steer = FMath::Clamp(Input.Steer, -1.0, 1.0) * Setup.MaxSteer;
	Wheels[0].Steer = Steer * (Steer < 0 ? 1.06 : 0.96);
	Wheels[1].Steer = Steer * (Steer > 0 ? 1.06 : 0.96);
	Wheels[2].Steer = Wheels[3].Steer = 0;

	// Gearbox and engine
	ShiftTimer = FMath::Max(0.0, ShiftTimer - Dt);
	const double Ratio = Gear > 0 ? Setup.Gears[Gear - 1] : -Setup.Gears[0];
	const double AxleOmega = 0.5 * (Wheels[2].Omega + Wheels[3].Omega);
	const double CoupledRpm = AxleOmega * Ratio * 60.0 / UE_TWO_PI;
	const double LaunchRpm = Setup.IdleRpm + 3000.0 * Input.Throttle; // slipping clutch
	Rpm = FMath::Clamp(FMath::Max(CoupledRpm, LaunchRpm), Setup.IdleRpm, 8000.0);

	if (bAutomatic && Gear > 0 && ShiftTimer <= 0)
	{
		if (CoupledRpm > 7200 && Gear < 6 && Wheels[2].SlipRatio < 0.2) { ShiftUp(); }
		else if (Gear > 1 && AxleOmega * Setup.Gears[Gear - 2] * 60.0 / UE_TWO_PI < 6400) { ShiftDown(); }
	}

	// Traction control trims the throttle when the driven wheels spin up.
	const double DriveSlip = FMath::Max(Wheels[2].SlipRatio, Wheels[3].SlipRatio) * (Gear > 0 ? 1 : -1);
	// Grip already used for cornering leaves less for drive.
	const double RearAngle = 0.5 * FMath::Abs(Wheels[2].SlipAngle + Wheels[3].SlipAngle) / Setup.PeakSlipAngle;
	const double Allowed = Setup.PeakSlipRatio * FMath::Sqrt(FMath::Max(0.08, 1.0 - RearAngle * RearAngle));
	bTcActive = bTractionControl && Input.Throttle > 0.05 && DriveSlip > Allowed;
	TcFactor = bTcActive ? FMath::Max(0.1, TcFactor - 14.0 * Dt) : FMath::Min(1.0, TcFactor + 5.0 * Dt);
	const double Throttle = Input.Throttle * TcFactor;
	AppliedThrottle = Rpm < Setup.RedlineRpm ? Throttle : 0.0; // limiter

	double EngineNm = 0.0;
	if (ShiftTimer <= 0 && Rpm < Setup.RedlineRpm)
	{
		EngineNm = EngineTorque(Rpm) * Throttle;
	}
	if (CoupledRpm > Setup.IdleRpm)
	{
		EngineNm -= (1 - Throttle) * (40.0 + 0.012 * CoupledRpm); // engine braking
	}
	const double AxleTorque = ShiftTimer > 0 ? 0.0 : EngineNm * Ratio * Setup.DriveEfficiency;

	// Limited slip differential
	const double LockMax = Setup.DiffPreload + Setup.DiffLock * FMath::Abs(AxleTorque);
	const double Lock = FMath::Clamp(250.0 * (Wheels[2].Omega - Wheels[3].Omega), -LockMax, LockMax);

	bAbsActive = false;
	for (int32 i = 0; i < 4; ++i)
	{
		FGT3Wheel& W = Wheels[i];
		const bool bFront = i < 2;
		const int32 Pair = i ^ 1;
		const double Spring = bFront ? Setup.SpringFront : Setup.SpringRear;
		const double Damper = bFront ? Setup.DamperFront : Setup.DamperRear;
		const double Arb = bFront ? Setup.ArbFront : Setup.ArbRear;
		const double Radius = bFront ? Setup.RadiusFront : Setup.RadiusRear;

		double Load = 0.0;
		if (W.Compression > 0)
		{
			Load = Spring * W.Compression + Damper * Rate[i] + Arb * (W.Compression - Wheels[Pair].Compression);
			Load += 600000.0 * FMath::Max(0.0, W.Compression - 0.07); // bump stop
			Load = FMath::Clamp(Load, 0.0, 30000.0);
		}
		W.Load = Load;

		const FVector N = Ground[i].Normal;
		const FVector Mount = Position + Rotation.RotateVector(W.Mount);
		const FVector Contact = Mount - Up * W.Drop;

		const FVector Heading = Rotation.RotateVector(FVector(FMath::Cos(W.Steer), FMath::Sin(W.Steer), 0));
		const FVector TyreFwd = FVector::VectorPlaneProject(Heading, N).GetSafeNormal();
		const FVector TyreRight = FVector::CrossProduct(N, TyreFwd);

		const FVector V = PointVelocity(Contact);
		const double Vx = FVector::DotProduct(V, TyreFwd);
		const double Vy = FVector::DotProduct(V, TyreRight);
		const double Ref = FMath::Max(FMath::Abs(Vx), 3.0);

		const double TargetAngle = FMath::Atan(Vy / Ref);
		const double Relax = FMath::Min(1.0, Dt * Ref / Setup.RelaxationLength);
		W.SlipAngle += (TargetAngle - W.SlipAngle) * Relax;
		W.SlipRatio = (W.Omega * Radius - Vx) / Ref;

		double Grip = Setup.Mu * (1.0 - Setup.LoadSensitivity * (Load / Setup.NominalLoad - 1.0));
		double Rolling = 0.014;
		if (!bFront) { Grip *= Setup.RearGrip; }
		if (W.Surface == ERingSurface::Kerb) { Grip *= 0.92; }
		if (W.Surface == ERingSurface::Grass) { Grip *= 0.45; Rolling = 0.08; }
		const double Peak = FMath::Max(Grip, 0.3) * Load;

		const double Sx = W.SlipRatio / Setup.PeakSlipRatio;
		const double Sy = FMath::Tan(W.SlipAngle) / FMath::Tan(Setup.PeakSlipAngle);
		const double Sigma = FMath::Sqrt(Sx * Sx + Sy * Sy);
		const double PerSigma = Sigma > 1e-4 ? Peak * TyreCurve(Sigma) / Sigma : Peak * 2.9;
		const double Fx = PerSigma * Sx;
		const double Fy = -PerSigma * Sy;

		// Wheel spin. The tyre force is stiff in wheel speed, so it is treated implicitly.
		double Drive = 0.0;
		double Inertia = Setup.WheelInertia;
		if (!bFront)
		{
			Drive = AxleTorque * 0.5 + (i == 2 ? -Lock : Lock);
			if (ShiftTimer <= 0) { Inertia += 0.5 * Setup.EngineInertia * Ratio * Ratio; }
		}
		const double Stiffness = PerSigma / (Setup.PeakSlipRatio * Ref) * Radius;
		W.Omega += Dt * (Drive - Fx * Radius) / Inertia / (1.0 + Dt * Radius * Stiffness / Inertia);

		// Brakes, with ABS
		double Brake = Input.Brake * Setup.BrakeTorque * 0.5 * (bFront ? Setup.BrakeBias : 1 - Setup.BrakeBias);
		if (bAbs && Input.Brake > 0.05 && FMath::Abs(Vx) > 3.0)
		{
			const bool bLocking = W.SlipRatio * FMath::Sign(Vx) < -Setup.PeakSlipRatio;
			AbsFactor[i] = bLocking ? FMath::Max(0.2, AbsFactor[i] - 25.0 * Dt) : FMath::Min(1.0, AbsFactor[i] + 10.0 * Dt);
			Brake *= AbsFactor[i];
			bAbsActive |= bLocking;
		}
		else
		{
			AbsFactor[i] = 1;
		}
		if (Input.bHandbrake && !bFront) { Brake += 2500.0; }
		const double BrakeStep = (Brake + Rolling * Load * Radius) * Dt / Inertia;
		W.Omega = FMath::Sign(W.Omega) * FMath::Max(0.0, FMath::Abs(W.Omega) - BrakeStep);
		W.Spin = FMath::Fmod(W.Spin + W.Omega * Dt, UE_TWO_PI);

		if (Load > 0)
		{
			Apply(N * Load + TyreFwd * Fx + TyreRight * Fy, Contact);
		}
	}

	// Aerodynamics
	const double Speed = Velocity.Size();
	const double Q = 0.5 * AirDensity * Speed * Speed;
	if (Speed > 0.1)
	{
		Force -= Velocity / Speed * Q * Setup.CdA;
	}
	const double Down = Q * Setup.ClA;
	Apply(-Up * Down * Setup.AeroFront, Position + Fwd * Wheels[0].Mount.X);
	Apply(-Up * Down * (1 - Setup.AeroFront), Position + Fwd * Wheels[2].Mount.X);

	// Bodywork against barriers and the ground
	int32 CornerHint = Hint;
	for (int32 i = 0; i < 8; ++i)
	{
		const FVector Local((i & 1) ? 2.35 : -2.30, (i & 2) ? 1.0 : -1.0, (i & 4) ? 0.75 : -0.30);
		const FVector P = Position + Rotation.RotateVector(Local);
		const FRingQuery G = Track->Query(P, CornerHint);

		const double Sink = G.Height - P.Z;
		if (Sink > 0)
		{
			const FVector V = PointVelocity(P);
			const double Fn = FMath::Max(0.0, 120000.0 * Sink - 8000.0 * FVector::DotProduct(V, G.Normal));
			const FVector Slide = FVector::VectorPlaneProject(V, G.Normal).GetSafeNormal();
			Apply(G.Normal * Fn - Slide * Fn * 0.5, P);
		}

		const double Over = G.Lateral > 0 ? G.Lateral - G.LimitRight : -G.Lateral - G.LimitLeft;
		if (Over > 0 && i < 4)
		{
			const FVector Inward = G.Lateral > 0 ? -G.Right : G.Right;
			const FVector V = PointVelocity(P);
			const double Fn = FMath::Max(0.0, 350000.0 * FMath::Min(Over, 0.6) - 30000.0 * FVector::DotProduct(V, Inward));
			const FVector Slide = FVector::VectorPlaneProject(V, Inward).GetSafeNormal();
			// Applied at CG height so a wall hit spins the car rather than flipping it.
			Apply(Inward * Fn - Slide * Fn * 0.25, FVector(P.X, P.Y, Position.Z));
		}
	}

	// Integrate
	const FVector Accel = Force / Setup.Mass;
	LongG += (FVector::DotProduct(Accel + FVector(0, 0, Gravity), Fwd) / Gravity - LongG) * 0.02;
	LatG += (FVector::DotProduct(Accel + FVector(0, 0, Gravity), Right) / Gravity - LatG) * 0.02;
	Velocity += Accel * Dt;
	Position += Velocity * Dt;

	const FVector I = Setup.Inertia;
	FVector W = Rotation.UnrotateVector(AngularVelocity);
	const FVector T = Rotation.UnrotateVector(Torque);
	const FVector Gyro = FVector::CrossProduct(W, I * W);
	W += (T - Gyro) / I * Dt;
	W *= 1.0 - 0.05 * Dt;
	AngularVelocity = Rotation.RotateVector(W);

	const double Angle = AngularVelocity.Size() * Dt;
	if (Angle > 1e-9)
	{
		Rotation = FQuat(AngularVelocity.GetSafeNormal(), Angle) * Rotation;
		Rotation.Normalize();
	}
}
