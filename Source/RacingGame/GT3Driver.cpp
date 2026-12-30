#include "GT3Driver.h"

void FGT3Driver::Init(const FRingTrack* InTrack)
{
	Track = InTrack;
	const int32 N = FMath::FloorToInt32(Track->Length() / Spacing);
	TargetSpeed.SetNum(N);

	for (int32 i = 0; i < N; ++i)
	{
		FVector P0, P1, P2, T;
		Track->PointAt(i * Spacing - 20.0, P0, T);
		Track->PointAt(i * Spacing, P1, T);
		Track->PointAt(i * Spacing + 20.0, P2, T);
		const FVector2D A(P1 - P0), B(P2 - P1);
		const double Turn = FMath::Abs(FMath::Atan2(FVector2D::CrossProduct(A, B), FVector2D::DotProduct(A, B)));
		const double Radius = Turn > 1e-3 ? 20.0 / Turn : 1e6;
		// v^2 / r = mu * (g + downforce / mass), solved for v
		const double Denom = 1.0 / Radius - 1.18 * 0.0012;
		TargetSpeed[i] = Denom > 0 ? FMath::Min(85.0, FMath::Sqrt(1.18 * 9.81 / Denom)) : 85.0;
	}

	// Braking zones: never faster than what still allows slowing for what follows.
	for (int32 Pass = 0; Pass < 2; ++Pass)
	{
		for (int32 i = N - 1; i >= 0; --i)
		{
			const double Next = TargetSpeed[(i + 1) % N];
			const double Decel = 10.0 + 0.0016 * Next * Next;
			TargetSpeed[i] = FMath::Min(TargetSpeed[i], FMath::Sqrt(Next * Next + 2.0 * Decel * Spacing));
		}
	}
}

FGT3Input FGT3Driver::Drive(const FGT3Physics& Car) const
{
	FGT3Input In;
	const double S = Car.Centre().S;
	const double Speed = Car.ForwardSpeed();

	FVector Aim, Tan;
	Track->PointAt(S + 8.0 + FMath::Max(Speed, 0.0) * 0.28, Aim, Tan);
	const FVector Local = Car.Rotation.UnrotateVector(Aim - Car.Position);
	const double DistSq = FMath::Max(Local.SizeSquared2D(), 1.0);
	const double Curvature = 2.0 * Local.Y / DistSq;
	const double Angle = FMath::Atan(Curvature * Car.Setup.Wheelbase) * (1.0 + 0.00018 * Speed * Speed);
	In.Steer = FMath::Clamp(Angle / Car.Setup.MaxSteer, -1.0, 1.0);

	const int32 Index = FMath::FloorToInt32((S + FMath::Max(Speed, 0.0) * 0.12) / Spacing) % TargetSpeed.Num();
	const double Error = TargetSpeed[Index] - Speed;
	In.Throttle = FMath::Clamp(Error * 0.35 + 0.15, 0.0, 1.0);
	In.Brake = Error < -0.8 ? FMath::Clamp(-Error * 0.2, 0.0, 1.0) : 0.0;
	if (In.Brake > 0) { In.Throttle = 0; }
	// Ease off the throttle while cornering hard.
	In.Throttle *= 1.0 - 0.5 * FMath::Clamp(FMath::Abs(Car.LatG) - 1.0, 0.0, 1.0);
	// Feed the power in as the steering unwinds, and catch slides.
	const FVector Body = Car.Rotation.UnrotateVector(Car.Velocity);
	const double Slide = FMath::Abs(FMath::Atan2(Body.Y, FMath::Max(Body.X, 5.0)));
	In.Throttle = FMath::Min(In.Throttle, FMath::Clamp(1.1 - 1.1 * FMath::Abs(In.Steer), 0.15, 1.0));
	if (Slide > 0.09) { In.Throttle *= 0.3; }
	// Countersteer towards where the car is actually going.
	if (Slide > 0.05) { In.Steer = FMath::Clamp(In.Steer + 0.9 * FMath::Atan2(Body.Y, FMath::Max(Body.X, 5.0)) / Car.Setup.MaxSteer, -1.0, 1.0); }
	return In;
}
