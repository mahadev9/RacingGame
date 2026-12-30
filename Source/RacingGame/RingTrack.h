#pragma once

#include "CoreMinimal.h"

/** One centreline sample. Units are metres, Unreal axes (X east, Y south, Z up). */
struct FRingSample
{
	FVector Pos = FVector::ZeroVector;
	double LimitLeft = 18.0;   // centreline to barrier
	double LimitRight = 18.0;
	double S = 0.0;            // distance along the lap
	bool bKerb = false;        // kerbs are painted here
};

enum class ERingSurface : uint8 { Asphalt, Kerb, Grass };

struct FRingQuery
{
	double S = 0.0;
	double Lateral = 0.0;      // positive to the right of the driving direction
	double Height = 0.0;
	double LimitLeft = 18.0;
	double LimitRight = 18.0;
	FVector Normal = FVector::UpVector;
	FVector Tangent = FVector::ForwardVector;
	FVector Right = FVector::RightVector;
	ERingSurface Surface = ERingSurface::Asphalt;
};

/** Track geometry shared by physics, timing and the test driver. Built from Content/Data/RedBullRing.track. */
class FRingTrack
{
public:
	static constexpr double HalfWidth = 6.5;
	static constexpr double KerbWidth = 1.2;

	bool Load();
	bool IsValid() const { return Samples.Num() > 10; }
	double Length() const { return TotalLength; }
	int32 Num() const { return Samples.Num(); }
	const FRingSample& Sample(int32 Index) const { return Samples[Wrap(Index)]; }

	/** Nearest point on the lap. Hint is the previous segment index, or INDEX_NONE to search everything. */
	FRingQuery Query(const FVector& Pos, int32& Hint) const;

	/** Position and direction at a distance along the lap. */
	void PointAt(double S, FVector& OutPos, FVector& OutTangent) const;

private:
	int32 Wrap(int32 I) const { const int32 N = Samples.Num(); return ((I % N) + N) % N; }

	TArray<FRingSample> Samples;
	double TotalLength = 0.0;
};
