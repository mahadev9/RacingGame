#include "RingTrack.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

bool FRingTrack::Load()
{
	Samples.Reset();
	TotalLength = 0.0;

	TArray<FString> Lines;
	const FString Path = FPaths::ProjectContentDir() / TEXT("Data/RedBullRing.track");
	if (!FFileHelper::LoadFileToStringArray(Lines, *Path))
	{
		UE_LOG(LogTemp, Error, TEXT("Track data not found: %s"), *Path);
		return false;
	}

	for (int32 i = 1; i < Lines.Num(); ++i) // line 0 is the header
	{
		TArray<FString> Cells;
		if (Lines[i].ParseIntoArray(Cells, TEXT(",")) < 5)
		{
			continue;
		}
		FRingSample S;
		S.Pos = FVector(FCString::Atod(*Cells[0]), FCString::Atod(*Cells[1]), FCString::Atod(*Cells[2]));
		S.LimitLeft = FCString::Atod(*Cells[3]);
		S.LimitRight = FCString::Atod(*Cells[4]);
		S.bKerb = Cells.Num() > 5 && FCString::Atoi(*Cells[5]) != 0;
		Samples.Add(S);
	}

	for (int32 i = 0; i < Samples.Num(); ++i)
	{
		Samples[i].S = TotalLength;
		TotalLength += FVector::Dist2D(Samples[i].Pos, Samples[Wrap(i + 1)].Pos);
	}
	return IsValid();
}

FRingQuery FRingTrack::Query(const FVector& Pos, int32& Hint) const
{
	FRingQuery Out;
	if (!IsValid())
	{
		return Out;
	}

	int32 Best = INDEX_NONE;
	double BestDist = TNumericLimits<double>::Max();
	double BestT = 0.0;

	auto Consider = [&](int32 i)
	{
		const FVector& A = Samples[Wrap(i)].Pos;
		const FVector& B = Samples[Wrap(i + 1)].Pos;
		const FVector2D AB(B.X - A.X, B.Y - A.Y);
		const FVector2D AP(Pos.X - A.X, Pos.Y - A.Y);
		const double T = FMath::Clamp(FVector2D::DotProduct(AP, AB) / FMath::Max(AB.SizeSquared(), 1e-6), 0.0, 1.0);
		const double D = (AP - AB * T).SizeSquared();
		if (D < BestDist)
		{
			BestDist = D;
			BestT = T;
			Best = Wrap(i);
		}
	};

	if (Hint != INDEX_NONE)
	{
		for (int32 i = Hint - 6; i <= Hint + 6; ++i) { Consider(i); }
	}
	if (Hint == INDEX_NONE || BestDist > FMath::Square(40.0))
	{
		for (int32 i = 0; i < Samples.Num(); ++i) { Consider(i); }
	}
	Hint = Best;

	const FRingSample& A = Samples[Best];
	const FRingSample& B = Samples[Wrap(Best + 1)];
	const FVector Seg = B.Pos - A.Pos;
	const FVector Flat = FVector(Seg.X, Seg.Y, 0.0).GetSafeNormal();

	Out.S = A.S + Seg.Size2D() * BestT;
	Out.Right = FVector(-Flat.Y, Flat.X, 0.0);

	// Blend slope between neighbouring segments so the road has no kinks under the tyres.
	auto Grade = [&](int32 i)
	{
		const FVector D = Samples[Wrap(i + 1)].Pos - Samples[Wrap(i - 1)].Pos;
		return D.Z / FMath::Max(D.Size2D(), 0.1);
	};
	const double G = FMath::Lerp(Grade(Best), Grade(Best + 1), BestT);

	Out.Height = FMath::Lerp(A.Pos.Z, B.Pos.Z, BestT);
	Out.Tangent = (Flat + FVector(0, 0, G)).GetSafeNormal();
	Out.Normal = FVector(-Flat.X * G, -Flat.Y * G, 1.0).GetSafeNormal();

	const FVector Rel = Pos - (A.Pos + Seg * BestT);
	Out.Lateral = Rel.X * Out.Right.X + Rel.Y * Out.Right.Y;
	Out.LimitLeft = FMath::Lerp(A.LimitLeft, B.LimitLeft, BestT);
	Out.LimitRight = FMath::Lerp(A.LimitRight, B.LimitRight, BestT);

	const double Off = FMath::Abs(Out.Lateral);
	Out.Surface = Off <= HalfWidth ? ERingSurface::Asphalt
		: Off <= HalfWidth + KerbWidth ? (A.bKerb ? ERingSurface::Kerb : ERingSurface::Asphalt)
		: ERingSurface::Grass;
	return Out;
}

void FRingTrack::PointAt(double S, FVector& OutPos, FVector& OutTangent) const
{
	S = FMath::Fmod(S, TotalLength);
	if (S < 0) { S += TotalLength; }

	int32 Lo = 0, Hi = Samples.Num() - 1;
	while (Lo < Hi)
	{
		const int32 Mid = (Lo + Hi + 1) / 2;
		if (Samples[Mid].S <= S) { Lo = Mid; } else { Hi = Mid - 1; }
	}
	const FVector& A = Samples[Lo].Pos;
	const FVector& B = Samples[Wrap(Lo + 1)].Pos;
	const double Len = FMath::Max(FVector::Dist2D(A, B), 1e-3);
	OutPos = FMath::Lerp(A, B, FMath::Clamp((S - Samples[Lo].S) / Len, 0.0, 1.0));
	OutTangent = (B - A).GetSafeNormal();
}
