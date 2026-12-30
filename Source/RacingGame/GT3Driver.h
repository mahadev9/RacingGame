#pragma once

#include "CoreMinimal.h"
#include "GT3Physics.h"

/** Follows the centreline at a physics-based speed. Used to verify the model and as a demo lap. */
class FGT3Driver
{
public:
	void Init(const FRingTrack* InTrack);
	FGT3Input Drive(const FGT3Physics& Car) const;

private:
	static constexpr double Spacing = 5.0;
	const FRingTrack* Track = nullptr;
	TArray<double> TargetSpeed; // m/s every Spacing metres
};
