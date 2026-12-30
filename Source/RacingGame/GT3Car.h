#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "GT3Driver.h"
#include "GT3Car.generated.h"

class UCameraComponent;
class UGT3AudioComponent;
class UStaticMeshComponent;

/** The drivable car: reads input, runs the physics model and places the meshes and cameras. */
UCLASS()
class AGT3Car : public APawn
{
	GENERATED_BODY()

public:
	AGT3Car();
	virtual void BeginPlay() override;
	virtual void Tick(float DeltaSeconds) override;

	const FGT3Physics& GetPhysics() const { return Physics; }
	double LapTime() const { return CurrentLap; }
	double LastLapTime() const { return LastLap; }
	double BestLapTime() const { return BestLap; }
	bool IsLapValid() const { return bLapValid; }
	bool IsAutopilot() const { return bAutopilot; }

private:
	void ReadInput(float DeltaSeconds, class APlayerController* PC);
	void UpdateTiming(double Dt);
	void UpdateVisuals(float DeltaSeconds);
	void Respawn(double S);

	UPROPERTY(VisibleAnywhere) TObjectPtr<UStaticMeshComponent> Body;
	UPROPERTY(VisibleAnywhere) TObjectPtr<UStaticMeshComponent> WheelMesh[4];
	UPROPERTY(VisibleAnywhere) TObjectPtr<UCameraComponent> ChaseCamera;
	UPROPERTY(VisibleAnywhere) TObjectPtr<UCameraComponent> CockpitCamera;
	UPROPERTY(VisibleAnywhere) TObjectPtr<UGT3AudioComponent> Audio;

	FRingTrack Track;
	FGT3Physics Physics;
	FGT3Driver Driver;
	FGT3Input Input;

	double Accumulator = 0.0;
	double CurrentLap = 0.0, LastLap = 0.0, BestLap = 0.0, PreviousS = 0.0;
	bool bTiming = false, bLapValid = true, bPassedHalf = false;
	bool bAutopilot = false;
	bool bReady = false;
	FVector ChasePosition = FVector::ZeroVector;
};
