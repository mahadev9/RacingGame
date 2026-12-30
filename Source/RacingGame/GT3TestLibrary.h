#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "GT3TestLibrary.generated.h"

/** Runs the car model without rendering so its numbers can be checked from script. */
UCLASS()
class UGT3TestLibrary : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()

public:
	/** Acceleration, braking and a lap with the test driver, returned as text. */
	UFUNCTION(BlueprintCallable, Category = "GT3")
	static FString RunPhysicsReport();

	/** Writes a few seconds of the engine sound to Saved/engine_test.wav and returns its levels. */
	UFUNCTION(BlueprintCallable, Category = "GT3")
	static FString RenderEngineSound();
};
