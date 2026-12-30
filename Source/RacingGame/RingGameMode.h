#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/HUD.h"
#include "RingGameMode.generated.h"

/** Speed, gear, revs, lap times and control help. */
UCLASS()
class ARingHUD : public AHUD
{
	GENERATED_BODY()

public:
	virtual void DrawHUD() override;
};

/** Spawns the GT3 on the grid and gives it to the player. */
UCLASS()
class ARingGameMode : public AGameModeBase
{
	GENERATED_BODY()

public:
	ARingGameMode();
};
