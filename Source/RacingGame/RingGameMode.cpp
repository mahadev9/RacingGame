#include "RingGameMode.h"
#include "GT3Car.h"
#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"

ARingGameMode::ARingGameMode()
{
	DefaultPawnClass = AGT3Car::StaticClass();
	HUDClass = ARingHUD::StaticClass();
}

void ARingHUD::DrawHUD()
{
	Super::DrawHUD();
	const AGT3Car* Car = Cast<AGT3Car>(GetOwningPawn());
	if (!Car || !Canvas) { return; }

	const FGT3Physics& P = Car->GetPhysics();
	const float W = Canvas->SizeX;
	const float H = Canvas->SizeY;
	const float Scale = H / 1080.f;
	UFont* Big = GEngine->GetLargeFont();

	auto Text = [&](const FString& S, float X, float Y, float Size, const FLinearColor& Color)
	{
		DrawText(S, Color, X, Y, Big, Size * Scale);
	};
	auto Time = [](double T)
	{
		return T > 0 ? FString::Printf(TEXT("%d:%06.3f"), int32(T) / 60, FMath::Fmod(T, 60.0)) : FString(TEXT("-:--.---"));
	};

	// Rev lights and bar
	const float Revs = FMath::Clamp((P.Rpm - 1500.0) / (P.Setup.RedlineRpm - 1500.0), 0.0, 1.0);
	DrawRect(FLinearColor(0, 0, 0, 0.55f), W * 0.5f - 210 * Scale, H - 175 * Scale, 420 * Scale, 155 * Scale);
	DrawRect(Revs > 0.92f ? FLinearColor::Red : Revs > 0.75f ? FLinearColor::Yellow : FLinearColor::Green,
		W * 0.5f - 195 * Scale, H - 162 * Scale, 390 * Revs * Scale, 16 * Scale);

	const FString Gear = P.Gear < 0 ? TEXT("R") : FString::FromInt(P.Gear);
	Text(Gear, W * 0.5f - 22 * Scale, H - 140 * Scale, 5.f, FLinearColor::White);
	Text(FString::Printf(TEXT("%3.0f km/h"), P.SpeedKmh()), W * 0.5f - 195 * Scale, H - 110 * Scale, 2.f, FLinearColor::White);
	Text(FString::Printf(TEXT("%4.0f rpm"), P.Rpm), W * 0.5f + 60 * Scale, H - 110 * Scale, 2.f, FLinearColor::White);
	Text(FString::Printf(TEXT("TC %s   ABS %s   %s"),
		P.bTractionControl ? TEXT("ON") : TEXT("OFF"), P.bAbs ? TEXT("ON") : TEXT("OFF"), P.bAutomatic ? TEXT("AUTO") : TEXT("MANUAL")),
		W * 0.5f - 195 * Scale, H - 55 * Scale, 1.3f,
		P.bTcActive || P.bAbsActive ? FLinearColor::Yellow : FLinearColor::Gray);

	// Timing
	DrawRect(FLinearColor(0, 0, 0, 0.55f), 24 * Scale, 24 * Scale, 340 * Scale, 122 * Scale);
	Text(TEXT("LAP   ") + Time(Car->LapTime()), 40 * Scale, 34 * Scale, 1.8f, Car->IsLapValid() ? FLinearColor::White : FLinearColor::Red);
	Text(TEXT("LAST  ") + Time(Car->LastLapTime()), 40 * Scale, 72 * Scale, 1.5f, FLinearColor::White);
	Text(TEXT("BEST  ") + Time(Car->BestLapTime()), 40 * Scale, 108 * Scale, 1.5f, FLinearColor(0.7f, 0.4f, 1.f));

	// Tyres: blue unloaded, white gripping, red sliding
	for (int32 i = 0; i < 4; ++i)
	{
		const FGT3Wheel& Wh = P.Wheels[i];
		const float Slide = FMath::Max(FMath::Abs(Wh.SlipAngle) / P.Setup.PeakSlipAngle, FMath::Abs(Wh.SlipRatio) / P.Setup.PeakSlipRatio);
		const FLinearColor Color = Wh.Load < 500 ? FLinearColor::Blue : Slide > 1.3f ? FLinearColor::Red : Slide > 0.9f ? FLinearColor::Yellow : FLinearColor::White;
		DrawRect(Color, W - (130 - (i % 2) * 55) * Scale, H - (165 - (i / 2) * 75) * Scale, 30 * Scale, 55 * Scale);
	}

	Text(Car->IsAutopilot()
		? TEXT("AUTOPILOT - press P to take over")
		: TEXT("W/S throttle/brake  A/D steer  Q/E shift  M auto  T TC  B ABS  C camera  R recover  P autopilot"),
		24 * Scale, H - 30 * Scale, 1.0f, FLinearColor(1, 1, 1, 0.7f));
}
