#include "GT3Car.h"
#include "GT3Audio.h"
#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "GameFramework/PlayerController.h"
#include "UObject/ConstructorHelpers.h"

namespace
{
	constexpr double StartLineS = 0.0;
	constexpr double GridS = -12.0;
}

AGT3Car::AGT3Car()
{
	PrimaryActorTick.bCanEverTick = true;
	AutoPossessPlayer = EAutoReceiveInput::Disabled;

	RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));

	// "Mercedes AMG GT3 Evo 2020 | www.vecarz.com" by vecarz, CC BY 4.0. Split by Tools/prepare_car.py.
#define AMG_MESH(Name) TEXT("/Game/Vehicles/AMG/car/StaticMeshes/" Name)
	static ConstructorHelpers::FObjectFinderOptional<UStaticMesh> BodyAsset(AMG_MESH("SM_AMG_Body"));
	static ConstructorHelpers::FObjectFinderOptional<UStaticMesh> WheelFL(AMG_MESH("SM_AMG_WheelFL"));
	static ConstructorHelpers::FObjectFinderOptional<UStaticMesh> WheelFR(AMG_MESH("SM_AMG_WheelFR"));
	static ConstructorHelpers::FObjectFinderOptional<UStaticMesh> WheelRL(AMG_MESH("SM_AMG_WheelRL"));
	static ConstructorHelpers::FObjectFinderOptional<UStaticMesh> WheelRR(AMG_MESH("SM_AMG_WheelRR"));
#undef AMG_MESH
	UStaticMesh* Wheels[4] = { WheelFL.Get(), WheelFR.Get(), WheelRL.Get(), WheelRR.Get() };

	Body = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Body"));
	Body->SetupAttachment(RootComponent);
	Body->SetStaticMesh(BodyAsset.Get());
	Body->SetCollisionEnabled(ECollisionEnabled::NoCollision);

	const TCHAR* Names[4] = { TEXT("WheelFL"), TEXT("WheelFR"), TEXT("WheelRL"), TEXT("WheelRR") };
	for (int32 i = 0; i < 4; ++i)
	{
		WheelMesh[i] = CreateDefaultSubobject<UStaticMeshComponent>(Names[i]);
		WheelMesh[i]->SetupAttachment(RootComponent);
		WheelMesh[i]->SetStaticMesh(Wheels[i]);
		WheelMesh[i]->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	}

	ChaseCamera = CreateDefaultSubobject<UCameraComponent>(TEXT("ChaseCamera"));
	ChaseCamera->SetupAttachment(RootComponent);
	ChaseCamera->SetUsingAbsoluteLocation(true);
	ChaseCamera->SetUsingAbsoluteRotation(true);
	ChaseCamera->SetFieldOfView(80.f);

	CockpitCamera = CreateDefaultSubobject<UCameraComponent>(TEXT("CockpitCamera"));
	CockpitCamera->SetupAttachment(RootComponent);
	CockpitCamera->SetRelativeLocation(FVector(-58, -38, 62)); // driver's eye, left-hand seat
	CockpitCamera->SetFieldOfView(90.f);
	CockpitCamera->bAutoActivate = false;

	Audio = CreateDefaultSubobject<UGT3AudioComponent>(TEXT("Audio"));
	Audio->SetupAttachment(RootComponent);
}

void AGT3Car::BeginPlay()
{
	Super::BeginPlay();
	bReady = Track.Load();
	if (!bReady) { return; }
	Physics.Init(&Track);
	Driver.Init(&Track);
	Respawn(GridS);
	Audio->Start();
}

void AGT3Car::Respawn(double S)
{
	Physics.Reset(S);
	Input = FGT3Input();
	Accumulator = 0;
	CurrentLap = 0;
	bTiming = false;
	bLapValid = true;
	bPassedHalf = false;
	PreviousS = Physics.Centre().S;
	ChasePosition = Physics.Position - Physics.Rotation.GetForwardVector() * 6.0 + FVector(0, 0, 1.6);
}

void AGT3Car::ReadInput(float DeltaSeconds, APlayerController* PC)
{
	const float PadThrottle = PC->GetInputAnalogKeyState(EKeys::Gamepad_RightTriggerAxis);
	const float PadBrake = PC->GetInputAnalogKeyState(EKeys::Gamepad_LeftTriggerAxis);
	const float PadSteer = PC->GetInputAnalogKeyState(EKeys::Gamepad_LeftX);

	const bool bUp = PC->IsInputKeyDown(EKeys::W) || PC->IsInputKeyDown(EKeys::Up);
	const bool bDown = PC->IsInputKeyDown(EKeys::S) || PC->IsInputKeyDown(EKeys::Down);
	const bool bLeft = PC->IsInputKeyDown(EKeys::A) || PC->IsInputKeyDown(EKeys::Left);
	const bool bRight = PC->IsInputKeyDown(EKeys::D) || PC->IsInputKeyDown(EKeys::Right);

	Input.Throttle = FMath::Max<double>(FMath::FInterpConstantTo(Input.Throttle, bUp ? 1.f : 0.f, DeltaSeconds, bUp ? 4.f : 8.f), PadThrottle);
	Input.Brake = FMath::Max<double>(FMath::FInterpConstantTo(Input.Brake, bDown ? 1.f : 0.f, DeltaSeconds, bDown ? 5.f : 10.f), PadBrake);

	if (FMath::Abs(PadSteer) > 0.08f)
	{
		Input.Steer = FMath::Sign(PadSteer) * FMath::Pow(FMath::Abs(PadSteer), 1.6f);
	}
	else
	{
		// Keys are on/off, so limit lock with speed and ramp it in.
		const double Limit = 1.0 / (1.0 + FMath::Square(Physics.Velocity.Size() / 32.0));
		const double Target = ((bRight ? 1.0 : 0.0) - (bLeft ? 1.0 : 0.0)) * Limit;
		const bool bReturning = FMath::Abs(Target) < FMath::Abs(Input.Steer);
		Input.Steer = FMath::FInterpConstantTo(Input.Steer, Target, static_cast<double>(DeltaSeconds), bReturning ? 3.5 : 1.8);
	}
	Input.bHandbrake = PC->IsInputKeyDown(EKeys::SpaceBar);

	auto Pressed = [PC](const FKey& A, const FKey& B) { return PC->WasInputKeyJustPressed(A) || PC->WasInputKeyJustPressed(B); };
	if (Pressed(EKeys::E, EKeys::Gamepad_RightShoulder)) { Physics.ShiftUp(); }
	if (Pressed(EKeys::Q, EKeys::Gamepad_LeftShoulder)) { Physics.ShiftDown(); }
	if (Pressed(EKeys::M, EKeys::Gamepad_DPad_Up)) { Physics.bAutomatic = !Physics.bAutomatic; }
	if (PC->WasInputKeyJustPressed(EKeys::T)) { Physics.bTractionControl = !Physics.bTractionControl; }
	if (PC->WasInputKeyJustPressed(EKeys::B)) { Physics.bAbs = !Physics.bAbs; }
	if (PC->WasInputKeyJustPressed(EKeys::P)) { bAutopilot = !bAutopilot; bLapValid = false; }
	if (Pressed(EKeys::R, EKeys::Gamepad_Special_Left)) { Respawn(Physics.Centre().S); bLapValid = false; }
	if (PC->WasInputKeyJustPressed(EKeys::BackSpace)) { Respawn(GridS);
	Audio->Start(); }
	if (Pressed(EKeys::C, EKeys::Gamepad_FaceButton_Top))
	{
		const bool bToCockpit = ChaseCamera->IsActive();
		ChaseCamera->SetActive(!bToCockpit);
		CockpitCamera->SetActive(bToCockpit);
	}
}

void AGT3Car::UpdateTiming(double Dt)
{
	const double S = Physics.Centre().S;
	const double Length = Track.Length();
	if (bTiming) { CurrentLap += Dt; }

	if (S > Length * 0.45 && S < Length * 0.55) { bPassedHalf = true; }

	if (PreviousS > Length - 100 && S >= StartLineS && S < 100)
	{
		if (bTiming && bPassedHalf)
		{
			LastLap = CurrentLap;
			if (bLapValid && (BestLap <= 0 || LastLap < BestLap)) { BestLap = LastLap; }
		}
		bTiming = true;
		bLapValid = !bAutopilot;
		bPassedHalf = false;
		CurrentLap = 0;
	}
	PreviousS = S;

	// Track limits: invalid once all four wheels are beyond the kerb.
	int32 Off = 0;
	for (const FGT3Wheel& W : Physics.Wheels) { Off += W.Surface == ERingSurface::Grass ? 1 : 0; }
	if (Off == 4) { bLapValid = false; }
}

void AGT3Car::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	if (!bReady) { return; }

	if (APlayerController* PC = Cast<APlayerController>(GetController()))
	{
		ReadInput(DeltaSeconds, PC);
	}

	Accumulator = FMath::Min(Accumulator + DeltaSeconds, 0.1);
	while (Accumulator >= FGT3Physics::Step)
	{
		Physics.StepOnce(bAutopilot ? Driver.Drive(Physics) : Input);
		UpdateTiming(FGT3Physics::Step);
		Accumulator -= FGT3Physics::Step;
	}

	UpdateVisuals(DeltaSeconds);

	FGT3SoundState Sound;
	Sound.Rpm = Physics.Rpm;
	Sound.Throttle = Physics.EngineThrottle();
	Sound.Speed = Physics.Velocity.Size();
	for (const FGT3Wheel& W : Physics.Wheels)
	{
		if (W.Load <= 0) { continue; }
		const double Slip = FMath::Max(FMath::Abs(W.SlipAngle) / Physics.Setup.PeakSlipAngle, FMath::Abs(W.SlipRatio) / Physics.Setup.PeakSlipRatio);
		Sound.Slide = FMath::Max<float>(Sound.Slide, FMath::Clamp((Slip - 0.9) / 1.2, 0.0, 1.0));
		if (W.Surface == ERingSurface::Kerb) { Sound.Kerb = 1.f; }
	}
	Audio->SetState(Sound);
}

void AGT3Car::UpdateVisuals(float DeltaSeconds)
{
	SetActorLocationAndRotation(Physics.Position * 100.0, Physics.Rotation);

	for (int32 i = 0; i < 4; ++i)
	{
		const FGT3Wheel& W = Physics.Wheels[i];
		const double Radius = i < 2 ? Physics.Setup.RadiusFront : Physics.Setup.RadiusRear;
		const double Z = -(FMath::Min(W.Drop, Physics.Setup.CgHeight + 0.08) - Radius);
		const FQuat Spin(FVector::RightVector, W.Spin);
		const FQuat Turn(FVector::UpVector, W.Steer);
		WheelMesh[i]->SetRelativeLocationAndRotation(FVector(W.Mount.X, W.Mount.Y, Z) * 100.0, Turn * Spin);
	}

	const FVector Fwd = Physics.Rotation.GetForwardVector();
	const FVector Flat = FVector(Fwd.X, Fwd.Y, 0).GetSafeNormal();
	const FVector Target = Physics.Position - Flat * 6.2 + FVector(0, 0, 1.7);
	// Follow the car's velocity so the camera does not trail further behind at speed.
	ChasePosition += Physics.Velocity * DeltaSeconds;
	ChasePosition = FMath::VInterpTo(ChasePosition, Target, DeltaSeconds, 7.f);
	const FVector Look = Physics.Position + Flat * 3.0 + FVector(0, 0, 0.6);
	ChaseCamera->SetWorldLocationAndRotation(ChasePosition * 100.0, (Look - ChasePosition).Rotation());
}
