#pragma once

#include "CoreMinimal.h"
#include "Components/SynthComponent.h"
#include <atomic>
#include "GT3Audio.generated.h"

/** What the car is doing, as far as the sound cares. */
struct FGT3SoundState
{
	float Rpm = 1500.f;
	float Throttle = 0.f;   // after traction control and shift cut
	float Speed = 0.f;      // m/s
	float Slide = 0.f;      // 0 gripping, 1 fully sliding
	float Kerb = 0.f;       // 1 while a wheel is on a kerb
};

/** Procedural cross-plane V8, transmission whine, tyres and wind. Plain C++ so it can be rendered offline. */
class FGT3Synth
{
public:
	void Init(float InSampleRate);
	void Render(const FGT3SoundState& Target, float* Out, int32 NumSamples);

private:
	struct FResonator
	{
		float A1 = 0, A2 = 0, Gain = 0, Y1 = 0, Y2 = 0;
		void Set(float Hz, float Bandwidth, float SampleRate);
		float Process(float X);
	};

	float Noise();

	float SampleRate = 48000.f;
	FGT3SoundState State;
	FResonator Exhaust[3];
	FResonator Intake;
	FResonator Squeal[2];
	float Crank = 0.f;        // position in the four-stroke cycle, 0..8 firing slots
	int32 LastSlot = 0;
	float Pulse = 0.f, PulseDecay = 0.99f, Pop = 0.f;
	float WhinePhase = 0.f, KerbPhase = 0.f, Wind = 0.f, DcIn = 0.f, DcOut = 0.f;
	uint32 Seed = 0x1234567u;
};

/** Plays FGT3Synth in the world. The car pushes state to it every frame. */
UCLASS()
class UGT3AudioComponent : public USynthComponent
{
	GENERATED_BODY()

public:
	UGT3AudioComponent(const FObjectInitializer& Initializer);
	void SetState(const FGT3SoundState& In);

protected:
	virtual bool Init(int32& SampleRate) override;
	virtual int32 OnGenerateAudio(float* OutAudio, int32 NumSamples) override;

private:
	FGT3Synth Synth;
	std::atomic<float> Rpm{ 1500.f }, Throttle{ 0.f }, Speed{ 0.f }, Slide{ 0.f }, Kerb{ 0.f };
};
