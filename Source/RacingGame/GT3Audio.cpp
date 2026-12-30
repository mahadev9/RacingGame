#include "GT3Audio.h"

void FGT3Synth::FResonator::Set(float Hz, float Bandwidth, float InSampleRate)
{
	const float R = FMath::Exp(-UE_PI * Bandwidth / InSampleRate);
	const float W = UE_TWO_PI * Hz / InSampleRate;
	A1 = 2.f * R * FMath::Cos(W);
	A2 = -R * R;
	Gain = (1.f - R) * 2.f * FMath::Sin(W);
}

float FGT3Synth::FResonator::Process(float X)
{
	const float Y = Gain * X + A1 * Y1 + A2 * Y2;
	Y2 = Y1;
	Y1 = Y;
	return Y;
}

float FGT3Synth::Noise()
{
	Seed = Seed * 196314165u + 907633515u;
	return static_cast<float>(Seed) / 2147483648.f - 1.f;
}

void FGT3Synth::Init(float InSampleRate)
{
	SampleRate = InSampleRate;
	Exhaust[0].Set(105.f, 70.f, SampleRate);
	Exhaust[1].Set(390.f, 180.f, SampleRate);
	Exhaust[2].Set(1150.f, 500.f, SampleRate);
	Squeal[0].Set(830.f, 60.f, SampleRate);
	Squeal[1].Set(1240.f, 110.f, SampleRate);
}

void FGT3Synth::Render(const FGT3SoundState& Target, float* Out, int32 NumSamples)
{
	// Uneven firing strengths give a cross-plane V8 its half-order burble.
	static const float Cylinder[8] = { 1.00f, 0.72f, 0.92f, 0.60f, 0.85f, 1.00f, 0.66f, 0.88f };
	const float Smooth = 1.f - FMath::Exp(-1.f / (0.015f * SampleRate));

	for (int32 i = 0; i < NumSamples; ++i)
	{
		State.Rpm += (Target.Rpm - State.Rpm) * Smooth;
		State.Throttle += (Target.Throttle - State.Throttle) * Smooth;
		State.Speed += (Target.Speed - State.Speed) * Smooth;
		State.Slide += (Target.Slide - State.Slide) * Smooth;
		State.Kerb += (Target.Kerb - State.Kerb) * Smooth;

		const float Revs = FMath::Clamp((State.Rpm - 1500.f) / 6000.f, 0.f, 1.f);
		if ((i & 63) == 0)
		{
			Intake.Set(350.f + 1500.f * Revs, 400.f, SampleRate);
		}

		// Four firing slots per crank revolution
		Crank = FMath::Fmod(Crank + State.Rpm / 60.f * 4.f / SampleRate, 8.f);
		const int32 Slot = FMath::FloorToInt32(Crank);
		if (Slot != LastSlot)
		{
			LastSlot = Slot;
			const float Load = 0.30f + 0.70f * State.Throttle;
			Pulse = Cylinder[Slot & 7] * Load * (1.f + 0.12f * Noise());
			PulseDecay = FMath::Exp(-1.f / ((0.0022f - 0.0012f * Revs) * SampleRate));
			if (State.Throttle < 0.08f && State.Rpm > 4200.f && Noise() > 0.93f)
			{
				Pop = 1.f; // unburnt fuel on the overrun
			}
		}
		const float Excite = Pulse * (1.f + 0.35f * Noise());
		Pulse *= PulseDecay;
		const float Crackle = Pop * Noise();
		Pop *= 0.995f;

		const float Source = Excite + Crackle * 0.9f;
		float Engine = Exhaust[0].Process(Source) * 4.0f
			+ Exhaust[1].Process(Source) * 3.2f
			+ Exhaust[2].Process(Source) * (1.2f + 2.0f * State.Throttle * Revs)
			+ Source * 0.10f
			+ Intake.Process(Noise()) * State.Throttle * (0.25f + 0.5f * Revs);
		Engine = FMath::Tanh(Engine * (1.1f + 0.9f * State.Throttle)) * (0.42f + 0.28f * Revs);

		// Straight-cut gears
		WhinePhase = FMath::Fmod(WhinePhase + FMath::Min(State.Speed * 31.f, 4000.f) / SampleRate, 1.f);
		const float Whine = FMath::Sin(UE_TWO_PI * WhinePhase) * FMath::Min(State.Speed / 60.f, 1.f) * 0.035f;

		const float SquealNoise = Noise();
		const float Tyres = (Squeal[0].Process(SquealNoise) + Squeal[1].Process(SquealNoise) * 0.6f)
			* State.Slide * FMath::Min(State.Speed / 12.f, 1.f) * 1.6f;

		Wind += (Noise() - Wind) * 0.06f;
		const float Air = Wind * FMath::Square(FMath::Min(State.Speed / 80.f, 1.f)) * 0.45f;

		KerbPhase = FMath::Fmod(KerbPhase + FMath::Max(State.Speed / 0.9f, 1.f) / SampleRate, 1.f);
		const float Rumble = State.Kerb * (KerbPhase < 0.3f ? Noise() * 0.25f : 0.f);

		const float Mix = Engine + Whine + Tyres + Air + Rumble;
		DcOut = Mix - DcIn + 0.997f * DcOut; // remove offset
		DcIn = Mix;
		Out[i] = FMath::Clamp(DcOut * 1.8f, -1.f, 1.f);
	}
}

UGT3AudioComponent::UGT3AudioComponent(const FObjectInitializer& Initializer)
	: Super(Initializer)
{
	NumChannels = 1;
	bAllowSpatialization = false; // the player's own car
}

void UGT3AudioComponent::SetState(const FGT3SoundState& In)
{
	Rpm = In.Rpm;
	Throttle = In.Throttle;
	Speed = In.Speed;
	Slide = In.Slide;
	Kerb = In.Kerb;
}

bool UGT3AudioComponent::Init(int32& SampleRate)
{
	NumChannels = 1;
	Synth.Init(static_cast<float>(SampleRate));
	return true;
}

int32 UGT3AudioComponent::OnGenerateAudio(float* OutAudio, int32 NumSamples)
{
	const FGT3SoundState State{ Rpm.load(), Throttle.load(), Speed.load(), Slide.load(), Kerb.load() };
	Synth.Render(State, OutAudio, NumSamples);
	return NumSamples;
}
