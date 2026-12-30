#include "GT3TestLibrary.h"
#include "GT3Driver.h"
#include "GT3Audio.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

FString UGT3TestLibrary::RunPhysicsReport()
{
	FRingTrack Track;
	if (!Track.Load()) { return TEXT("Track data missing"); }

	FGT3Physics Car;
	Car.Init(&Track);
	FGT3Driver Driver;
	Driver.Init(&Track);
	FString Out = FString::Printf(TEXT("Lap length %.0f m\n"), Track.Length());

	// At rest
	Car.Reset(0);
	for (int32 i = 0; i < 3000; ++i) { Car.StepOnce(FGT3Input{ 0, 1, 0 }); }
	Out += FString::Printf(TEXT("Rest: speed %.2f km/h, loads %.0f %.0f %.0f %.0f N\n"),
		Car.SpeedKmh(), Car.Wheels[0].Load, Car.Wheels[1].Load, Car.Wheels[2].Load, Car.Wheels[3].Load);

	// Acceleration on the main straight, steering held to the centreline
	Car.Reset(Track.Length() - 320.0);
	double T100 = -1, T200 = -1, Top = 0;
	for (int32 i = 0; i < 12000; ++i)
	{
		FGT3Input In = Driver.Drive(Car);
		In.Throttle = 1; In.Brake = 0;
		Car.StepOnce(In);
		if (T100 < 0 && Car.SpeedKmh() >= 100) { T100 = i * FGT3Physics::Step; }
		if (T200 < 0 && Car.SpeedKmh() >= 200) { T200 = i * FGT3Physics::Step; }
		Top = FMath::Max(Top, Car.SpeedKmh());
		if (Car.Centre().S > 180 && Car.Centre().S < 600) { break; }
	}
	Out += FString::Printf(TEXT("0-100 %.2f s, 0-200 %.2f s, reached %.0f km/h\n"), T100, T200, Top);

	// Full-pedal braking from the speed just reached
	const double From = Car.SpeedKmh();
	const FVector Start = Car.Position;
	int32 Steps = 0;
	while (Car.SpeedKmh() > 5 && Steps < 15000)
	{
		Car.StepOnce(FGT3Input{ 0, 1, 0 });
		++Steps;
	}
	Out += FString::Printf(TEXT("Braking %.0f-5 km/h: %.0f m, %.2f s\n"), From, FVector::Dist(Start, Car.Position), Steps * FGT3Physics::Step);

	// Flying lap: one out lap, then time the next
	Car.Reset(0);
	int32 Lap = 0, LapStart = 0, OffSteps = 0;
	double PrevS = 0, MaxSpeed = 0, MaxLat = 0, MaxLong = 0;
	for (int32 i = 0; i < 400000 && Lap < 2; ++i)
	{
		const FGT3Input In = Driver.Drive(Car);
		Car.StepOnce(In);
		const double S = Car.Centre().S;
		if (Lap == 1 && (i % 500) == 0 && FMath::Abs(Car.Centre().Lateral) > FRingTrack::HalfWidth)
		{
			const FVector Local = Car.Rotation.UnrotateVector(Car.Velocity);
			Out += FString::Printf(TEXT("s %4.0f v %3.0f lat %6.1f slide %5.1f steer %5.2f thr %.2f brk %.2f g%d\n"),
				S, Car.SpeedKmh(), Car.Centre().Lateral,
				FMath::RadiansToDegrees(FMath::Atan2(Local.Y, FMath::Max(Local.X, 1.0))),
				In.Steer, In.Throttle, In.Brake, Car.Gear);
		}
		if (PrevS > Track.Length() - 100 && S < 100)
		{
			if (++Lap == 1) { LapStart = i; OffSteps = 0; MaxSpeed = 0; }
		}
		PrevS = S;
		MaxSpeed = FMath::Max(MaxSpeed, Car.SpeedKmh());
		MaxLat = FMath::Max(MaxLat, FMath::Abs(Car.LatG));
		MaxLong = FMath::Max(MaxLong, -Car.LongG);
		if (FMath::Abs(Car.Centre().Lateral) > FRingTrack::HalfWidth) { ++OffSteps; }
		if (Lap == 2)
		{
			Out += FString::Printf(TEXT("Lap %.2f s, max %.0f km/h, lateral %.2f g, braking %.2f g, off asphalt %.1f s\n"),
				(i - LapStart) * FGT3Physics::Step, MaxSpeed, MaxLat, MaxLong, OffSteps * FGT3Physics::Step);
		}
	}
	if (Lap < 2)
	{
		Out += FString::Printf(TEXT("Lap not completed: laps %d, stuck near %.0f m, up.z %.2f\n"),
			Lap, Car.Centre().S, Car.Rotation.GetUpVector().Z);
	}
	return Out;
}

FString UGT3TestLibrary::RenderEngineSound()
{
	constexpr int32 Rate = 48000;
	constexpr int32 Block = 480;
	FGT3Synth Synth;
	Synth.Init(Rate);

	// 2 s idle, 5 s pulling through the revs, 2 s overrun with sliding tyres
	TArray<int16> Pcm;
	float Buffer[Block];
	double Peak = 0, Square = 0;
	for (int32 n = 0; n < 900; ++n)
	{
		const float T = n * 0.01f;
		FGT3SoundState S;
		if (T >= 2.f && T < 7.f) { S.Rpm = 2500.f + 5000.f * (T - 2.f) / 5.f; S.Throttle = 1.f; S.Speed = 12.f * (T - 2.f); }
		if (T >= 7.f) { S.Rpm = 6500.f - 1500.f * (T - 7.f); S.Speed = 60.f - 15.f * (T - 7.f); S.Slide = 0.8f; }
		Synth.Render(S, Buffer, Block);
		for (float V : Buffer)
		{
			Peak = FMath::Max<double>(Peak, FMath::Abs(V));
			Square += V * V;
			Pcm.Add(static_cast<int16>(V * 32000.f));
		}
	}

	const int32 DataBytes = Pcm.Num() * sizeof(int16);
	TArray<uint8> Wav;
	auto Tag = [&](const char* C) { Wav.Append(reinterpret_cast<const uint8*>(C), 4); };
	auto U32 = [&](uint32 V) { Wav.Append(reinterpret_cast<const uint8*>(&V), 4); };
	auto U16 = [&](uint16 V) { Wav.Append(reinterpret_cast<const uint8*>(&V), 2); };
	Tag("RIFF"); U32(36 + DataBytes); Tag("WAVE"); Tag("fmt "); U32(16); U16(1); U16(1);
	U32(Rate); U32(Rate * 2); U16(2); U16(16); Tag("data"); U32(DataBytes);
	Wav.Append(reinterpret_cast<const uint8*>(Pcm.GetData()), DataBytes);
	const FString Path = FPaths::ConvertRelativePathToFull(FPaths::ProjectSavedDir() / TEXT("engine_test.wav"));
	FFileHelper::SaveArrayToFile(Wav, *Path);
	return FString::Printf(TEXT("peak %.2f, rms %.3f, %s"), Peak, FMath::Sqrt(Square / Pcm.Num()), *Path);
}