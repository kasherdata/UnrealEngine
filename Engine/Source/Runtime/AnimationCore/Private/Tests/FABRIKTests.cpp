// Copyright Epic Games, Inc. All Rights Reserved.
// Use of this file is governed by the Unreal Engine End User License Agreement in LICENSE.txt (https://www.unrealengine.com/eula), unless a custom license from Epic governs your use.

#include "FABRIK.h"
#include "Math/RandomStream.h"
#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace UE::AnimationCore::FabrikTestLocals
{
	constexpr double Precision = 1.0;

	struct FTestChain
	{
		TArray<FFABRIKChainLink> Links;
		double Reach = 0.0;
	};

	/** A chain that bends by up to 30 degrees at every joint. */
	FTestChain MakeChain(FRandomStream& Random, int32 NumBones)
	{
		FTestChain Chain;
		FVector Position = FVector::ZeroVector;
		FVector Direction = Random.VRand();
		Chain.Links.Emplace(Position, 0.0, 0, 0);
		for (int32 Bone = 1; Bone <= NumBones; ++Bone)
		{
			const double Length = Random.FRandRange(10.0f, 30.0f);
			Direction = FQuat(Random.VRand(), FMath::DegreesToRadians(Random.FRandRange(-30.0f, 30.0f))).RotateVector(Direction);
			Position += Direction * Length;
			Chain.Links.Emplace(Position, Length, Bone, Bone);
			Chain.Reach += Length;
		}
		return Chain;
	}

	/** Calls with a single iteration each run the same passes without acceleration, because nothing is remembered between calls. */
	void SolvePlain(FTestChain& Chain, const FVector& Target, int32 NumIterations)
	{
		for (int32 Iteration = 0; Iteration < NumIterations; ++Iteration)
		{
			::AnimationCore::SolveFabrik(Chain.Links, Target, Chain.Reach, Precision, 1);
		}
	}

	double GetMiss(const FTestChain& Chain, const FVector& Target)
	{
		return FVector::Dist(Chain.Links.Last().Position, Target);
	}

	/** Very large if any position is not finite. */
	double GetMaxLengthError(const FTestChain& Chain)
	{
		double MaxError = 0.0;
		for (int32 Index = 1; Index < Chain.Links.Num(); ++Index)
		{
			const double Error = FMath::Abs(FVector::Dist(Chain.Links[Index].Position, Chain.Links[Index - 1].Position) - Chain.Links[Index].Length);
			MaxError = FMath::Max(MaxError, FMath::IsFinite(Error) ? Error : UE_DOUBLE_BIG_NUMBER);
		}
		return MaxError;
	}

	bool ArePositionsIdentical(const FTestChain& A, const FTestChain& B)
	{
		for (int32 Index = 0; Index < A.Links.Num(); ++Index)
		{
			if (A.Links[Index].Position != B.Links[Index].Position)
			{
				return false;
			}
		}
		return true;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFabrikReachTest, "System.AnimationCore.FABRIK.Reach", EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)
bool FFabrikReachTest::RunTest(const FString& Parameters)
{
	using namespace UE::AnimationCore::FabrikTestLocals;

	constexpr int32 NumCases = 200;
	constexpr int32 MaxIterations = 10;
	for (int32 NumBones : { 2, 4, 10, 20 })
	{
		for (double ReachFraction : { 0.80, 0.95, 0.99 })
		{
			FRandomStream Random(1000 * NumBones + FMath::RoundToInt32(100 * ReachFraction));
			int32 NumMissed = 0;
			int32 NumWorse = 0;
			double SumMiss = 0.0;
			double SumPlainMiss = 0.0;
			double MaxLengthError = 0.0;
			for (int32 Case = 0; Case < NumCases; ++Case)
			{
				FTestChain Chain = MakeChain(Random, NumBones);
				FTestChain PlainChain = Chain;
				const FVector Target = Random.VRand() * (ReachFraction * Chain.Reach);
				::AnimationCore::SolveFabrik(Chain.Links, Target, Chain.Reach, Precision, MaxIterations);
				SolvePlain(PlainChain, Target, MaxIterations);

				const double Miss = GetMiss(Chain, Target);
				const double PlainMiss = GetMiss(PlainChain, Target);
				SumMiss += Miss;
				SumPlainMiss += PlainMiss;
				NumMissed += Miss > Precision + UE_DOUBLE_KINDA_SMALL_NUMBER;
				NumWorse += Miss > FMath::Max(Precision, PlainMiss) + UE_DOUBLE_KINDA_SMALL_NUMBER;
				MaxLengthError = FMath::Max(MaxLengthError, GetMaxLengthError(Chain));
			}

			const FString Description = FString::Printf(TEXT("%d bones, target at %.0f%% of the reach"), NumBones, 100 * ReachFraction);
			if (NumBones == 20 && ReachFraction > 0.98)
			{
				// Too many bones to always arrive within the allowed passes, but much closer than with plain passes
				TestTrue(FString::Printf(TEXT("%s: misses by %.2f on average, with plain passes by %.2f"), *Description, SumMiss / NumCases, SumPlainMiss / NumCases), SumMiss < 0.2 * SumPlainMiss);
			}
			else
			{
				TestEqual(FString::Printf(TEXT("%s: chains that missed the target"), *Description), NumMissed, 0);
			}
			TestEqual(FString::Printf(TEXT("%s: chains that end farther away than with plain passes"), *Description), NumWorse, 0);
			TestTrue(FString::Printf(TEXT("%s: bone lengths are kept"), *Description), MaxLengthError < 1e-9);
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFabrikPlainPassesTest, "System.AnimationCore.FABRIK.PlainPasses", EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)
bool FFabrikPlainPassesTest::RunTest(const FString& Parameters)
{
	using namespace UE::AnimationCore::FabrikTestLocals;

	// Results after up to three passes, which is enough for targets that are easy to reach, are the plain ones to the last bit.
	// For two and three bones, that is true for any number of passes.
	FRandomStream Random(1);
	for (int32 Case = 0; Case < 200; ++Case)
	{
		const int32 NumBones = Case < 50 ? Random.RandRange(2, 3) : Random.RandRange(4, 20);
		FTestChain Chain = MakeChain(Random, NumBones);
		FTestChain PlainChain = Chain;
		const FVector Target = Random.VRand() * (Random.FRandRange(0.3f, 0.99f) * Chain.Reach);
		const int32 NumIterations = NumBones <= 3 ? 10 : Random.RandRange(1, 3);
		::AnimationCore::SolveFabrik(Chain.Links, Target, Chain.Reach, Precision, NumIterations);
		SolvePlain(PlainChain, Target, NumIterations);
		UTEST_TRUE(TEXT("Identical to plain passes"), ArePositionsIdentical(Chain, PlainChain));
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFabrikMovingTargetTest, "System.AnimationCore.FABRIK.MovingTarget", EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)
bool FFabrikMovingTargetTest::RunTest(const FString& Parameters)
{
	using namespace UE::AnimationCore::FabrikTestLocals;

	// The target moves on a circle around the root by 0.5% of the reach per frame, and each frame starts from the same pose,
	// like an animation node does. No joint may jump from one frame to the next.
	constexpr int32 NumMotions = 50;
	constexpr int32 NumFrames = 240;
	constexpr double ReachFraction = 0.99;
	for (int32 NumBones : { 4, 6, 10 })
	{
		FRandomStream Random(NumBones);
		double MaxStep = 0.0;
		for (int32 Motion = 0; Motion < NumMotions; ++Motion)
		{
			const FTestChain Pose = MakeChain(Random, NumBones);
			const FVector Start = Random.VRand();
			const FVector Axis = (Start ^ Random.VRand()).GetSafeNormal();
			FTestChain LastChain;
			for (int32 Frame = 0; Frame < NumFrames; ++Frame)
			{
				FTestChain Chain = Pose;
				const FVector Target = FQuat(Axis, Frame * 0.005 / ReachFraction).RotateVector(Start) * (ReachFraction * Chain.Reach);
				::AnimationCore::SolveFabrik(Chain.Links, Target, Chain.Reach, 0.01 * Chain.Reach, 10);
				for (int32 Index = 0; Frame > 0 && Index <= NumBones; ++Index)
				{
					MaxStep = FMath::Max(MaxStep, FVector::Dist(Chain.Links[Index].Position, LastChain.Links[Index].Position) / Chain.Reach);
				}
				LastChain = MoveTemp(Chain);
			}
		}
		TestTrue(FString::Printf(TEXT("%d bones: the largest step of a joint is %.2f%% of the reach"), NumBones, 100 * MaxStep), MaxStep < 0.025);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFabrikSpecialCasesTest, "System.AnimationCore.FABRIK.SpecialCases", EAutomationTestFlags_ApplicationContextMask | EAutomationTestFlags::EngineFilter)
bool FFabrikSpecialCasesTest::RunTest(const FString& Parameters)
{
	using namespace UE::AnimationCore::FabrikTestLocals;

	// Out of reach: the chain points at the target
	{
		FRandomStream Random(2);
		FTestChain Chain = MakeChain(Random, 10);
		const FVector Direction = Random.VRand();
		::AnimationCore::SolveFabrik(Chain.Links, Direction * (1.5 * Chain.Reach), Chain.Reach, Precision, 10);
		TestTrue(TEXT("Out of reach: the chain is stretched towards the target"), Chain.Links.Last().Position.Equals(Direction * Chain.Reach, 1e-6));
	}

	// Straight chain with the target on its line: passes cannot bend it, the result has to stay finite
	for (double Fraction : { -0.47, 0.53, 0.95, 1.0 })
	{
		FTestChain Chain;
		Chain.Links.Emplace(FVector::ZeroVector, 0.0, 0, 0);
		for (int32 Bone = 1; Bone <= 10; ++Bone)
		{
			Chain.Links.Emplace(FVector(20.0 * Bone, 0.0, 0.0), 20.0, Bone, Bone);
		}
		Chain.Reach = 200.0;
		FTestChain PlainChain = Chain;
		const FVector Target(Fraction * Chain.Reach, 0.0, 0.0);
		::AnimationCore::SolveFabrik(Chain.Links, Target, Chain.Reach, Precision, 10);
		SolvePlain(PlainChain, Target, 10);
		TestTrue(FString::Printf(TEXT("Straight chain, target at %.2f of the reach: bone lengths are kept"), Fraction), GetMaxLengthError(Chain) < 1e-9);
		TestTrue(FString::Printf(TEXT("Straight chain, target at %.2f of the reach: not worse than plain passes"), Fraction),
			GetMiss(Chain, Target) <= FMath::Max(Precision, GetMiss(PlainChain, Target)) + UE_DOUBLE_KINDA_SMALL_NUMBER);
	}

	// Chains that do not fit into the inline storage, and repeated runs
	{
		FRandomStream Random(3);
		FTestChain Chain = MakeChain(Random, 60);
		FTestChain SecondChain = Chain;
		const FVector Target = Random.VRand() * (0.8 * Chain.Reach);
		::AnimationCore::SolveFabrik(Chain.Links, Target, Chain.Reach, Precision, 10);
		::AnimationCore::SolveFabrik(SecondChain.Links, Target, SecondChain.Reach, Precision, 10);
		TestTrue(TEXT("Long chain: reaches the target"), GetMiss(Chain, Target) <= Precision + UE_DOUBLE_KINDA_SMALL_NUMBER);
		TestTrue(TEXT("Long chain: bone lengths are kept"), GetMaxLengthError(Chain) < 1e-9);
		TestTrue(TEXT("Repeated runs give identical results"), ArePositionsIdentical(Chain, SecondChain));
	}
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
