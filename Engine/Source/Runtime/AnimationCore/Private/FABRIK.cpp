// Copyright Epic Games, Inc. All Rights Reserved.
// Use of this file is governed by the Unreal Engine End User License Agreement in LICENSE.txt (https://www.unrealengine.com/eula), unless a custom license from Epic governs your use.

#include "FABRIK.h"
#include "Misc/Optional.h"

#include UE_INLINE_GENERATED_CPP_BY_NAME(FABRIK)

namespace AnimationCore
{
	/////////////////////////////////////////////////////
	// Implementation of the FABRIK IK Algorithm
	// Please see http://andreasaristidou.com/publications/FABRIK.pdf for more details

	namespace FabrikLocals
	{
		/**
		 * Anderson acceleration of the FABRIK iteration (D. G. Anderson, "Iterative Procedures for Nonlinear Integral Equations", 1965).
		 * Predicts from the last passes where the joints between root and tip will settle. This matters for nearly straight chains,
		 * where plain passes come closer to the target only very slowly.
		 */
		struct FAccelerator
		{
			/** Number of plain passes before acceleration starts. Chains that get there sooner are not affected at all. */
			static constexpr int32 NumPlainPasses = 3;

			/** Remembers the joint positions that go into a pass. */
			void BeginPass(const TArray<FFABRIKChainLink>& Chain)
			{
				Input.SetNumUninitialized(Chain.Num() - 2, EAllowShrinking::No);
				for (int32 Index = 0; Index < Input.Num(); Index++)
				{
					Input[Index] = Chain[Index + 1].Position;
				}
			}

			/** Replaces the result of a pass by the predicted one, but only if that brings the chain closer to the target. */
			void EndPass(TArray<FFABRIKChainLink>& InOutChain, const FVector& TargetPosition, double& InOutSlop)
			{
				int32 const NumJoints = Input.Num();
				bool const bHasPreviousPass = PreviousStep.Num() > 0;
				PreviousStep.SetNumUninitialized(NumJoints, EAllowShrinking::No);
				PreviousOutput.SetNumUninitialized(NumJoints, EAllowShrinking::No);
				if (bHasPreviousPass)
				{
					StepChange[NextChange].SetNumUninitialized(NumJoints, EAllowShrinking::No);
					OutputChange[NextChange].SetNumUninitialized(NumJoints, EAllowShrinking::No);
				}
				for (int32 Index = 0; Index < NumJoints; Index++)
				{
					FVector const Output = InOutChain[Index + 1].Position;
					FVector const Step = Output - Input[Index];
					if (bHasPreviousPass)
					{
						StepChange[NextChange][Index] = Step - PreviousStep[Index];
						OutputChange[NextChange][Index] = Output - PreviousOutput[Index];
					}
					PreviousStep[Index] = Step;
					PreviousOutput[Index] = Output;
				}
				if (!bHasPreviousPass)
				{
					return;
				}
				NextChange = (NextChange + 1) % MaxHistory;
				NumChanges = FMath::Min(NumChanges + 1, MaxHistory);

				double Weights[MaxHistory];
				if (!SolveWeights(Weights))
				{
					return;
				}

				// Predict the joints, and restore the bone lengths from the root
				Predicted.SetNumUninitialized(NumJoints, EAllowShrinking::No);
				FVector ParentPosition = InOutChain[0].Position;
				for (int32 Index = 0; Index < NumJoints; Index++)
				{
					FVector Position = PreviousOutput[Index];
					for (int32 Change = 0; Change < NumChanges; Change++)
					{
						Position -= OutputChange[Change][Index] * Weights[Change];
					}
					Predicted[Index] = ParentPosition + (Position - ParentPosition).GetUnsafeNormal() * InOutChain[Index + 1].Length;
					ParentPosition = Predicted[Index];
				}

				// This is also false if the prediction is not finite
				double const PredictedSlop = FMath::Abs(InOutChain.Last().Length - FVector::Dist(ParentPosition, TargetPosition));
				if (PredictedSlop < InOutSlop)
				{
					InOutSlop = PredictedSlop;
					for (int32 Index = 0; Index < NumJoints; Index++)
					{
						InOutChain[Index + 1].Position = Predicted[Index];
					}
				}
			}

		private:
			static constexpr int32 MaxHistory = 3;

			/** One entry per joint between root and tip. Chains of ordinary length need no allocation. */
			using FJointVectors = TArray<FVector, TInlineAllocator<24>>;

			/** Least squares: finds the combination of the remembered changes that cancels as much as possible of the last step. */
			bool SolveWeights(double (&OutWeights)[MaxHistory]) const
			{
				double Matrix[MaxHistory][MaxHistory];
				double Trace = 0.0;
				for (int32 Row = 0; Row < NumChanges; Row++)
				{
					for (int32 Column = 0; Column <= Row; Column++)
					{
						Matrix[Row][Column] = Matrix[Column][Row] = Dot(StepChange[Row], StepChange[Column]);
					}
					OutWeights[Row] = Dot(StepChange[Row], PreviousStep);
					Trace += Matrix[Row][Row];
				}
				// Avoids large weights when changes are almost parallel. Without this, joints could jump while a target moves smoothly.
				// It also keeps the matrix positive definite, so elimination needs no pivoting.
				for (int32 Row = 0; Row < NumChanges; Row++)
				{
					Matrix[Row][Row] += 1e-2 * Trace;
				}

				for (int32 Pivot = 0; Pivot < NumChanges; Pivot++)
				{
					if (!(Matrix[Pivot][Pivot] > 0.0))
					{
						return false;
					}
					for (int32 Row = Pivot + 1; Row < NumChanges; Row++)
					{
						double const Factor = Matrix[Row][Pivot] / Matrix[Pivot][Pivot];
						for (int32 Column = Pivot; Column < NumChanges; Column++)
						{
							Matrix[Row][Column] -= Factor * Matrix[Pivot][Column];
						}
						OutWeights[Row] -= Factor * OutWeights[Pivot];
					}
				}
				for (int32 Row = NumChanges - 1; Row >= 0; Row--)
				{
					for (int32 Column = Row + 1; Column < NumChanges; Column++)
					{
						OutWeights[Row] -= Matrix[Row][Column] * OutWeights[Column];
					}
					OutWeights[Row] /= Matrix[Row][Row];
				}
				return true;
			}

			static double Dot(const FJointVectors& A, const FJointVectors& B)
			{
				double Sum = 0.0;
				for (int32 Index = 0; Index < A.Num(); Index++)
				{
					Sum += A[Index] | B[Index];
				}
				return Sum;
			}

			FJointVectors Input;
			FJointVectors Predicted;
			FJointVectors PreviousStep;
			FJointVectors PreviousOutput;
			FJointVectors StepChange[MaxHistory];
			FJointVectors OutputChange[MaxHistory];
			int32 NumChanges = 0;
			int32 NextChange = 0;
		};
	}

	bool SolveFabrik(TArray<FFABRIKChainLink>& InOutChain, const FVector& TargetPosition, double MaximumReach, double Precision, int32 MaxIterations)
	{
		bool bBoneLocationUpdated = false;
		double const RootToTargetDistSq = FVector::DistSquared(InOutChain[0].Position, TargetPosition);
		int32 const NumChainLinks = InOutChain.Num();

		// FABRIK algorithm - bone translation calculation
		// If the effector is further away than the distance from root to tip, simply move all bones in a line from root to effector location
		if (RootToTargetDistSq > FMath::Square(MaximumReach))
		{
			for (int32 LinkIndex = 1; LinkIndex < NumChainLinks; LinkIndex++)
			{
				FFABRIKChainLink const & ParentLink = InOutChain[LinkIndex - 1];
				FFABRIKChainLink & CurrentLink = InOutChain[LinkIndex];
				CurrentLink.Position = ParentLink.Position + (TargetPosition - ParentLink.Position).GetUnsafeNormal() * CurrentLink.Length;
			}
			bBoneLocationUpdated = true;
		}
		else // Effector is within reach, calculate bone translations to position tip at effector location
		{
			int32 const TipBoneLinkIndex = NumChainLinks - 1;

			// Check distance between tip location and effector location
			double Slop = FVector::Dist(InOutChain[TipBoneLinkIndex].Position, TargetPosition);
			if (Slop > Precision)
			{
				// Set tip bone at end effector location.
				InOutChain[TipBoneLinkIndex].Position = TargetPosition;

				// Only created when it is needed, so that targets that are easy to reach cost no more than plain passes
				TOptional<FabrikLocals::FAccelerator> Accelerator;
				int32 IterationCount = 0;
				while ((Slop > Precision) && (IterationCount++ < MaxIterations))
				{
					// Chains of two or three bones gain little from acceleration
					bool const bAccelerate = TipBoneLinkIndex > 3 && IterationCount >= FabrikLocals::FAccelerator::NumPlainPasses;
					if (bAccelerate)
					{
						if (!Accelerator.IsSet())
						{
							Accelerator.Emplace();
						}
						Accelerator->BeginPass(InOutChain);
					}

					// "Forward Reaching" stage - adjust bones from end effector.
					for (int32 LinkIndex = TipBoneLinkIndex - 1; LinkIndex > 0; LinkIndex--)
					{
						FFABRIKChainLink & CurrentLink = InOutChain[LinkIndex];
						FFABRIKChainLink const & ChildLink = InOutChain[LinkIndex + 1];

						CurrentLink.Position = ChildLink.Position + (CurrentLink.Position - ChildLink.Position).GetUnsafeNormal() * ChildLink.Length;
					}

					// "Backward Reaching" stage - adjust bones from root.
					for (int32 LinkIndex = 1; LinkIndex < TipBoneLinkIndex; LinkIndex++)
					{
						FFABRIKChainLink const & ParentLink = InOutChain[LinkIndex - 1];
						FFABRIKChainLink & CurrentLink = InOutChain[LinkIndex];

						CurrentLink.Position = ParentLink.Position + (CurrentLink.Position - ParentLink.Position).GetUnsafeNormal() * CurrentLink.Length;
					}

					// Re-check distance between tip location and effector location
					// Since we're keeping tip on top of effector location, check with its parent bone.
					Slop = FMath::Abs(InOutChain[TipBoneLinkIndex].Length - FVector::Dist(InOutChain[TipBoneLinkIndex - 1].Position, TargetPosition));

					if (bAccelerate && Slop > Precision)
					{
						Accelerator->EndPass(InOutChain, TargetPosition, Slop);
					}
				}

				// Place tip bone based on how close we got to target.
				{
					FFABRIKChainLink const & ParentLink = InOutChain[TipBoneLinkIndex - 1];
					FFABRIKChainLink & CurrentLink = InOutChain[TipBoneLinkIndex];

					CurrentLink.Position = ParentLink.Position + (CurrentLink.Position - ParentLink.Position).GetUnsafeNormal() * CurrentLink.Length;
				}

				bBoneLocationUpdated = true;
			}
		}

		return bBoneLocationUpdated;
	}
}

