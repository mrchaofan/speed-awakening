#include "SALook.h"
#include "Framework/Application/IInputProcessor.h"
#include "Framework/Application/SlateApplication.h"

void FSALook::Update(float Dt, const FVector2f& Held, const FVector2f& Move, float Sens, float YawMax, float Lo, float Hi)
{
	const bool bHeld = !Held.IsZero(), bMove = !Move.IsZero();
	if (bHeld || bMove)
	{
		Back = -1; V = bHeld ? V + (Held * FVector2f(KeyYaw, KeyPitch) * Sens - V) * (1 - FMath::Exp(-Dt / .06f)) : FVector2f::ZeroVector; Yaw += V.X * Dt + Move.X * Sens; Pitch += V.Y * Dt + Move.Y * Sens;
		Src = bHeld ? ESrc::Held : ESrc::Move; Wait = Idle;
	}
	else if (Src != ESrc::None)
	{
		V = FVector2f::ZeroVector; if (Back < 0 && (Src == ESrc::Held || (Wait -= Dt) <= 1e-4f)) { Back = 0; Y0 = Yaw; P0 = Pitch; }
		if (Back >= 0) { Back = FMath::Min(Back + Dt / BackTime, 1.f); const float K = 1 - Back * Back * (3 - 2 * Back); Yaw = Y0 * K; Pitch = P0 * K; if (Back >= 1) Reset(); }
	}
	Yaw = YawMax >= 180 ? FRotator3f::NormalizeAxis(Yaw) : FMath::Clamp(Yaw, -YawMax, YawMax); Pitch = FMath::Clamp(Pitch, Lo, Hi);
}

namespace
{
	FVector2f Acc = FVector2f::ZeroVector; uint64 Live = 0; bool bLive = false;
	class FSALookProc : public IInputProcessor
	{
	public:
		virtual void Tick(const float, FSlateApplication&, TSharedRef<ICursor>) override {}
		virtual bool HandleMouseWheelOrGestureEvent(FSlateApplication&, const FPointerEvent& W, const FPointerEvent* G) override
		{
			if (!bLive || GFrameCounter > Live + 2) return false;   // 菜单、车库、片头里不接管
			if (!G) { const float D = W.GetWheelDelta() * 30; Acc += W.IsShiftDown() ? FVector2f(D, 0) : FVector2f(0, D); return true; }
			if (G->GetGestureType() != EGestureEvent::Scroll) return false;
			const FVector2f D = FVector2f(G->GetGestureDelta()); const float Sg = G->IsDirectionInvertedFromDevice() ? 1.f : -1.f; Acc += FVector2f(D.X, -D.Y) * Sg; return true;   // 按手指方向算，与系统“自然滚动”开关无关，和单指移动一致
		}
		virtual const TCHAR* GetDebugName() const override { return TEXT("SALook"); }
	};
	TSharedPtr<FSALookProc> Proc;
}
void SALookIn::Hook() { if (!Proc && FSlateApplication::IsInitialized()) { Proc = MakeShared<FSALookProc>(); FSlateApplication::Get().RegisterInputPreProcessor(Proc); } }
void SALookIn::Unhook() { if (Proc && FSlateApplication::IsInitialized()) FSlateApplication::Get().UnregisterInputPreProcessor(Proc); Proc.Reset(); bLive = false; Acc = FVector2f::ZeroVector; }
FVector2f SALookIn::Take(bool bOn) { const FVector2f R = bOn ? Acc : FVector2f::ZeroVector; Acc = FVector2f::ZeroVector; bLive = bOn; Live = GFrameCounter; return R; }
