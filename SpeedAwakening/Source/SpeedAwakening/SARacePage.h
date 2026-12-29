#pragma once
#include "CoreMinimal.h"
#include "SARace.h"
#include "Widgets/SLeafWidget.h"

/** 赛事的三张页：选路线、比赛中暂停、结算。版面与配色同 SAMenu，以 1080 高为基准缩放 */
class SSARacePage : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SSARacePage) {} SLATE_END_ARGS()
	enum EPage { Pick, Pause, Result }; void Construct(const FArguments&, USARace* In, EPage P); void Key(const FKey& K, bool bRep); EPage Page = Pick; int32 Row = 0, Btn = 0, Md = 0;   /* Md：0 计时 1 对手 2 漂移 3 锦标赛 */ void SetMd(int32 I);
	virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(100, 100); } virtual int32 OnPaint(const FPaintArgs&, const FGeometry& G, const FSlateRect&, FSlateWindowElementList& O, int32 L, const FWidgetStyle&, bool) const override;
	virtual FReply OnMouseMove(const FGeometry& G, const FPointerEvent& E) override; virtual FReply OnMouseButtonDown(const FGeometry& G, const FPointerEvent& E) override; virtual FReply OnMouseButtonDoubleClick(const FGeometry& G, const FPointerEvent& E) override { return OnMouseButtonDown(G, E); } virtual FReply OnMouseButtonUp(const FGeometry&, const FPointerEvent&) override { return FReply::Handled(); }
	virtual FCursorReply OnCursorQuery(const FGeometry&, const FPointerEvent&) const override { return FCursorReply::Cursor(EMouseCursor::Default); }
private:
	struct FPen; struct FHit { int32 Kind, I; float X, Y, W, H; }; mutable TArray<FHit> Hits; mutable float Un = 1; bool bPad = false; USARace* M = nullptr; double T0 = 0; const FHit* At(const FGeometry& G, const FPointerEvent& E) const;
	TArray<FString> Buttons() const; void Accept(); void Back(); void PaintPick(FPen& P, float W, float H) const; void PaintPause(FPen& P, float W, float H) const; void PaintResult(FPen& P, float W, float H) const; void PaintRank(FPen& P, float X, float Wi) const; void PaintDrift(FPen& P, float X, float Wi) const; void Bar(FPen& P, float X, float Y, float W) const; void Foot(FPen& P, float X, float H) const; void Profile(FPen& P, int32 R, float X, float Y, float W, float H) const;
};
