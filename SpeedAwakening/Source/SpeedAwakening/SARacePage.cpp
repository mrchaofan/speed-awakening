#include "SARacePage.h"
#include "SACar.h"
#include "SAGameMode.h"
#include "SAGarage.h"
#include "SASettings.h"
#include "Brushes/SlateRoundedBoxBrush.h"
#include "Engine/Font.h"
#include "Fonts/FontMeasure.h"
#include "Framework/Application/SlateApplication.h"
#include "Rendering/DrawElements.h"
#include "Styling/CoreStyle.h"

namespace
{
	const FLinearColor Cy(.2f, .9f, 1), Wh(1, 1, 1), Mg(1, .25f, .6f), Am(1, .72f, .1f), Ink(.004f, .006f, .012f), Gr(.75f, .78f, .8f), Dim(1, 1, 1, .4f), Good(.3f, 1, .55f);
	const FLinearColor Mc[4] = { FLinearColor(1, 1, 1, .16f), FLinearColor(.80f, .38f, .15f), FLinearColor(.70f, .77f, .84f), FLinearColor(1, .66f, .10f) }; const TCHAR* Mn[4] = { TEXT("无奖牌"), TEXT("铜牌"), TEXT("银牌"), TEXT("金牌") };
}
FString SARaceShort(const FString& Id) { const int32 J = FSACarSpec::Find(Id); if (J < 0) return Id; const FString& N = FSACarSpec::All()[J].Name; int32 I = N.Len(); for (const TCHAR* K : { TEXT("（"), TEXT("，") }) if (const int32 Q = N.Find(K); Q > 0) I = FMath::Min(I, Q); return N.Left(I); }

struct SSARacePage::FPen
{
	FSlateWindowElementList& O; const FGeometry& G; int32 L; float U; UFont* F;
	FPaintGeometry At(float X, float Y, float W, float H) const { return G.ToPaintGeometry(FVector2f(W * U, H * U), FSlateLayoutTransform(FVector2f(X * U, Y * U))); }
	void Box(float X, float Y, float W, float H, const FLinearColor& C) { FSlateDrawElement::MakeBox(O, ++L, At(X, Y, W, H), FCoreStyle::Get().GetBrush("GenericWhiteBox"), ESlateDrawEffect::None, C); }
	void Pill(float X, float Y, float W, float H, const FLinearColor& C) { const FSlateRoundedBoxBrush B(FLinearColor::White, float(FMath::Min(W, H) * .5f * U)); FSlateDrawElement::MakeBox(O, ++L, At(X, Y, W, H), &B, ESlateDrawEffect::None, C); }
	void Line(const TArray<FVector2f>& P, const FLinearColor& C, float Th) { TArray<FVector2f> Q; for (const FVector2f& X : P) Q.Add(X * U); FSlateDrawElement::MakeLines(O, ++L, G.ToPaintGeometry(), Q, ESlateDrawEffect::None, C, true, Th * U); }
	FSlateFontInfo Font(float S) const { return FSlateFontInfo(F, FMath::Max(S * U, 6.f), TEXT("Bold")); } FVector2f Size(const FString& T, float S) const { return FVector2f(FSlateApplication::Get().GetRenderer()->GetFontMeasureService()->Measure(T, Font(S))) / U; }
	/** Y 为文字中线；A 为对齐：0 左 .5 中 1 右 */
	float Text(const FString& T, float X, float Y, float S, const FLinearColor& C, float A = 0) { const FVector2f Z = Size(T, S); FSlateDrawElement::MakeText(O, ++L, At(X - Z.X * A, Y - Z.Y * .5f, Z.X + 4, Z.Y), T, Font(S), ESlateDrawEffect::None, C); return Z.X; }
	float Wrap(const FString& T, float X, float Y, float W, float S, float Lh, const FLinearColor& C)
	{
		FString Ln; auto Out = [&] { Text(Ln, X, Y, S, C); Y += Lh; Ln.Reset(); }; for (const TCHAR K : T) { if (!Ln.IsEmpty() && Size(Ln + K, S).X > W && !FString(TEXT("，。、；：")).Contains(FString::Chr(K))) Out(); Ln.AppendChar(K); } if (!Ln.IsEmpty()) Out(); return Y;
	}
	/** 奖牌：圆章加内环；没拿到只画空圈 */
	void Medal(float X, float Y, float R, int32 K) { Pill(X - R, Y - R, R * 2, R * 2, Mc[K]); Pill(X - R * .80f, Y - R * .80f, R * 1.6f, R * 1.6f, FLinearColor(Ink.R, Ink.G, Ink.B, K ? .35f : .9f)); if (K) Pill(X - R * .62f, Y - R * .62f, R * 1.24f, R * 1.24f, Mc[K]); }
};

void SSARacePage::Construct(const FArguments&, USARace* In, EPage P) { M = In; Page = P; T0 = FPlatformTime::Seconds(); const auto& A = FSARouteInfo::All(); for (int32 I = 0; I < A.Num(); ++I) if (A[I].Id == M->Selected()) Row = I; Md = M->bCup ? 3 : M->Mode; }
void SSARacePage::SetMd(int32 I) { Md = (I + 4) % 4; M->Mode = Md == 3 ? 0 : Md; Btn = 0; }
TArray<FString> SSARacePage::Buttons() const { const bool bEnd = M->CupI >= FSARouteInfo::All().Num() - 1; if (Page == Pick && Md == 3) return { TEXT("开始锦标赛"), TEXT("返回") }; if (Page == Result && M->bCup) return { bEnd ? TEXT("再来一届") : TEXT("下一站"), bEnd ? TEXT("回漫游") : TEXT("退出锦标赛") }; return Page == Pick ? TArray<FString>{ TEXT("开始"), TEXT("前往起点"), TEXT("返回") } : Page == Pause ? TArray<FString>{ TEXT("继续"), TEXT("重来"), TEXT("放弃") } : TArray<FString>{ TEXT("重来"), TEXT("换路线"), TEXT("回漫游") }; }
void SSARacePage::Accept()
{
	USARace* X = M; const int32 B = Btn, R = FSARouteInfo::All()[Row].Id;
	if (Page == Pick && Md == 3) { X->ClosePage(); if (B == 0) X->BeginAs(3, R); } else if (Page == Result && X->bCup) { X->ClosePage(); if (B == 0) X->CupNext(); else X->Leave(); }
	else if (Page == Pick) { X->ClosePage(); if (B == 0) X->BeginAs(Md, R); else if (B == 1) X->GoTo(R); } else if (Page == Pause) { X->ClosePage(); if (B == 1) X->Restart(); else if (B == 2) X->Abort(); }
	else { X->ClosePage(); if (B == 0) X->Restart(); else { X->Leave(); if (B == 1) X->OpenPage(); } }
}
void SSARacePage::Back() { USARace* X = M; const bool bRes = Page == Result; X->ClosePage(); if (bRes) X->Leave(); }
void SSARacePage::Key(const FKey& K, bool bRep)
{
	if (FPlatformTime::Seconds() - T0 < .25) return; bPad = K.IsGamepadKey(); auto Is = [&](std::initializer_list<FKey> L) { for (const FKey& X : L) if (X == K) return true; return false; }; const int32 N = FSARouteInfo::All().Num(), Nb = Buttons().Num();   // 刚弹出时先不收键，免得冲线时按着的键误选
	if (const bool U = Is({ EKeys::Up, EKeys::W, EKeys::Gamepad_DPad_Up, EKeys::Gamepad_LeftStick_Up }); U || Is({ EKeys::Down, EKeys::S, EKeys::Gamepad_DPad_Down, EKeys::Gamepad_LeftStick_Down })) { if (Page == Pick) { Row = (Row + (U ? N - 1 : 1)) % N; M->Select(FSARouteInfo::All()[Row].Id); } }
	else if (const bool L = Is({ EKeys::Left, EKeys::A, EKeys::Gamepad_DPad_Left, EKeys::Gamepad_LeftStick_Left }); L || Is({ EKeys::Right, EKeys::D, EKeys::Gamepad_DPad_Right, EKeys::Gamepad_LeftStick_Right })) Btn = (Btn + (L ? Nb - 1 : 1)) % Nb;
	else if (bRep) return; else if (const bool N1 = Is({ EKeys::Tab, EKeys::E, EKeys::Gamepad_RightShoulder }); Page == Pick && (N1 || Is({ EKeys::Q, EKeys::Gamepad_LeftShoulder }))) SetMd(Md + (N1 ? 1 : -1)); else if (Is({ EKeys::Enter, EKeys::SpaceBar, EKeys::Gamepad_FaceButton_Bottom })) Accept(); else if (Is({ EKeys::Escape, EKeys::BackSpace, EKeys::Gamepad_FaceButton_Right, EKeys::Gamepad_Special_Right })) Back(); else if (Page != Pick && Is({ EKeys::R, EKeys::Gamepad_FaceButton_Top })) { Btn = Page == Pause ? 1 : 0; Accept(); }
}
const SSARacePage::FHit* SSARacePage::At(const FGeometry& G, const FPointerEvent& E) const { const FVector2f P = FVector2f(G.AbsoluteToLocal(E.GetScreenSpacePosition())) / Un; for (const FHit& H : Hits) if (P.X >= H.X && P.X < H.X + H.W && P.Y >= H.Y && P.Y < H.Y + H.H) return &H; return nullptr; }
FReply SSARacePage::OnMouseMove(const FGeometry& G, const FPointerEvent& E) { if (E.GetCursorDelta().IsNearlyZero()) return FReply::Handled(); bPad = false; if (const FHit* H = At(G, E); H && H->Kind == 1) Btn = H->I; return FReply::Handled(); }
FReply SSARacePage::OnMouseButtonDown(const FGeometry& G, const FPointerEvent& E) { if (E.GetEffectingButton() != EKeys::LeftMouseButton || FPlatformTime::Seconds() - T0 < .25) return FReply::Handled(); if (const FHit* H = At(G, E)) { if (H->Kind == 0) { Row = H->I; M->Select(FSARouteInfo::All()[Row].Id); } else if (H->Kind == 2) SetMd(H->I); else { Btn = H->I; Accept(); } } return FReply::Handled(); }

// ---------------------------------------------------------------- 绘制

int32 SSARacePage::OnPaint(const FPaintArgs&, const FGeometry& G, const FSlateRect&, FSlateWindowElementList& O, int32 L, const FWidgetStyle&, bool) const
{
	Hits.Reset(); const FVector2f Z = FVector2f(G.GetLocalSize()); if (!M || !M->Font || Z.Y < 50) return L; const float Asp = Z.X / Z.Y; Un = Asp < 1.3f ? Z.X / 1404.f : Z.Y / 1080.f; FPen P{ O, G, L, Un, M->Font }; const float W = Z.X / Un, H = Z.Y / Un; P.Box(0, 0, W, H, Ink.CopyWithNewOpacity(Page == Result ? .66f : .76f)); if (Page == Pick) PaintPick(P, W, H); else if (Page == Pause) PaintPause(P, W, H); else PaintResult(P, W, H); return P.L;
}
void SSARacePage::Bar(FPen& P, float X, float Y, float W) const { const TArray<FString> B = Buttons(); const float Gp = 20, Bw = FMath::Min((W - Gp * (B.Num() - 1)) / B.Num(), 280.f); for (int32 I = 0; I < B.Num(); ++I) { const float Bx = X + I * (Bw + Gp); const bool b = I == Btn; P.Box(Bx, Y, Bw, 62, b ? Mg.CopyWithNewOpacity(.85f) : FLinearColor(1, 1, 1, .1f)); P.Text(B[I], Bx + Bw / 2, Y + 31, 21, b ? Wh : Gr, .5f); Hits.Add({ 1, I, Bx, Y, Bw, 62 }); } }
void SSARacePage::Foot(FPen& P, float X, float H) const
{
	TArray<const TCHAR*> K; if (Page == Pick) K = { bPad ? TEXT("LB RB") : TEXT("Q E"), TEXT("比法"), TEXT("↑↓"), TEXT("选路线") }; K.Append({ TEXT("←→"), TEXT("选操作"), bPad ? TEXT("A") : TEXT("回车"), TEXT("确认") }); if (Page != Pick) K.Append({ bPad ? TEXT("Y") : TEXT("R"), TEXT("重来") }); K.Append({ bPad ? TEXT("B") : TEXT("Esc"), Page == Result ? TEXT("回漫游") : Page == Pause ? TEXT("继续") : TEXT("返回") });
	const float Y = H - 56; for (int32 I = 0; I + 1 < K.Num(); I += 2) { const float Kw = P.Size(K[I], 15).X + 20; P.Box(X, Y - 16, Kw, 32, FLinearColor(1, 1, 1, .14f)); P.Text(K[I], X + 10, Y, 15, Wh); X += Kw + 10; X += P.Text(K[I + 1], X, Y, 15, Gr) + 34; }
}
/** 落差剖面：按路线里程取高程，五条路线用同一把尺，高低可以直接比 */
void SSARacePage::Profile(FPen& P, int32 Id, float X, float Y, float W, float H) const
{
	const FSARoute* R = M->Data(Id); if (!R) return; const float Lo = 15, Hi = 150; TArray<FVector2f> L; const int32 N = 160; float Mn0 = 1e9f, Mx = -1e9f; for (const FVector& Q : R->Pos) { Mn0 = FMath::Min(Mn0, float(Q.Z / 100)); Mx = FMath::Max(Mx, float(Q.Z / 100)); }
	P.Box(X, Y, W, H, FLinearColor(1, 1, 1, .05f)); for (float Z : { 50.f, 100.f }) { const float Yy = Y + H * (1 - (Z - Lo) / (Hi - Lo)); P.Box(X, Yy, W, 1, FLinearColor(1, 1, 1, .16f)); P.Text(FString::Printf(TEXT("%.0f m"), Z), X + W - 6, Yy - 11, 12, Dim, 1); }
	for (int32 I = 0; I <= N; ++I) { const int32 J = FMath::Min(I * R->Num() / N, R->Num() - 1); const float Zp = H * FMath::Clamp((float(R->Pos[J].Z / 100) - Lo) / (Hi - Lo), 0.f, 1.f), Xp = X + W * I / N; L.Add(FVector2f(Xp, Y + H - Zp)); if (I < N) P.Box(Xp, Y + H - Zp, W / N + .6f, Zp, Cy.CopyWithNewOpacity(.16f)); }
	P.Line(L, Cy, 2.5f); P.Text(FString::Printf(TEXT("海拔 %.0f – %.0f m"), Mn0, Mx), X + 12, Y + 18, 14, Gr); P.Text(TEXT("起点"), X + 12, Y + H + 16, 13, Dim); P.Text(FString::Printf(TEXT("%.2f km"), R->Length / 1e5f), X + W, Y + H + 16, 13, Dim, 1);
}
void SSARacePage::PaintPick(FPen& P, float W, float H) const
{
	const float Bw = FMath::Min(W - 160, 1560.f), X0 = (W - Bw) / 2, Lw = FMath::Min(Bw * .36f, 520.f), X1 = X0 + Lw + 44, Rw = Bw - Lw - 44; const auto& A = FSARouteInfo::All(); const FString Car = M->CarId(); const int32 C = M->ClassOf(Car); P.Text(TEXT("赛事"), X0, 84, 34, Wh); P.Text(FString::Printf(TEXT("%s   %s"), *SARaceShort(Car), USARace::ClassName(C)), X0 + 110, 90, 17, Cy); { const float Tw = FMath::Min((Bw - 620) / 4, 170.f); for (int32 I = 0; I < 4; ++I) { const float Tx = X0 + Bw - Tw * (4 - I) + 8; const bool b = I == Md; P.Box(Tx, 62, Tw - 8, 50, b ? Cy.CopyWithNewOpacity(.22f) : FLinearColor(1, 1, 1, .07f)); if (b) P.Box(Tx, 108, Tw - 8, 4, Cy); P.Text(USARace::ModeName(I), Tx + (Tw - 8) / 2, 86, 18, b ? Wh : Gr, .5f); Hits.Add({ 2, I, Tx, 62, Tw - 8, 50 }); } } const FSASave& Sv = FSASave::Get();
	for (int32 I = 0; I < A.Num(); ++I)
	{
		const float Y = 150 + I * 118; const bool b = I == Row; const FSARoute* R = M->Data(A[I].Id); const FSABest* B = FSASave::Get().Best(A[I].Id, Car); P.Box(X0, Y, Lw, 106, b ? Mg.CopyWithNewOpacity(.34f) : Ink.CopyWithNewOpacity(.62f)); if (b) P.Box(X0, Y, 5, 106, Mg); P.Text(A[I].Name, X0 + 24, Y + 34, 23, b ? Wh : Gr);
		FString Tx = B ? TEXT("最佳 ") + USARace::Clk(B->T) : FString(TEXT("还没跑过")); int32 Me = B ? B->Medal : 0; bool bHas = B != nullptr; const FString Id = FString::FromInt(A[I].Id); if (Md == 1) { const int32 V = int32(Sv.Mark(TEXT("foe:") + Id)); bHas = V > 0; Tx = bHas ? FString::Printf(TEXT("最好第 %d 名"), 5 - V) : FString(TEXT("还没比过")); Me = FMath::Max(V - 1, 0); } else if (Md == 2) { const float V = Sv.Mark(TEXT("drift:") + Id); bHas = V > 0; Tx = bHas ? FString::Printf(TEXT("最高 %.0f 分"), V) : FString(TEXT("还没漂过")); Me = 0; for (int32 K = 2; K >= 0; --K) if (V >= M->DriftGoal(A[I].Id, K)) Me = 3 - K; } else if (Md == 3) { bHas = false; Me = 0; Tx = FString::Printf(TEXT("第 %d 站"), I + 1); }
		P.Text(FString::Printf(TEXT("%.2f km   "), R ? R->Length / 1e5f : 0.f) + Tx, X0 + 24, Y + 72, 16, bHas ? Cy : Dim); if (Md < 3) P.Medal(X0 + Lw - 48, Y + 53, 24, Me); Hits.Add({ 0, I, X0, Y, Lw, 106 });
	}
	const FSARouteInfo& S = A[Row]; const FSARoute* R = M->Data(S.Id); if (!R) return; float Up = 0; for (int32 I = 0; I < R->Num(); ++I) Up += FMath::Max(float(R->Pos[(I + 1) % R->Num()].Z - R->Pos[I].Z), 0.f) / 100; const FSABest* B = FSASave::Get().Best(S.Id, Car); P.Box(X1, 150, Rw, 696, Ink.CopyWithNewOpacity(.62f)); const float X = X1 + 32, Wi = Rw - 64;
	P.Text(S.Name, X, 194, 30, Wh); P.Text(FString::Printf(TEXT("一圈 %.2f km   累计爬升 %.0f m"), R->Length / 1e5f, Up), X + Wi, 196, 17, Cy, 1); Profile(P, S.Id, X, 230, Wi, 176); float Y = P.Wrap(S.Feature, X, 466, Wi, 17, 33, Gr) + 10;
	if (const TArray<FString>* Q = M->Recommend(S.Id)) { FString T; for (const FString& K : *Q) T += (T.IsEmpty() ? TEXT("") : TEXT("、")) + SARaceShort(K); P.Text(TEXT("推荐车型"), X, Y, 16, Cy); P.Wrap(T, X + 110, Y, Wi - 110, 16, 28, Wh); } Y = 646; P.Box(X, Y - 22, Wi, 1, FLinearColor(1, 1, 1, .2f));
	if (Md == 1 || Md == 3)
	{
		P.Text(TEXT("对手"), X, Y + 10, 16, Cy); const TArray<FString> F = M->Field(S.Id, Md == 3); FString T; for (int32 I = 0; I < F.Num(); ++I) T += (I ? TEXT("     ") : TEXT("")) + FString(USARace::FoeName(I)) + TEXT(" ") + SACarTag(F[I]); P.Text(T, X + 110, Y + 10, 16, Wh); static const TCHAR* Lv[] = { TEXT("新手"), TEXT("普通"), TEXT("高手") }; Y += 58;
		if (Md == 1) P.Text(FString::Printf(TEXT("水平 %s，在设置的“驾驶”页里改。你从最后一格出发，前三名有奖牌。"), Lv[FMath::Clamp(FSASettings::Get().Foe, 0, 2)]), X, Y, 16, Gr); else { const int32 V = int32(Sv.Mark(TEXT("cup"))); P.Text(FString::Printf(TEXT("五条路线依次比，每站 10 / 6 / 4 / 3 分，总分定名次。水平 %s。%s"), Lv[FMath::Clamp(FSASettings::Get().Foe, 0, 2)], V > 0 ? *FString::Printf(TEXT("最好总第 %d 名"), 5 - V) : TEXT("")), X, Y, 16, Gr); }
		Bar(P, X, 762, Wi); Foot(P, X0, H); return;
	}
	if (Md == 2)
	{
		P.Text(TEXT("目标分"), X, Y + 10, 16, Cy); for (int32 K = 0; K < 3; ++K) { const float Mx = X + 150 + K * (Wi - 150) / 3; P.Medal(Mx + 16, Y + 10, 15, 3 - K); P.Text(FString::Printf(TEXT("%.0f"), M->DriftGoal(S.Id, K)), Mx + 42, Y + 10, 20, Wh); } P.Text(TEXT("跑一圈，按漂移角度、车速和连续时间计分。撞到东西，正在漂的这一段作废。"), X, Y + 58, 16, Gr); Bar(P, X, 762, Wi); Foot(P, X0, H); return;
	}
	if (const float* T = M->Target(S.Id, C)) { P.Text(FString::Printf(TEXT("%s目标"), USARace::ClassName(C)), X, Y + 10, 16, Cy); for (int32 K = 0; K < 3; ++K) { const float Mx = X + 150 + K * (Wi - 150) / 3; P.Medal(Mx + 16, Y + 10, 15, 3 - K); P.Text(USARace::Clk(T[K]), Mx + 42, Y + 10, 20, Wh); } }
	Y += 58; P.Text(TEXT("个人最佳"), X, Y, 16, Cy); if (B) { P.Text(USARace::Clk(B->T), X + 150, Y, 22, Wh); P.Text(FString::Printf(TEXT("分段  %s   %s   %s"), *USARace::Clk(B->Sec[0]), *USARace::Clk(B->Sec[1] - B->Sec[0]), *USARace::Clk(B->Sec[2] - B->Sec[1])), X + 310, Y, 16, Gr); } else P.Text(TEXT("这辆车还没有成绩"), X + 150, Y, 16, Dim);
	Bar(P, X, 762, Wi); Foot(P, X0, H);
}
void SSARacePage::PaintPause(FPen& P, float W, float H) const
{
	const float Bw = 920, X0 = (W - Bw) / 2; P.Text(FSARouteInfo::Of(M->Current()).Name, X0, 330, 40, Wh); P.Text(M->Status(), X0, 392, 18, Cy); P.Text(TEXT("重来会回到起跑线重新倒数；放弃后车留在原地，本局不计成绩。"), X0, 442, 17, Gr); Bar(P, X0, 500, Bw); Foot(P, X0, H);
}
void SSARacePage::PaintResult(FPen& P, float W, float H) const
{
	const auto& R = M->Result(); const float Bw = FMath::Min(W - 160, 1180.f), X0 = (W - Bw) / 2; const int32 C = M->ClassOf(R.Car); const float* T = M->Target(R.Route, C); P.Box(X0, 96, Bw, 830, Ink.CopyWithNewOpacity(.62f)); const float X = X0 + 48, Wi = Bw - 96;
	P.Text(FSARouteInfo::Of(R.Route).Name, X, 144, 30, Wh); P.Text(FString::Printf(TEXT("%s   %s"), *SARaceShort(R.Car), USARace::ClassName(C)), X, 190, 17, Cy); P.Text(R.Mode == 2 && R.bValid ? FString::Printf(TEXT("%.0f 分"), R.Drift) : R.Mode == 1 && R.bValid ? FString::Printf(TEXT("第 %d 名"), R.Place) : USARace::Clk(R.T), X, 276, 74, R.bValid ? Wh : Dim);
	const FString Hd = !R.bValid ? FString::Printf(TEXT("漏了 %d 个检查点，本局不计成绩"), R.Missed) : R.Mode == 1 ? (M->bCup ? FString::Printf(TEXT("锦标赛 第 %d / %d 站"), M->CupI + 1, FSARouteInfo::All().Num()) : FString(R.bNew ? TEXT("这条路线的最好名次") : TEXT("对手赛"))) + TEXT("   用时 ") + USARace::Clk(R.T) : R.Mode == 2 ? (R.DriftOld <= 0 ? FString(TEXT("第一次漂移赛，已记为最高分")) : (R.bNew ? FString::Printf(TEXT("新纪录  原来 %.0f 分"), R.DriftOld) : FString::Printf(TEXT("最高 %.0f 分"), R.DriftOld))) + TEXT("   用时 ") + USARace::Clk(R.T) : R.Old.T <= 0 ? TEXT("第一次完赛，已记为个人最佳") : R.bNew ? TEXT("新纪录  比原来快 ") + USARace::Clk(R.Old.T - R.T, true).Mid(1) + TEXT(" 秒") : TEXT("比个人最佳慢 ") + USARace::Clk(R.T - R.Old.T, true).Mid(1) + TEXT(" 秒"); P.Text(Hd, X, 356, 20, !R.bValid ? Am : R.bNew ? Good : Gr); if (R.Resets) P.Text(FString::Printf(TEXT("重置 %d 次，计时没有停"), R.Resets), X + Wi, 356, 16, Gr, 1);
	P.Medal(X + Wi - 86, 230, 78, R.Medal); P.Text(Mn[R.Medal], X + Wi - 86, 232, R.Medal ? 22 : 17, R.Medal ? Ink : Gr, .5f);
	if (R.Mode == 1) { PaintRank(P, X, Wi); Bar(P, X, 830, Wi); Foot(P, X0, H); return; } if (R.Mode == 2) { PaintDrift(P, X, Wi); Bar(P, X, 830, Wi); Foot(P, X0, H); return; }
	// 分段表：每段用时、与个人最佳、与银牌的差。快慢除颜色外还有箭头
	float Y = 412; const float C1 = X + Wi * .34f, C2 = X + Wi * .64f, C3 = X + Wi; P.Text(TEXT("分段"), X, Y, 15, Cy); P.Text(TEXT("用时"), C1, Y, 15, Cy, .5f); P.Text(TEXT("与原最佳"), C2, Y, 15, Cy, .5f); P.Text(TEXT("与银牌"), C3, Y, 15, Cy, 1); Y += 40; auto Df = [&](double D, float Px, float A) { P.Text(FString::Printf(TEXT("%s %s"), D < 0 ? TEXT("▼ 快") : TEXT("▲ 慢"), *USARace::Clk(D, true).Mid(1)), Px, Y, 19, D < 0 ? FLinearColor(.35f, .75f, 1) : FLinearColor(1, .6f, .05f), A); };
	for (int32 K = 0; K < 4; ++K)
	{
		const bool bAll = K == 3; if (K % 2 == 0) P.Box(X - 14, Y - 22, Wi + 28, 44, FLinearColor(1, 1, 1, .05f)); auto Seg = [&](const float* S) { return bAll ? S[2] : K ? S[K] - S[K - 1] : S[0]; }; P.Text(bAll ? FString(TEXT("总计")) : FString::Printf(TEXT("第 %d 段"), K + 1), X, Y, 19, bAll ? Wh : Gr); P.Text(USARace::Clk(Seg(R.Sec)), C1, Y, 20, Wh, .5f);
		if (R.Old.T > 0) Df(Seg(R.Sec) - Seg(R.Old.Sec), C2, .5f); else P.Text(TEXT("—"), C2, Y, 19, Dim, .5f); if (T) { const float Si[3] = { T[1] * T[3], T[1] * T[4], T[1] }; Df(Seg(R.Sec) - Seg(Si), C3, 1); } Y += 46;
	}
	if (T) { Y += 14; P.Text(TEXT("目标"), X, Y, 16, Cy); for (int32 K = 0; K < 3; ++K) { const float Mx = X + 110 + K * (Wi - 110) / 3; const bool b = R.bValid && R.T <= T[K]; P.Medal(Mx + 16, Y, 15, 3 - K); P.Text(USARace::Clk(T[K]), Mx + 42, Y, 19, b ? Wh : Gr); P.Text(b ? TEXT("达成") : TEXT("差 ") + USARace::Clk(R.T - T[K], true).Mid(1), Mx + 172, Y, 15, b ? Good : Dim); } }
	const int32 Nx = R.Medal < 3 && T && R.bValid ? 2 - R.Medal : -1; if (Nx >= 0) P.Text(FString::Printf(TEXT("再快 %s 秒就是%s"), *USARace::Clk(R.T - T[Nx], true).Mid(1), Mn[R.Medal + 1]), X, Y + 52, 17, Am); Bar(P, X, 830, Wi); Foot(P, X0, H);
}

/** 名次表：没跑完的写还差多少米 */
void SSARacePage::PaintRank(FPen& P, float X, float Wi) const
{
	const auto& R = M->Result(); float Y = 420; const float C1 = X + 90, C2 = X + Wi * .34f, C3 = X + Wi * .80f, C4 = X + Wi; P.Text(TEXT("名次"), X, Y, 15, Cy); P.Text(TEXT("车手"), C1, Y, 15, Cy); P.Text(TEXT("车"), C2, Y, 15, Cy); P.Text(TEXT("用时"), C3, Y, 15, Cy, 1); P.Text(M->bCup ? TEXT("积分") : TEXT("与你"), C4, Y, 15, Cy, 1); Y += 46;
	for (int32 I = 0; I < R.Rank.Num(); ++I)
	{
		const auto& Q = R.Rank[I]; const bool b = Q.Who == 0; P.Box(X - 14, Y - 26, Wi + 28, 52, b ? Mg.CopyWithNewOpacity(.34f) : FLinearColor(1, 1, 1, I % 2 ? .02f : .05f)); P.Text(FString::FromInt(I + 1), X + 8, Y, 24, I < 3 ? Mc[3 - I] : Gr); P.Text(Q.Name, C1, Y, 20, b ? Wh : Gr); P.Text(SACarTag(Q.Car), C2, Y, 18, b ? Wh : Gr); P.Text(b && !R.bValid ? FString(TEXT("不计成绩")) : Q.T > 0 ? USARace::Clk(Q.T) : FString::Printf(TEXT("还差 %d m"), Q.Left), C3, Y, 19, b ? Wh : Gr, 1);
		if (M->bCup) P.Text(FString::Printf(TEXT("+%d   共 %d"), Q.Pts, M->CupPt[FMath::Min(Q.Who, 3)]), C4, Y, 19, b ? Wh : Gr, 1); else if (!b && Q.T > 0) P.Text(USARace::Clk(Q.T - R.T, true), C4, Y, 18, Q.T < R.T ? FLinearColor(1, .6f, .05f) : FLinearColor(.35f, .75f, 1), 1); Y += 58;
	}
	if (M->bCup && M->CupI >= FSARouteInfo::All().Num() - 1) { int32 K = 1; for (int32 I = 1; I < 4; ++I) K += M->CupPt[I] > M->CupPt[0]; P.Text(FString::Printf(TEXT("锦标赛结束，总分第 %d 名"), K), X, Y + 24, 26, K == 1 ? Am : Wh); }
	else if (M->bCup) P.Text(TEXT("下一站  ") + FString(FSARouteInfo::All()[M->CupI + 1].Name), X, Y + 20, 18, Cy);
}
void SSARacePage::PaintDrift(FPen& P, float X, float Wi) const
{
	const auto& R = M->Result(); float Y = 440; P.Text(TEXT("目标"), X, Y, 16, Cy); Y += 54; for (int32 K = 0; K < 3; ++K) { const float G = M->DriftGoal(R.Route, K); const bool b = R.bValid && R.Drift >= G; P.Medal(X + 24, Y, 20, 3 - K); P.Text(FString::Printf(TEXT("%.0f 分"), G), X + 66, Y, 24, b ? Wh : Gr); P.Text(b ? FString(TEXT("达成")) : FString::Printf(TEXT("差 %.0f 分"), G - R.Drift), X + Wi * .4f, Y, 18, b ? Good : Dim); Y += 62; }
	P.Text(TEXT("角度越大、车速越高、连得越久，分越多。撞到东西，正在漂的这一段作废。"), X, Y + 20, 16, Gr);
}
