#include "SAMap.h"
#include "SASave.h"
#include "SAStreet.h"
#include "SACar.h"
#include "SAGarage.h"
#include "SAMenu.h"
#include "SAGameMode.h"
#include "SASettings.h"
#include "Brushes/SlateRoundedBoxBrush.h"
#include "Engine/Canvas.h"
#include "Engine/Console.h"
#include "Engine/Font.h"
#include "EngineUtils.h"
#include "UnrealClient.h"
#include "SACity.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/GameViewportClient.h"
#include "Engine/OverlapResult.h"
#include "Fonts/FontMeasure.h"
#include "Framework/Application/IInputProcessor.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/HUD.h"
#include "GameFramework/PlayerController.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Rendering/DrawElements.h"
#include "Styling/CoreStyle.h"
#include "Widgets/SLeafWidget.h"

// 停车点：H 的 SASpots.h 并进来后自动改用正式接口，下面的桩随之不编译
#ifndef SA_SPOTS_STUB
#define SA_SPOTS_STUB !__has_include("SASpots.h")
#endif
#if SA_SPOTS_STUB
struct FSpot { FString Car, Name; FVector P = FVector::ZeroVector; float Yaw = 0; bool bPresent = true; };
struct FSASpotsStub
{
	TArray<FSpot> L; FSASpotsStub() { TArray<FString> T; FFileHelper::LoadFileToStringArray(T, *(FPaths::ProjectContentDir() / TEXT("Data/spots.txt"))); for (const FString& X : T) { TArray<FString> W; X.ParseIntoArrayWS(W); if (W.Num() < 5 || W[0].StartsWith(TEXT("#"))) continue; FSpot& S = L.AddDefaulted_GetRef(); S.Car = W[0]; S.P = FVector(FCString::Atof(*W[1]), -FCString::Atof(*W[2]), FCString::Atof(*W[3])) * 100; S.Yaw = -FCString::Atof(*W[4]); S.Name = W.Num() > 5 ? W[5] : FString(); S.bPresent = L.Num() % 7 != 3; } }
	const TArray<FSpot>& List() const { return L; } void Leftover(TArray<FVector>& P, TArray<FString>& C) const { if (L.Num() > 3) { P.Add(L[3].P + FVector(9000, 4000, 0)); C.Add(TEXT("ae86")); } }
};
static const FSASpotsStub* SASpotsOf(const UWorld*) { static FSASpotsStub S; return &S; }
#else
#include "SASpots.h"
static USASpots* SASpotsOf(const UWorld* W) { return W->GetSubsystem<USASpots>(); }
#endif

#include "SAMapRace.h"

namespace SAMapUi
{
	const FLinearColor Cyan(.2f, .9f, 1), White(1, 1, 1), Pink(1, .25f, .6f), Amber(1, .72f, .1f), Back(.004f, .006f, .012f), Grey(.75f, .78f, .8f);   // 与 HUD、菜单同一套颜色
	const FLinearColor Land(.011f, .015f, .022f), River(.010f, .050f, .078f), Block(.028f, .036f, .050f), Mark1(.13f, .19f, .24f), Level(.022f, .030f, .042f), Level5(.034f, .046f, .062f), Shore(.035f, .16f, .22f), RoadC(.30f, .34f, .39f), LoopC(.60f, .45f, .22f), Case(.006f, .009f, .015f), RailC(.12f, .62f, .36f);
	FString Short(const FString& Id)
	{
		static const TMap<FString, FString> M = { { TEXT("e46gtr"), TEXT("M3 GTR") }, { TEXT("ae86"), TEXT("AE86") }, { TEXT("e30m3"), TEXT("E30 M3") }, { TEXT("santana"), TEXT("桑塔纳") }, { TEXT("golf2"), TEXT("高尔夫 GTI") }, { TEXT("r34"), TEXT("GT-R R34") }, { TEXT("supra"), TEXT("Supra") }, { TEXT("fd3s"), TEXT("RX-7") }, { TEXT("nsx"), TEXT("NSX") }, { TEXT("evo9"), TEXT("Evo IX") }, { TEXT("p993"), TEXT("911 (993)") }, { TEXT("r35"), TEXT("GT-R R35") }, { TEXT("f40"), TEXT("F40") }, { TEXT("v60"), TEXT("V60") }, { TEXT("p406"), TEXT("标致 406") } };
		const FString* S = M.Find(Id); return S ? *S : Id;
	}
	FString Dist(float Cm) { const float D = Cm / 100; return D < 995 ? FString::Printf(TEXT("%d 米"), D < 100 ? FMath::RoundToInt(D / 5) * 5 : FMath::RoundToInt(D / 10) * 10) : FString::Printf(TEXT("%.1f 公里"), D / 1000); }
	/** 片头播放中（F 的 ASAGameMode::bAttract）。该成员还没合并时恒为否 */
	template <class T> bool Attract(const T* G) { if constexpr (requires { G->bAttract; }) return G->bAttract; else return false; }

	struct FView { FVector2f C, S; float K = 1, Co = 1, Si = 0; FBox2f B; FVector2f To(const FVector2f& P) const { const FVector2f D = (P - C) * K; return S + FVector2f(D.X * Co - D.Y * Si, D.X * Si + D.Y * Co); } FVector2f From(const FVector2f& P) const { const FVector2f D = (P - S) / K; return C + FVector2f(D.X * Co + D.Y * Si, D.Y * Co - D.X * Si); } FVector2f To(const FVector& P) const { return To(FVector2f(P.X, P.Y) * .01f); } };

	/** 画笔：坐标以 1080 高为基准，乘 U 得到控件坐标。三角形攒成一批再送出 */
	struct FInk
	{
		FSlateWindowElementList& O; const FGeometry& G; int32 L; float U; UFont* F; TArray<FSlateVertex> V; TArray<SlateIndex> I; FSlateResourceHandle R; FVector2f Uv;
		FInk(FSlateWindowElementList& O_, const FGeometry& G_, int32 L_, float U_, UFont* F_) : O(O_), G(G_), L(L_), U(U_), F(F_), Uv(.5f, .5f) { R = FSlateApplication::Get().GetRenderer()->GetResourceHandle(*FCoreStyle::Get().GetBrush("GenericWhiteBox")); if (const FSlateShaderResourceProxy* P = R.GetResourceProxy()) Uv = P->StartUV + P->SizeUV * .5f; }
		FPaintGeometry At(float X, float Y, float W, float H) const { return G.ToPaintGeometry(FVector2f(W * U, H * U), FSlateLayoutTransform(FVector2f(X * U, Y * U))); }
		int32 Vx(const FVector2f& P, const FColor& C) { V.Add(FSlateVertex::Make<ESlateVertexRounding::Disabled>(G.GetAccumulatedRenderTransform(), P * U, Uv, C)); return V.Num() - 1; }
		void Tri(int32 A, int32 B, int32 C) { I.Add(A); I.Add(B); I.Add(C); }
		void Flush() { if (I.Num()) FSlateDrawElement::MakeCustomVerts(O, ++L, R, V, I, nullptr, 0, 0); V.Reset(); I.Reset(); }
		static FColor Col(const FLinearColor& C) { return C.ToFColor(true); }
		/** 折线，边缘 1 像素羽化，转角共用斜接点 */
		void Line(const TArray<FVector2f>& P, float W, const FLinearColor& C)
		{
			const int32 N = P.Num(); if (N < 2) return; const FColor A = Col(C); FColor Z = A; Z.A = 0; const float H = W * .5f, E = H + 1.1f / U; int32 B0 = 0;
			for (int32 K = 0; K < N; ++K)
			{
				const FVector2f D0 = K ? (P[K] - P[K - 1]).GetSafeNormal() : (P[1] - P[0]).GetSafeNormal(), D1 = K + 1 < N ? (P[K + 1] - P[K]).GetSafeNormal() : D0; FVector2f T = (D0 + D1).GetSafeNormal(); if (T.IsZero()) T = D1; const FVector2f M(-T.Y, T.X); const float Sc = 1 / FMath::Max(FMath::Abs(M | FVector2f(-D1.Y, D1.X)), .6f);
				const int32 B = Vx(P[K] - M * E * Sc, Z); Vx(P[K] - M * H * Sc, A); Vx(P[K] + M * H * Sc, A); Vx(P[K] + M * E * Sc, Z); if (K) for (int32 J = 0; J < 3; ++J) { Tri(B0 + J, B0 + J + 1, B + J + 1); Tri(B0 + J, B + J + 1, B + J); } B0 = B;
			}
		}
		/** 凸多边形，带羽化边 */
		void Poly(std::initializer_list<FVector2f> P, const FLinearColor& C) { TArray<FVector2f, TInlineAllocator<16>> Q(P); Fan(Q, C); }
		template <class T> void Fan(const T& P, const FLinearColor& C)
		{
			const int32 N = P.Num(); const FColor A = Col(C); FColor Z = A; Z.A = 0; FVector2f M(0, 0); for (const FVector2f& X : P) M += X / float(N); const int32 B = V.Num(); for (const FVector2f& X : P) { Vx(X, A); Vx(X + (X - M).GetSafeNormal() * 1.1f / U, Z); }
			for (int32 K = 1; K + 1 < N; ++K) Tri(B, B + K * 2, B + K * 2 + 2); for (int32 K = 0; K < N; ++K) { const int32 X = B + K * 2, Y = B + (K + 1) % N * 2; Tri(X, Y, Y + 1); Tri(X, Y + 1, X + 1); }
		}
		void Disc(const FVector2f& C, float Rr, const FLinearColor& Cl) { TArray<FVector2f, TInlineAllocator<32>> P; for (int32 K = 0; K < 24; ++K) { float S0, C0; FMath::SinCos(&S0, &C0, K * UE_TWO_PI / 24); P.Add(C + FVector2f(C0, S0) * Rr); } Fan(P, Cl); }
		void Box(float X, float Y, float W, float H, const FLinearColor& C) { FSlateDrawElement::MakeBox(O, ++L, At(X, Y, W, H), FCoreStyle::Get().GetBrush("GenericWhiteBox"), ESlateDrawEffect::None, C); }
		FSlateFontInfo Font(float S, bool bLine = false) const { return FSlateFontInfo(F, FMath::Max(S * U, 6.f), TEXT("Bold"), bLine ? FFontOutlineSettings(FMath::Max(FMath::RoundToInt(2 * U), 1), FLinearColor(Back.R, Back.G, Back.B, .9f)) : FFontOutlineSettings::NoOutline); }
		FVector2f Size(const FString& T, float S) const { return FVector2f(FSlateApplication::Get().GetRenderer()->GetFontMeasureService()->Measure(T, Font(S))) / U; }
		float Text(const FString& T, float X, float Y, float S, const FLinearColor& C, float A = 0, bool bLine = false) { const FVector2f Z = Size(T, S); FSlateDrawElement::MakeText(O, ++L, At(X - Z.X * A, Y - Z.Y * .5f, Z.X + 6, Z.Y), T, Font(S, bLine), ESlateDrawEffect::None, C); return Z.X; }
	};

	/** 底图：江面、等高线、楼体、道路（按标高分层，上层盖住下层）、轻轨。W 为道路最小像素宽 */
	void Ground(FInk& P, const FSABase& M, const FView& Vw, bool bFine)
	{
		TArray<FVector2f> Q; auto Pts = [&](const FSABase::FShape& S) { Q.Reset(); for (int32 K = 0; K < S.NP; ++K) Q.Add(Vw.To(M.Pt[S.P0 + K])); }; auto In = [&](const FSABase::FShape& S) { return S.B.Intersect(Vw.B); };
		auto Fill = [&](const FSABase::FShape& S, const FLinearColor& C) { const FColor A = FInk::Col(C); const int32 B = P.V.Num(); for (const FVector2f& X : Q) P.Vx(X, A); for (int32 K = 0; K < S.NT * 3; ++K) P.I.Add(B + M.Tri[S.T0 + K]); };
		const int32 N = M.Shapes.Num(); int32 I = 0;
		for (; I < N && M.Shapes[I].K != FSABase::Junction && M.Shapes[I].K != FSABase::Road; ++I)
		{
			const FSABase::FShape& S = M.Shapes[I]; if (!In(S)) continue; Pts(S);
			if (S.K == FSABase::Water) Fill(S, River); else if (S.K == FSABase::House) Fill(S, S.Fl ? Mark1 : Block * (.8f + FMath::Min(S.Z, 120.f) / 200)); else if (S.K == FSABase::Contour) { if (S.Fl == 2) P.Line(Q, 1.4f, Shore); else if (S.Fl || bFine) P.Line(Q, S.Fl ? 1.3f : 1.f, S.Fl ? Level5 : Level); }
		}
		auto Strip = [&](const FSABase::FShape& S, float Ex, const FLinearColor& C)
		{
			const FColor A = FInk::Col(C); FColor Z = A; Z.A = 0; int32 B0 = 0; for (int32 K = 0; K + 1 < S.NP; K += 2)
			{
				const FVector2f A0 = Vw.To(M.Pt[S.P0 + K]), A1 = Vw.To(M.Pt[S.P0 + K + 1]), D = (A1 - A0).GetSafeNormal(); const float Gr = Ex + FMath::Max(0.f, (2.6f - FVector2f::Distance(A0, A1)) * .5f), Fe = Gr + 1.f / P.U;
				const int32 B = P.Vx(A0 - D * Fe, Z); P.Vx(A0 - D * Gr, A); P.Vx(A1 + D * Gr, A); P.Vx(A1 + D * Fe, Z); if (K) for (int32 J = 0; J < 3; ++J) { P.Tri(B0 + J, B0 + J + 1, B + J + 1); P.Tri(B0 + J, B + J + 1, B + J); } B0 = B;
			}
		};
		while (I < N && M.Shapes[I].K != FSABase::Rail)
		{
			int32 E = I; while (E < N && M.Shapes[E].K != FSABase::Rail && M.Shapes[E].Z < M.Shapes[I].Z + 5) ++E;
			for (int32 K = I; K < E; ++K) if (const auto& S = M.Shapes[K]; S.K == FSABase::Road && In(S)) Strip(S, 1.6f, Case);
			for (int32 K = I; K < E; ++K) if (const auto& S = M.Shapes[K]; In(S)) { const FLinearColor Lv = RoadC * (.82f + FMath::Clamp(S.Z, 0.f, 120.f) / 400); if (S.K == FSABase::Junction) { Pts(S); Fill(S, Lv); } else Strip(S, 0, S.Ref == 0 ? LoopC : Lv); } I = E;
		}
		for (; I < N; ++I) if (In(M.Shapes[I])) { Pts(M.Shapes[I]); P.Line(Q, 3.4f, Case); P.Line(Q, 1.8f, RailC); }
	}
	void Route(FInk& P, const FSAPath& X, const FView& Vw, float From, float W, const FLinearColor& C)
	{
		TArray<FVector2f> Q; auto Out = [&] { if (Q.Num() > 1) { P.Line(Q, W + 3, Back.CopyWithNewOpacity(.8f)); P.Line(Q, W, C); } Q.Reset(); }; int32 J = 0; const FVector A = X.At(From, &J); const FBox2f B = Vw.B.ExpandBy(20.f); FVector2f Last(1e9f, 1e9f);
		for (int32 K = J; K < X.P.Num(); ++K) { const FVector P3 = K == J ? A : X.P[K]; if (!B.IsInside(FVector2f(P3.X, P3.Y) * .01f)) { Out(); continue; } const FVector2f S = Vw.To(P3); if (K + 1 < X.P.Num() && FVector2f::Distance(S, Last) < 2.5f && Q.Num()) continue; Q.Add(S); Last = S; } Out();
	}
	/** 玩家：带描边的箭头。Yaw 为屏幕角度（弧度，0 向右，顺时针） */
	void Arrow(FInk& P, const FVector2f& C, float Yaw, float S) { const FVector2f F(FMath::Cos(Yaw), FMath::Sin(Yaw)), R(-F.Y, F.X); for (float K : { 1.32f, 1.f }) { const float Z = S * K; const FLinearColor Cl = K > 1 ? Back : White; const FVector2f T = C + F * Z, B = C - F * Z * .42f; P.Poly({ T, C - F * Z * .8f + R * Z * .72f, B }, Cl); P.Poly({ T, B, C - F * Z * .8f - R * Z * .72f }, Cl); } }
	/** 标记图标：停车点是一辆俯视小车，开走后只剩车位框；起点是带编号的圆；旧车为琥珀色 */
	void Icon(FInk& P, const FSAMark& M, const FVector2f& C, float S, bool bSel)
	{
		if (bSel) { P.Disc(C, S * 1.75f, Pink); P.Disc(C, S * 1.5f, Back); } auto Rc = [&](float X, float Y, float W, float H, const FLinearColor& Cl) { P.Poly({ C + FVector2f(X, Y) * S, C + FVector2f(X + W, Y) * S, C + FVector2f(X + W, Y + H) * S, C + FVector2f(X, Y + H) * S }, Cl); };
		if (M.Kind == FSAMark::Start) { P.Disc(C, S * 1.12f, Back); P.Disc(C, S, White); return; }
		if (M.Kind == FSAMark::Point) { P.Disc(C, S * .75f, Back); P.Disc(C, S * .55f, Pink); return; }
		if (M.Kind == FSAMark::Cop) { P.Disc(C, S * .95f, White); P.Disc(C, S * .8f, FMath::Fmod(FPlatformTime::Seconds(), .5) < .25 ? FLinearColor(1, .1f, .08f) : FLinearColor(.08f, .25f, 1)); return; }
		if (M.Kind == FSAMark::Act)   // 测速：竖牌；漂移区：斜杠；飞跃：上箭头；灯笼：小菱形
		{
			const float A = M.bOn ? 1.f : .6f; const FLinearColor Ac = (M.Act2 == 0 ? Cyan : M.Act2 == 1 ? Pink : Amber).CopyWithNewOpacity(A); if (M.Act2 == 3) { P.Poly({ C + FVector2f(0, -.62f) * S, C + FVector2f(.48f, 0) * S, C + FVector2f(0, .62f) * S, C + FVector2f(-.48f, 0) * S }, Back); P.Poly({ C + FVector2f(0, -.46f) * S, C + FVector2f(.34f, 0) * S, C + FVector2f(0, .46f) * S, C + FVector2f(-.34f, 0) * S }, Ac); return; }
			P.Poly({ C + FVector2f(-.86f, -.86f) * S, C + FVector2f(.86f, -.86f) * S, C + FVector2f(.86f, .86f) * S, C + FVector2f(-.86f, .86f) * S }, Back); if (M.Act2 == 0) { Rc(-.5f, -.55f, 1, .62f, Ac); Rc(-.09f, .07f, .18f, .5f, Ac); } else if (M.Act2 == 1) for (float X : { -.55f, .05f }) P.Poly({ C + FVector2f(X + .22f, -.55f) * S, C + FVector2f(X + .52f, -.55f) * S, C + FVector2f(X + .24f, .55f) * S, C + FVector2f(X - .06f, .55f) * S }, Ac); else { P.Poly({ C + FVector2f(0, -.62f) * S, C + FVector2f(.55f, 0) * S, C + FVector2f(-.55f, 0) * S }, Ac); Rc(-.18f, 0, .36f, .55f, Ac); } return;
		}
		const FLinearColor Cl = M.Kind == FSAMark::Left ? Amber : Cyan; P.Disc(C, S * 1.12f, Cl.CopyWithNewOpacity(M.bOn ? 1.f : .55f)); P.Disc(C, S * .96f, Back); if (!M.bOn) { Rc(-.36f, -.62f, .1f, 1.24f, Cl); Rc(.26f, -.62f, .1f, 1.24f, Cl); Rc(-.36f, .52f, .72f, .1f, Cl); return; }
		P.Poly({ C + FVector2f(-.24f, -.64f) * S, C + FVector2f(.24f, -.64f) * S, C + FVector2f(.36f, -.42f) * S, C + FVector2f(.36f, .52f) * S, C + FVector2f(.26f, .64f) * S, C + FVector2f(-.26f, .64f) * S, C + FVector2f(-.36f, .52f) * S, C + FVector2f(-.36f, -.42f) * S }, Cl); Rc(-.24f, -.26f, .48f, .2f, Back); Rc(-.22f, .30f, .44f, .14f, Back);
	}
	/** 目的地：竖杆加菱形，尖端落在真实位置 */
	void Pin(FInk& P, const FVector2f& C, float S) { P.Poly({ C, C + FVector2f(-S * .72f, -S * 1.3f), C + FVector2f(0, -S * 2.1f), C + FVector2f(S * .72f, -S * 1.3f) }, Back); const FVector2f D = C - FVector2f(0, 2); P.Poly({ D, D + FVector2f(-S * .56f, -S * 1.18f), D + FVector2f(0, -S * 1.86f), D + FVector2f(S * .56f, -S * 1.18f) }, Pink); P.Disc(D - FVector2f(0, S * 1.2f), S * .2f, White); }
	/** 转向图标，画在 S×S 的方格里 */
	void Turn(FInk& P, FSAPath::ETurn T, const FVector2f& C, float S, const FLinearColor& Cl)
	{
		if (T == FSAPath::Arrive) { Pin(P, C + FVector2f(0, S * .46f), S * .46f); return; } TArray<FVector2f> Q; FVector2f D(0, -1); const float Sg = T == FSAPath::Left || T == FSAPath::KeepLeft || T == FSAPath::SharpLeft || T == FSAPath::UTurn ? -1.f : 1.f;
		switch (T)
		{
		case FSAPath::Right: case FSAPath::Left: Q = { { -.22f, .46f }, { -.22f, .02f }, { -.17f, -.10f }, { -.05f, -.15f }, { .16f, -.15f } }; D = { 1, 0 }; break;
		case FSAPath::KeepRight: case FSAPath::KeepLeft: Q = { { -.14f, .46f }, { -.14f, .12f }, { -.09f, .0f }, { .10f, -.16f } }; D = FVector2f(.72f, -.69f); break;
		case FSAPath::SharpRight: case FSAPath::SharpLeft: Q = { { -.20f, .46f }, { -.20f, -.28f }, { -.12f, -.32f }, { .10f, -.04f } }; D = FVector2f(.62f, .78f); break;
		case FSAPath::UTurn: Q = { { -.24f, .46f }, { -.24f, -.12f }, { -.17f, -.28f }, { 0, -.35f }, { .17f, -.28f }, { .24f, -.12f }, { .24f, .06f } }; D = { 0, 1 }; break;
		default: Q = { { 0, .46f }, { 0, -.12f } }; break;
		}
		const FVector2f E = Q.Last(); for (FVector2f& X : Q) X = C + FVector2f(X.X * Sg, X.Y) * S; P.Line(Q, S * .15f, Cl); const FVector2f N(-D.Y, D.X); auto Mp = [&](FVector2f X) { return C + FVector2f(X.X * Sg, X.Y) * S; }; P.Poly({ Mp(E + D * .34f), Mp(E + N * .24f - D * .03f), Mp(E - N * .24f - D * .03f) }, Cl);
	}

	class FKeys : public IInputProcessor
	{
	public:
		TWeakObjectPtr<USAMap> M; virtual void Tick(const float, FSlateApplication&, TSharedRef<ICursor>) override {}
		virtual bool HandleKeyDownEvent(FSlateApplication&, const FKeyEvent& E) override { const FKey K = E.GetKey(); if (!M.IsValid() || ((E.IsControlDown() || E.IsCommandDown() || E.IsAltDown()) && !K.IsModifierKey() && K != EKeys::Escape)) return false; return M->OnKey(K, E.IsRepeat()); }
		virtual bool HandleKeyUpEvent(FSlateApplication&, const FKeyEvent& E) override { return M.IsValid() && M->OnKeyUp(E.GetKey()); }
		/** 只在大地图打开时读摇杆与扳机；事件照样传下去，松手回零的消息不会被吃掉 */
		virtual bool HandleAnalogInputEvent(FSlateApplication&, const FAnalogInputEvent& E) override { if (M.IsValid()) { static const FKey A[] = { EKeys::Gamepad_LeftX, EKeys::Gamepad_LeftY, EKeys::Gamepad_LeftTriggerAxis, EKeys::Gamepad_RightTriggerAxis }; for (int32 I = 0; I < 4; ++I) if (E.GetKey() == A[I]) M->Axis[I] = FMath::Abs(E.GetAnalogValue()) < .18f ? 0.f : E.GetAnalogValue(); } return false; }
		virtual const TCHAR* GetDebugName() const override { return TEXT("SAMap"); }
	};
}
using namespace SAMapUi;

bool FSABase::Load()
{
	TArray<uint8> B; if (!FFileHelper::LoadFileToArray(B, *(FPaths::ProjectContentDir() / TEXT("Data/map.bin"))) || B.Num() < 28 || FMemory::Memcmp(B.GetData(), "SAB1", 4)) return false; const uint8 *Q = B.GetData() + 4, *E = B.GetData() + B.Num(); auto Rd = [&Q](auto& X) { FMemory::Memcpy(&X, Q, sizeof(X)); Q += sizeof(X); };
	int32 NS, NL; Rd(NS); Rd(NL); FVector2f A, C; Rd(A); Rd(C); Box = FBox2f(A, C); if (NS < 0 || NL < 0) return false; Shapes.Reserve(NS);
	for (int32 I = 0; I < NS; ++I) { FShape S; uint8 K; uint16 P, T; if (Q + 12 > E) return false; Rd(K); Rd(S.Fl); Rd(S.Ref); Rd(S.Z); Rd(P); Rd(T); if (K > Road || Q + P * 8 + T * 6 > E) return false; S.K = EKind(K); S.P0 = Pt.Num(); S.NP = P; S.T0 = Tri.Num(); S.NT = T; Pt.AddUninitialized(P); FMemory::Memcpy(&Pt[S.P0], Q, P * 8); Q += P * 8; Tri.AddUninitialized(T * 3); if (T) FMemory::Memcpy(&Tri[S.T0], Q, T * 6); Q += T * 6; S.B = FBox2f(&Pt[S.P0], P); Shapes.Add(S); }
	for (int32 I = 0; I < NL && Q + 48 <= E; ++I) { FLabel L; Rd(L.Rank); Rd(L.P); L.Name = UTF8_TO_TCHAR(reinterpret_cast<const char*>(Q)); Q += 36; Labels.Add(L); } Labels.StableSort([](const FLabel& X, const FLabel& Y) { return X.Rank > Y.Rank; }); Pt.Shrink(); Tri.Shrink(); return true;
}
SIZE_T FSABase::Bytes() const { return Shapes.GetAllocatedSize() + Pt.GetAllocatedSize() + Tri.GetAllocatedSize() + Labels.GetAllocatedSize(); }

FString SACarTag(const FString& Id) { return Short(Id); }

// ---------------------------------------------------------------- 小地图

/** 左下角，车头朝上。随“界面大小”一起缩放。1080 基准：占 x 40~340、y 高度-372~高度-72；导航提示在它正上方 84 高。下方按键提示行、左上圈速、右侧仪表都不碰 */
class SSAMini : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SSAMini) {} SLATE_END_ARGS()
	TWeakObjectPtr<USAMap> M; mutable float Rad = 150, Yaw = 1e9f; mutable double Last = 0;
	void Construct(const FArguments&, USAMap* In) { M = In; SetVisibility(EVisibility::HitTestInvisible); }
	virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(100, 100); }
	virtual int32 OnPaint(const FPaintArgs&, const FGeometry& G, const FSlateRect&, FSlateWindowElementList& O, int32 L, const FWidgetStyle&, bool) const override
	{
		if (!M.IsValid() || !M->ShowMini()) return L; const double T0 = FPlatformTime::Seconds(); const FVector2f Z = FVector2f(G.GetLocalSize()); if (Z.Y < 100) return L; const float Us = FSASettings::Get().UiScale; FInk P(O, G, L, Z.Y / 1080.f * Us, M->Font); const float H = 1080 / Us, X0 = 40, S = 300, Y0 = H - 72 - S;
		const ASACar* C = M->Car(); const FVector Ps = C->GetActorLocation(); const FVector2f Me = FVector2f(Ps.X, Ps.Y) * .01f; const float Dt = FMath::Clamp(float(T0 - Last), 0.f, .1f); Last = T0;
		const float Yw = C->GetActorRotation().Yaw; Yaw = Yaw > 1e8f || Dt >= .1f ? Yw : Yaw + FRotator::NormalizeAxis(Yw - Yaw) * (1 - FMath::Exp(-Dt * 9)); Rad = FMath::FInterpTo(Rad, FMath::GetMappedRangeValueClamped(FVector2f(20, 140), FVector2f(125, 260), FMath::Abs(C->Kmh())), Dt, .9f);
		FView Vw; Vw.C = Me; Vw.S = FVector2f(X0 + S * .5f, Y0 + S * .64f); Vw.K = S * .64f / Rad; FMath::SinCos(&Vw.Si, &Vw.Co, FMath::DegreesToRadians(-90 - Yaw)); const float R = S * .82f / Vw.K; Vw.B = FBox2f(Me - FVector2f(R, R), Me + FVector2f(R, R)); 
		P.Box(X0 - 3, Y0 - 3, S + 6, S + 6, Back.CopyWithNewOpacity(.75f)); O.PushClip(FSlateClippingZone(P.At(X0, Y0, S, S))); P.Box(X0, Y0, S, S, Land.CopyWithNewOpacity(.94f)); Ground(P, M->Base(), Vw, false);
		const bool bRc = M->Racing(); if (bRc) { if (M->Circuit()) Route(P, *M->Circuit(), Vw, 0, 6, Cyan); } else if (const auto& W = M->Path()) Route(P, *W, Vw, M->At, 6, Pink); auto Edge = [&](FVector2f A, float Pd) { const FBox2f B(FVector2f(X0 + Pd, Y0 + Pd), FVector2f(X0 + S - Pd, Y0 + S - 28 - Pd)); if (B.IsInside(A)) return A; const FVector2f D = A - Vw.S; float K = 1; if (D.X > 0) K = FMath::Min(K, (B.Max.X - Vw.S.X) / D.X); if (D.X < 0) K = FMath::Min(K, (B.Min.X - Vw.S.X) / D.X); if (D.Y > 0) K = FMath::Min(K, (B.Max.Y - Vw.S.Y) / D.Y); if (D.Y < 0) K = FMath::Min(K, (B.Min.Y - Vw.S.Y) / D.Y); return Vw.S + D * K; };
		TArray<TPair<FVector2f, FString>> Num; if (bRc)
		{   // 下一个检查点粉色并在图边指方向，其后的青色，过了的灰色
			const auto& Cp = M->Gates(); const int32 Nx = M->Gate(); for (int32 I = 0; I < Cp.Num(); ++I) if (const FVector2f A = Vw.To(Cp[I]); I != Nx && A.X > X0 - 9 && A.X < X0 + S + 9 && A.Y > Y0 - 9 && A.Y < Y0 + S + 9) { P.Disc(A, 7, Back); P.Disc(A, 5, I > Nx || Nx == 0 ? Cyan : Grey.CopyWithNewOpacity(.6f)); }
			if (const USARace* Rc = USARace::Of(M.Get())) for (const FSAFoe& F : Rc->Foes) if (F.Car.IsValid()) if (const FVector2f A = Vw.To(F.Car->GetActorLocation()); A.X > X0 - 8 && A.X < X0 + S + 8 && A.Y > Y0 - 8 && A.Y < Y0 + S + 8) { P.Disc(A, 8, Back); P.Disc(A, 6, Amber); }
			if (Cp.IsValidIndex(Nx)) { const FVector2f A = Vw.To(Cp[Nx]), B = Edge(A, 10); if (A == B) { P.Disc(A, 12, Back); P.Disc(A, 10, Pink); P.Disc(A, 5, White); } else { P.Disc(B, 8, Back); P.Disc(B, 6, Pink); } }
		}
		else for (const FSAMark& K : M->Marks()) { const FVector2f A = Vw.To(K.P); if (A.X > X0 - 14 && A.X < X0 + S + 14 && A.Y > Y0 - 14 && A.Y < Y0 + S + 14) { Icon(P, K, A, 11, false); if (K.Kind == FSAMark::Start) Num.Add({ A, K.Tag }); } } P.Flush(); for (const auto& K : Num) P.Text(K.Value, K.Key.X, K.Key.Y, K.Value.Len() > 2 ? 8 : K.Value.Len() > 1 ? 10 : 11, Back, .5f);
		if (!bRc && M->Dest()) { const FVector2f A = Vw.To(M->Dest()->P), B = Edge(A, 10); if (A == B) Pin(P, A, 14); else { P.Disc(B, 8, Back); P.Disc(B, 6, Pink); } } Arrow(P, Vw.S, -UE_HALF_PI + FMath::DegreesToRadians(FRotator::NormalizeAxis(Yw - Yaw)), 13);
		{ const FVector2f Nd(-Vw.Si * -1.f, -Vw.Co), B = Edge(Vw.S + Nd * 999, 14); P.Disc(B, 11, Back.CopyWithNewOpacity(.8f)); P.Flush(); P.Text(TEXT("北"), B.X, B.Y, 10, Grey, .5f); }
		P.Box(X0, Y0 + S - 28, S, 28, Back.CopyWithNewOpacity(.78f)); if (const FSANet* N = M->Net(); N && N->Roads.IsValidIndex(M->RoadNow())) P.Text(N->Roads[M->RoadNow()].Name, X0 + 12, Y0 + S - 14, 13, White); if (bRc) P.Text(M->Gates().Num() ? FString::Printf(TEXT("检查点 %d / %d"), FMath::Min(M->Gate() + 1, M->Gates().Num()), M->Gates().Num()) : FString(TEXT("比赛中")), X0 + S - 12, Y0 + S - 14, 13, Cyan, 1); else if (M->Path()) P.Text(TEXT("剩余 ") + Dist(M->Remain()), X0 + S - 12, Y0 + S - 14, 13, Pink, 1); else P.Text(FSASettings::Get().K(ESAKey::Map).GetDisplayName(false).ToString() + TEXT(" 地图"), X0 + S - 12, Y0 + S - 14, 12, Grey, 1); O.PopClip(); P.Box(X0 - 3, Y0 - 3, 40, 3, Pink);
		if (!bRc) Guide(P, X0, Y0 - 96, S); const double Ms = (FPlatformTime::Seconds() - T0) * 1000; M->PaintMs += Ms; M->PaintMax = FMath::Max(M->PaintMax, Ms); ++M->PaintN; return P.L;
	}
	void Guide(FInk& P, float X, float Y, float W) const
	{
		if (FPlatformTime::Seconds() - M->DoneT < 4) { P.Box(X - 3, Y, W + 6, 84, Back.CopyWithNewOpacity(.75f)); Turn(P, FSAPath::Arrive, { X + 42, Y + 42 }, 50, Pink); P.Flush(); P.Text(TEXT("已到达"), X + 88, Y + 30, 20, White); P.Text(M->DoneName, X + 88, Y + 59, 13, Cyan); return; }
		if (!M->Dest()) return; P.Box(X - 3, Y, W + 6, 84, Back.CopyWithNewOpacity(.75f)); const auto& Q = M->Path(); if (!Q) { P.Text(TEXT("正在计算路线"), X + 14, Y + 42, 17, Grey); return; }
		const FSAPath::FTurn* T = nullptr; for (const auto& K : Q->Turns) if (K.S > M->At - 600) { T = &K; break; } if (!T) return; if (M->bWrong) { Turn(P, FSAPath::UTurn, { X + 42, Y + 42 }, 56, Pink); P.Flush(); P.Text(TEXT("请掉头"), X + 88, Y + 29, 23, White); P.Text(TEXT("路线在反方向"), X + 88, Y + 60, 13, Grey); return; }
		const float D = FMath::Max(T->S - M->At, 0.f); const bool bHot = D < 9000; Turn(P, T->Kind, { X + 42, Y + 42 }, 56, bHot ? Pink : White); P.Flush();
		const float A = P.Text(D < 1200 ? FString(TEXT("现在")) : Dist(D), X + 88, Y + 29, 23, White); P.Text(FSAPath::Name(T->Kind), X + 100 + A, Y + 32, 16, bHot ? Pink : Cyan); P.Text(T->Name.IsEmpty() ? (M->Dest()->Tag.IsEmpty() ? M->Dest()->Name : M->Dest()->Tag) : T->Name, X + 88, Y + 60, 13, Grey);
	}
};

// ---------------------------------------------------------------- 大地图

/** 全屏大地图：北朝上。鼠标点选；键盘和手柄用画面中央的准星选，靠近标记时自动吸附 */
class SSABigMap : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SSABigMap) {} SLATE_END_ARGS()
	USAMap* M = nullptr; FVector2f C, Tc; float K = .4f, Tk = .4f, Kmin = .3f; mutable float Un = 1; mutable FVector2f Sz = FVector2f(1920, 1080); bool bCross = false, bPad = false, bDrag = false, bMoved = false; TOptional<FSAMark> Sel; FVector2f Dn, Cur = FVector2f(-1, -1); TSharedPtr<FSAPath> Pre; UE::Tasks::TTask<TSharedPtr<FSAPath>> Job; bool bJob = false; mutable FBox2f Btn = FBox2f(ForceInit); mutable TArray<FBox2f> Hops;   /* 设目的地按钮、直接前往按钮 */ FString Tip; double TipT = -100;
	void Construct(const FArguments&, USAMap* In) { M = In; if (const ASACar* X = M->Car()) C = FVector2f(X->GetActorLocation().X, X->GetActorLocation().Y) * .01f; Tc = C; K = Tk = .8f; }
	virtual ~SSABigMap() override { if (bJob) Job.Wait(); }
	virtual FVector2D ComputeDesiredSize(float) const override { return FVector2D(100, 100); }
	FView View() const { FView V; V.C = C; V.K = K; V.S = Sz * .5f; const FVector2f H = Sz * .5f / K; V.B = FBox2f(C - H, C + H); return V; }
	void Clamp() { const FBox2f& B = M->Base().Box; Kmin = FMath::Min((Sz.Y - 150) / B.GetSize().Y, Sz.X / B.GetSize().X); Tk = FMath::Clamp(Tk, Kmin, 6.f); Tc.X = FMath::Clamp(Tc.X, B.Min.X, B.Max.X); Tc.Y = FMath::Clamp(Tc.Y, B.Min.Y, B.Max.Y); }
	void Zoom(float F, const FVector2f* At = nullptr) { const FVector2f D = At ? *At - Sz * .5f : FVector2f::ZeroVector, W = C + D / K; Tk *= F; Clamp(); if (At) { Tc = W - D / Tk; Clamp(); C = Tc; K = Tk; } }
	void Pan(const FVector2f& Px) { Tc += Px / K; Clamp(); C = Tc; }
	void All() { Tk = 0; Tc = M->Base().Box.GetCenter(); Clamp(); Tc.Y += 52 / Tk; }   // 让开底部图例

	int32 MarkAt(const FVector2f& P, float R) const { const FView V = View(); int32 B = -1; const auto& L = M->Marks(); for (int32 I = 0; I < L.Num(); ++I) if (const float D = FVector2f::Distance(V.To(L[I].P), P); D < R) { R = D; B = I; } return B; }
	/** P 处可以选的东西：先标记，再路面 */
	bool Target(const FVector2f& P, FSAMark& O) const
	{
		if (const int32 I = MarkAt(P, 24); I >= 0) { O = M->Marks()[I]; return true; } const FSANet* N = M->Net(); if (!N) return false; const FVector2f W = View().From(P) * 100; const int32 I = N->Pick(FVector2D(W), FMath::Max(2600.f / K, 1200.f)); if (I < 0) return false;
		O = FSAMark(); O.Kind = FSAMark::Point; O.P = FVector(N->P[I]); O.Name = N->Roads[N->Lanes[N->LaneOf[I]].Road].Name; O.Sub = FString::Printf(TEXT("路面  海拔 %.0f 米"), N->P[I].Z / 100); return true;
	}
	void Select(const FSAMark& X) { const bool bNew = !Sel || !Sel->Same(X); Sel = X; if (bNew) { Pre.Reset(); Ask(); } }
	/** 在后台算预览路线 */
	void Ask() { if (bJob || !Sel || !M->Net() || !M->Car()) return; bJob = true; const FVector A = M->Car()->GetActorLocation(), B = Sel->P; const float Yw = M->Car()->GetActorRotation().Yaw; Job = UE::Tasks::Launch(UE_SOURCE_LOCATION, [N = M->NetRef(), A, B, Yw] { return N->Find(A, Yw, B); }); }
	void Accept()
	{
		FSAMark X; const FVector2f Mid = Sz * .5f; if (bCross) { C = Tc; K = Tk; }   // 镜头还在滑动时按确认，以要去的位置为准
		 if (bCross && !(Sel && FVector2f::Distance(View().To(Sel->P), Mid) < 24)) { if (!Target(Mid, X)) { Tip = TEXT("这里没有路"); TipT = FPlatformTime::Seconds(); return; } Select(X); } if (!Sel || Busy()) return;
		if (M->Dest() && M->Dest()->Same(*Sel)) M->Cancel(); else M->Go(*Sel);
	}
	/** 比赛进行中只能看图，不能设目的地或跳走 */
	bool Busy() { if (!M->Racing()) return false; Tip = TEXT("比赛中不能导航"); TipT = FPlatformTime::Seconds(); return true; }
	/** 直接前往所选起点；同一起点有两条路线时 I 选第几条 */
	void Leap(int32 I) { if (Busy()) return; if (Sel && Sel->Rts.IsValidIndex(I)) M->Jump(Sel->Rts[I].Key); }
	void Cycle(int32 D) { const auto& L = M->Marks(); if (!L.Num()) return; int32 I = Sel ? L.IndexOfByPredicate([&](const FSAMark& X) { return X.Same(*Sel); }) : -1; I = I < 0 ? (D > 0 ? 0 : L.Num() - 1) : (I + D + L.Num()) % L.Num(); Select(L[I]); Tc = FVector2f(L[I].P.X, L[I].P.Y) * .01f; Tk = FMath::Max(Tk, .9f); Clamp(); bCross = true; }

	void Key(const FKey& Q, bool bRep)
	{
		bPad = Q.IsGamepadKey(); auto Is = [&](std::initializer_list<FKey> L) { for (const FKey& X : L) if (X == Q) return true; return false; }; if (bRep) return;
		if (Is({ EKeys::Up, EKeys::Down, EKeys::Left, EKeys::Right, EKeys::W, EKeys::A, EKeys::S, EKeys::D, EKeys::Gamepad_DPad_Up, EKeys::Gamepad_DPad_Down, EKeys::Gamepad_DPad_Left, EKeys::Gamepad_DPad_Right })) { if (!bCross) Sel.Reset(); bCross = true; }   // 平移在 Step 里按住持续
		else if (Is({ EKeys::Escape, EKeys::Gamepad_FaceButton_Right, EKeys::Gamepad_Special_Left, EKeys::Gamepad_Special_Right }) || Q == FSASettings::Get().K(ESAKey::Map)) M->Close();
		else if (Is({ EKeys::Enter, EKeys::SpaceBar, EKeys::Gamepad_FaceButton_Bottom })) Accept(); else if (Is({ EKeys::BackSpace, EKeys::Delete, EKeys::Gamepad_FaceButton_Left })) M->Cancel();
		else if (Is({ EKeys::Tab, EKeys::Gamepad_RightShoulder })) Cycle(1); else if (Is({ EKeys::Q, EKeys::Gamepad_LeftShoulder })) Cycle(-1); else if (Is({ EKeys::G, EKeys::Gamepad_LeftThumbstick })) Leap(0); else if (Is({ EKeys::H, EKeys::Gamepad_RightThumbstick })) Leap(1); else if (Is({ EKeys::F, EKeys::Gamepad_FaceButton_Top })) Home();
	}
	/** 在“以车为中心”和“全图”之间切换 */
	void Home() { const ASACar* X = M->Car(); if (!X) return; const FVector2f P = FVector2f(X->GetActorLocation().X, X->GetActorLocation().Y) * .01f; if (FVector2f::Distance(P, Tc) < 5 && Tk > Kmin * 1.3f) All(); else { Tc = P; Tk = 1.1f; Clamp(); } }
	void Step(float Dt)
	{
		const auto& H = M->Held; auto On = [&](std::initializer_list<FKey> L) { for (const FKey& X : L) if (H.Contains(X)) return 1.f; return 0.f; };
		FVector2f D(On({ EKeys::Right, EKeys::D, EKeys::Gamepad_DPad_Right }) - On({ EKeys::Left, EKeys::A, EKeys::Gamepad_DPad_Left }) + M->Axis[0], On({ EKeys::Down, EKeys::S, EKeys::Gamepad_DPad_Down }) - On({ EKeys::Up, EKeys::W, EKeys::Gamepad_DPad_Up }) - M->Axis[1]); if (!D.IsNearlyZero()) { bCross = true; if (M->Axis[0] != 0 || M->Axis[1] != 0) bPad = true; if (D.Size() > 1) D.Normalize(); Tc += D * 760 * Dt / K; Clamp(); C = Tc; }
		if (const float Z = On({ EKeys::Equals, EKeys::Add, EKeys::E, EKeys::PageUp }) - On({ EKeys::Hyphen, EKeys::Subtract, EKeys::R, EKeys::PageDown }) + M->Axis[3] - M->Axis[2]; Z != 0) Zoom(FMath::Exp(Z * 1.7f * Dt)); Clamp(); K = FMath::FInterpTo(K, Tk, Dt, 14.f); C = FVector2f(FMath::Vector2DInterpTo(FVector2D(C), FVector2D(Tc), Dt, 12.f));
		if (bCross && !D.IsNearlyZero()) { if (const int32 I = MarkAt(Sz * .5f, 24); I >= 0) Select(M->Marks()[I]); else Sel.Reset(); }
		if (bJob && Job.IsCompleted()) { bJob = false; auto X = Job.GetResult(); if (Sel && X && FVector::Dist(X->Goal, Sel->P) < 1) Pre = X; else if (Sel && !Pre) { if (X) Ask(); } }
	}

	FVector2f Loc(const FGeometry& G, const FPointerEvent& E) const { return FVector2f(G.AbsoluteToLocal(E.GetScreenSpacePosition())) / Un; }
	virtual FReply OnMouseButtonDown(const FGeometry& G, const FPointerEvent& E) override { const FKey B = E.GetEffectingButton(); if (B == EKeys::RightMouseButton) { M->Cancel(); return FReply::Handled(); } if (B != EKeys::LeftMouseButton && B != EKeys::MiddleMouseButton) return FReply::Handled(); bDrag = true; bMoved = false; bPad = false; Dn = Cur = Loc(G, E); return FReply::Handled().CaptureMouse(SharedThis(this)); }
	virtual FReply OnMouseMove(const FGeometry& G, const FPointerEvent& E) override { const FVector2f P = Loc(G, E); if (bDrag) { if (!bMoved && FVector2f::Distance(P, Dn) > 5) { bMoved = true; Cur = Dn; } if (bMoved) Pan(Cur - P); } Cur = P; return FReply::Handled(); }
	virtual FReply OnMouseButtonUp(const FGeometry& G, const FPointerEvent& E) override
	{
		if (!bDrag) return FReply::Handled(); bDrag = false; if (!bMoved && E.GetEffectingButton() == EKeys::LeftMouseButton) { const FVector2f P = Loc(G, E); FSAMark X; bCross = false; if (const int32 Hp = Sel ? Hops.IndexOfByPredicate([&](const FBox2f& B) { return B.IsInside(P); }) : -1; Hp >= 0) Leap(Hp); else if (Sel && Btn.IsInside(P)) Accept(); else if (Target(P, X)) { if (Sel && Sel->Same(X)) Accept(); else Select(X); } else { Sel.Reset(); Pre.Reset(); } } return FReply::Handled().ReleaseMouseCapture();
	}
	virtual FReply OnMouseButtonDoubleClick(const FGeometry& G, const FPointerEvent& E) override { return OnMouseButtonDown(G, E); }
	virtual FReply OnMouseWheel(const FGeometry& G, const FPointerEvent& E) override { const FVector2f P = Loc(G, E); Zoom(FMath::Pow(1.16f, E.GetWheelDelta()), &P); return FReply::Handled(); }
	/** 触控板：双指滑动平移，捏合缩放 */
	virtual FReply OnTouchGesture(const FGeometry& G, const FPointerEvent& E) override { const FVector2f P = Loc(G, E), D = FVector2f(E.GetGestureDelta()); if (E.GetGestureType() == EGestureEvent::Scroll) { Pan(-D / Un); return FReply::Handled(); } if (E.GetGestureType() == EGestureEvent::Magnify) { Zoom(FMath::Clamp(1 + D.X, .5f, 2.f), &P); return FReply::Handled(); } return FReply::Unhandled(); }
	virtual FCursorReply OnCursorQuery(const FGeometry&, const FPointerEvent&) const override { return FCursorReply::Cursor(bDrag && bMoved ? EMouseCursor::GrabHandClosed : EMouseCursor::Default); }

	virtual int32 OnPaint(const FPaintArgs&, const FGeometry& G, const FSlateRect&, FSlateWindowElementList& O, int32 L, const FWidgetStyle&, bool) const override
	{
		const FVector2f Z = FVector2f(G.GetLocalSize()); if (!M || !M->Font || Z.Y < 50) return L; Un = Z.X / Z.Y < 1.3f ? Z.X / 1404.f : Z.Y / 1080.f; Sz = Z / Un; const float W = Sz.X, H = Sz.Y; FInk P(O, G, L, Un, M->Font); const FView V = View(); P.Box(0, 0, W, H, Land); Ground(P, M->Base(), V, K > .55f);
		const bool bDest = Sel && M->Dest() && M->Dest()->Same(*Sel); if (M->Racing()) { if (M->Circuit()) Route(P, *M->Circuit(), V, 0, 5, Cyan); } else { if (Pre && Sel && !bDest) Route(P, *Pre, V, 0, 4, White.CopyWithNewOpacity(.75f)); if (const auto& R = M->Path()) Route(P, *R, V, M->At, 6, Pink); }
		const auto& Mk = M->Marks(); const float Is = FMath::GetMappedRangeValueClamped(FVector2f(.4f, 1.6f), FVector2f(10, 15), K); for (int32 T = 0; T < 2; ++T) for (const FSAMark& X : Mk) if (const bool b = Sel && X.Same(*Sel); b == (T == 1)) Icon(P, X, V.To(X.P), b ? Is * 1.2f : Is, b); if (Sel && Sel->Kind == FSAMark::Point && !bDest) Icon(P, *Sel, V.To(Sel->P), 12, true);
		if (M->Dest()) Pin(P, V.To(M->Dest()->P) - FVector2f(0, M->Dest()->Kind == FSAMark::Point ? 0 : Is), 15); if (const ASACar* X = M->Car()) Arrow(P, V.To(X->GetActorLocation()), FMath::DegreesToRadians(X->GetActorRotation().Yaw), 15);
		if (bCross) { const FVector2f A = Sz * .5f; for (const FVector2f& D : { FVector2f(1, 0), FVector2f(-1, 0), FVector2f(0, 1), FVector2f(0, -1) }) { P.Line({ A + D * 9, A + D * 24 }, 5, Back); P.Line({ A + D * 10, A + D * 23 }, 2.4f, White); } } P.Flush();
		// 文字：标记名优先，其后地名；互相压住的不画
		TArray<FBox2f> Used; const FBox2f Card(FVector2f(W - 436, 40), FVector2f(W - 40, 290 + (Sel ? 56 * Sel->Rts.Num() : 0))), Head(FVector2f(0, 0), FVector2f(430, 170)); Used.Add(Head); if (Sel) Used.Add(Card); for (const FSAMark& X : Mk) { const FVector2f A = V.To(X.P); Used.Add(FBox2f(A - FVector2f(Is, Is), A + FVector2f(Is, Is))); }
		auto Put = [&](const FString& T, const FVector2f& A, float S, const FLinearColor& Cl, bool bMust) { const FVector2f Q = P.Size(T, S); const FBox2f B(A - Q * .5f, A + Q * .5f); if (B.Max.X < 0 || B.Max.Y < 0 || B.Min.X > W || B.Min.Y > H - 60) return true; if (!bMust) for (const FBox2f& X : Used) if (X.Intersect(B)) return false; Used.Add(B); P.Text(T, A.X, A.Y, S, Cl, .5f, true); return true; };
		for (const FSAMark& X : Mk) if (X.Kind == FSAMark::Start) { const FVector2f A = V.To(X.P); P.Text(X.Tag, A.X, A.Y, Is * (X.Tag.Len() > 2 ? .72f : X.Tag.Len() > 1 ? .9f : 1.05f), Back, .5f); }
		for (int32 T = 0; T < 2; ++T) for (const FSAMark& X : Mk) { const bool b = Sel && X.Same(*Sel); if (b != (T == 0)) continue; const FVector2f A = V.To(X.P); const FString N = X.Kind == FSAMark::Start ? X.Name : X.Tag; const float S = b ? 17 : 14; const FLinearColor Cl = X.Kind == FSAMark::Left ? Amber : X.Kind == FSAMark::Start ? White : X.Kind == FSAMark::Act ? (X.Act2 == 0 ? Cyan : X.Act2 == 1 ? Pink : Amber) : X.bOn ? Cyan : Grey; if (N.IsEmpty() || (X.Kind == FSAMark::Act && !b && K < .7f)) continue; const float Hw = P.Size(N, S).X * .5f; if (!Put(N, A + FVector2f(0, Is + 12), S, Cl, b) && !Put(N, A - FVector2f(0, Is + 12), S, Cl, false) && !Put(N, A + FVector2f(Is + 7 + Hw, 0), S, Cl, false)) Put(N, A - FVector2f(Is + 7 + Hw, 0), S, Cl, false); }
		for (const auto& X : M->Base().Labels) { if ((X.Rank == 0 && K < .75f) || (X.Rank == 1 && K < .36f)) continue; const FVector2f A = V.To(X.P); if (X.Rank == 2) Put(X.Name, A, 21, FLinearColor(.16f, .42f, .54f), false); else Put(X.Name, A, X.Rank == 3 ? 15 : 13, X.Rank == 3 ? White : FLinearColor(.56f, .60f, .65f), false); }
		// 标题、图例
		P.Box(0, 0, 430, 134, Back.CopyWithNewOpacity(.72f)); P.Text(TEXT("地图"), 40, 50, 32, White); P.Text(M->Net() && M->Net()->Roads.IsValidIndex(M->RoadNow()) ? TEXT("当前位置   ") + M->Net()->Roads[M->RoadNow()].Name : FString(TEXT("重庆 · 李子坝")), 42, 98, 15, Cyan);
		{ float X = 40; const float Y = H - 92; P.Box(0, H - 116, W, 116, Back.CopyWithNewOpacity(.78f)); FSAMark A; auto Lg = [&](const TCHAR* T) { Icon(P, A, { X + 9, Y }, 9, false); P.Flush(); if (A.Kind == FSAMark::Start) P.Text(TEXT("1"), X + 9, Y, 10, Back, .5f); X += P.Text(T, X + 26, Y, 13, Grey) + 54; }; A.Kind = FSAMark::Spot; Lg(TEXT("停着的车")); A.bOn = false; Lg(TEXT("车已开走，稍后补上")); A.bOn = true; A.Kind = FSAMark::Left; Lg(TEXT("你留下的车")); A.Kind = FSAMark::Start; Lg(TEXT("路线起点")); A.Kind = FSAMark::Act; static const TCHAR* An[] = { TEXT("测速"), TEXT("漂移区"), TEXT("飞跃"), TEXT("灯笼") }; if (FSASettings::Get().bStreet) for (int32 I = 0; I < 4; ++I) { A.Act2 = I; Lg(An[I]); } P.Line({ { X, Y }, { X + 34, Y } }, 6, LoopC); P.Flush(); X += P.Text(TEXT("李子坝环线（单行）"), X + 44, Y, 13, Grey) + 74; P.Line({ { X, Y }, { X + 34, Y } }, 2.4f, RailC); P.Flush(); X += P.Text(TEXT("轻轨 2 号线"), X + 44, Y, 13, Grey) + 74;
			float Sc = 50; for (float Q : { 100.f, 200.f, 500.f, 1000.f }) if (Q * K < 190) Sc = Q; P.Box(W - 40 - Sc * K, Y + 8, Sc * K, 3, White); P.Text(FString::Printf(TEXT("%.0f 米"), Sc), W - 40, Y - 7, 12, Grey, 1); }
		if (Sel) PaintCard(P, W, bDest); else { Btn = FBox2f(ForceInit); Hops.Reset(); } if (FPlatformTime::Seconds() - TipT < 1.6) P.Text(Tip, W * .5f, H * .5f + 48, 18, Amber, .5f, true);
		Foot(P, H); return P.L;
	}
	void PaintCard(FInk& P, float W, bool bDest) const
	{
		const float X = W - 436, Y = 40, Cw = 396; const auto& R = bDest ? M->Path() : Pre; P.Box(X, Y, Cw, 236 + 56 * Sel->Rts.Num(), Back.CopyWithNewOpacity(.88f)); P.Box(X, Y, 4, 48, Pink); P.Text(Sel->Name, X + 24, Y + 34, Sel->Name.Len() > 16 ? 17 : 21, White); P.Text(Sel->Sub, X + 24, Y + 72, 14, Cyan);
		if (R) { P.Text(Dist(R->Length), X + 24, Y + 118, 24, White); P.Text(TEXT("行车距离"), X + Cw - 24, Y + 120, 14, Grey, 1); if (R->bUTurn) P.Text(TEXT("途中需要掉头"), X + 24, Y + 150, 13, Amber); } else P.Text(bJob ? TEXT("正在计算路线") : TEXT("没有通往这里的路"), X + 24, Y + 118, 16, Grey);
		const float By = Y + 172; P.Box(X + 24, By, Cw - 48, 46, bDest ? FLinearColor(1, 1, 1, .14f) : Pink.CopyWithNewOpacity(.85f)); P.Text(bDest ? TEXT("取消目的地") : Sel->Kind == FSAMark::Start ? TEXT("导航到此") : TEXT("设为目的地"), X + Cw * .5f, By + 23, 17, White, .5f); Btn = FBox2f(FVector2f(X + 24, By), FVector2f(X + Cw - 24, By + 46)); Hops.Reset();
		for (int32 I = 0; I < Sel->Rts.Num(); ++I) { const float Hy = By + 56 * (I + 1); P.Box(X + 24, Hy, Cw - 48, 46, FLinearColor(1, 1, 1, .14f)); P.Text(Sel->Rts.Num() > 1 ? TEXT("直接前往  ") + Sel->Rts[I].Value : FString(TEXT("直接前往")), X + Cw * .5f, Hy + 23, 17, White, .5f); const FString Kn = bPad ? (I ? TEXT("RS") : TEXT("LS")) : (I ? TEXT("H") : TEXT("G")); P.Text(Kn, X + Cw - 38, Hy + 23, 13, Grey, 1); Hops.Add(FBox2f(FVector2f(X + 24, Hy), FVector2f(X + Cw - 24, Hy + 46))); }
	}
	void Foot(FInk& P, float H) const
	{
		const FString Mk = FSASettings::Get().K(ESAKey::Map).GetDisplayName(false).ToString() + TEXT(" / Esc"); const TArray<FString> Q = bPad ? TArray<FString>{ TEXT("左摇杆"), TEXT("移动"), TEXT("LT RT"), TEXT("缩放"), TEXT("LB RB"), TEXT("换标记"), TEXT("A"), TEXT("设为目的地"), TEXT("X"), TEXT("取消导航"), TEXT("Y"), TEXT("我的位置 / 全图"), TEXT("B"), TEXT("关闭") } : TArray<FString>{ TEXT("方向键 / 拖动"), TEXT("移动"), TEXT("+ − / 滚轮"), TEXT("缩放"), TEXT("Tab"), TEXT("换标记"), TEXT("回车 / 点击"), TEXT("设为目的地"), TEXT("退格"), TEXT("取消导航"), TEXT("F"), TEXT("我的位置 / 全图"), Mk, TEXT("关闭") };
		float X = 40; const float Y = H - 40; for (int32 I = 0; I + 1 < Q.Num(); I += 2) { const float Kw = P.Size(Q[I], 14).X + 18; P.Box(X, Y - 15, Kw, 30, FLinearColor(1, 1, 1, .14f)); P.Text(Q[I], X + 9, Y, 14, White); X += Kw + 9; X += P.Text(Q[I + 1], X, Y, 14, Grey) + 26; }
	}
};

// ---------------------------------------------------------------- 子系统

bool USAMap::ShouldCreateSubsystem(UObject* Outer) const { return !IsRunningCommandlet() && !FParse::Param(FCommandLine::Get(), TEXT("SANoMap")) && Super::ShouldCreateSubsystem(Outer); }
ASAGameMode* USAMap::Game() const { return GetWorld() ? GetWorld()->GetAuthGameMode<ASAGameMode>() : nullptr; }
APlayerController* USAMap::Player() const { return GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr; }
ASACar* USAMap::Car() const { const ASAGameMode* G = Game(); return G ? G->Car.Get() : nullptr; }

void USAMap::OnWorldBeginPlay(UWorld& W)
{
	Super::OnWorldBeginPlay(W); if (!Game()) return; Graph = MakeShared<FSANet, ESPMode::ThreadSafe>(); const bool a = Graph->Load(), b = Bg.Load(); if (!a || !b) { UE_LOG(LogTemp, Error, TEXT("SA_MAP 读取失败 roadnet.bin %d map.bin %d，请运行 stage3/scripts/make_map.py"), a, b); Graph.Reset(); return; }
	UE_LOG(LogTemp, Display, TEXT("SA_MAP 状态点 %d 连线 %d 图形 %d 常驻 %.2f MB"), Graph->Num(), Graph->Links.Num(), Bg.Shapes.Num(), (Graph->Bytes() + Bg.Bytes()) / 1048576.0);
	static const TPair<int32, const TCHAR*> Rt[] = { { 1, TEXT("李子坝全环") }, { 3, TEXT("滨江短环") }, { 7, TEXT("两江跨越环") }, { 9, TEXT("朝天门两江环") }, { 10, TEXT("天际云廊环") } };
	for (const auto& R : Rt) if (FSARoute X; X.Load(FString::Printf(TEXT("route%d.bin"), R.Key))) { FSAStart& K = Rts.AddDefaulted_GetRef(); K.Name = R.Value; K.P = X.Pos[0]; K.Yaw = X.Dir(0).Rotation().Yaw; K.Route = R.Key; }
	FParse::Value(FCommandLine::Get(), TEXT("SAMapTest="), TestName); if (!FSlateApplication::IsInitialized()) return; Font = LoadObject<UFont>(nullptr, TEXT("/Engine/EngineFonts/Roboto.Roboto")); const TSharedRef<FKeys> P = MakeShared<FKeys>(); P->M = this; In = P; FSlateApplication::Get().RegisterInputPreProcessor(In, 0);   // 排在菜单之前，否则大地图里按 Esc 会先弹菜单
}
void USAMap::Deinitialize()
{
	if (PaintN) UE_LOG(LogTemp, Display, TEXT("SA_MAP 小地图绘制 %d 次 平均 %.3f 毫秒 最长 %.2f 毫秒"), PaintN, PaintMs / PaintN, PaintMax);
	if (bJob) Job.Wait(); if (UGameViewportClient* V = GetWorld() ? GetWorld()->GetGameViewport() : nullptr) { if (Mini) V->RemoveViewportWidgetContent(Mini.ToSharedRef()); if (Big) V->RemoveViewportWidgetContent(Big.ToSharedRef()); } if (Big) FSASettings::Get().bMenuOpen = false; Mini.Reset(); Big.Reset(); if (In && FSlateApplication::IsInitialized()) FSlateApplication::Get().UnregisterInputPreProcessor(In); In.Reset(); Super::Deinitialize();
}

bool USAMap::CanOpen() const { const ASAGameMode* G = Game(); return Graph && G && G->Car && !G->Car->bGarage && G->bPlaced && G->WarmAt <= 0 && !Attract(G) && !FSASettings::Get().bMenuOpen && !Big; }
bool USAMap::ShowMini() const
{
	const ASAGameMode* G = Game(); const APlayerController* PC = Player(); const FSASettings& S = FSASettings::Get(); return S.bHud && S.bMini && !S.bMenuOpen && !Big && Graph && Font && G && G->Car && G->bPlaced && G->WarmAt < 0 && !G->Car->bGarage && !Attract(G) && PC && PC->GetHUD() && PC->GetHUD()->bShowHUD && PC->GetViewTarget() == G->Car;
}
void USAMap::Open()
{
	APlayerController* PC = Player(); UGameViewportClient* V = GetWorld()->GetGameViewport(); if (!CanOpen() || !PC || !V) return; auto& C = Car()->Chassis->Cmd; C.KeySteer = C.KeyThrottle = C.KeyBrake = C.PadSteer = C.PadThrottle = C.PadBrake = 0; C.Shift = 0; PC->FlushPressedKeys();   // 与菜单同样的做法：恢复后不残留踏板
	bOldCursor = PC->ShouldShowMouseCursor(); FInputModeGameAndUI Im; Im.SetHideCursorDuringCapture(false); Im.SetLockMouseToViewportBehavior(EMouseLockMode::DoNotLock); PC->SetInputMode(Im); PC->SetShowMouseCursor(true); if (AHUD* H = PC->GetHUD()) { bOldHud = H->bShowHUD; H->bShowHUD = false; }
	PC->SetPause(true); FSASettings::Get().bMenuOpen = true; SAMapRace::Opened(SAMapRace::Sub<USARace>(GetWorld())); FMemory::Memzero(Axis); Refresh(); Big = SNew(SSABigMap, this); if (To) { Big->Sel = To; Big->bCross = false; } V->AddViewportWidgetContent(Big.ToSharedRef(), 90);
}
void USAMap::Close()
{
	if (!Big) return; if (UGameViewportClient* V = GetWorld()->GetGameViewport()) V->RemoveViewportWidgetContent(Big.ToSharedRef()); Big.Reset(); FSASettings::Get().bMenuOpen = false; if (APlayerController* PC = Player()) { PC->SetPause(false); PC->SetInputMode(FInputModeGameOnly()); PC->SetShowMouseCursor(bOldCursor); if (AHUD* H = PC->GetHUD()) H->bShowHUD = bOldHud; }
}
bool USAMap::OnKey(const FKey& K, bool bRepeat)
{
	if (const UGameViewportClient* V = GetWorld()->GetGameViewport(); V && V->ViewportConsole && V->ViewportConsole->ConsoleActive()) return false;
	if (Big) { if (bRepeat && !Held.Contains(K)) return true; Held.Add(K); const TSharedRef<SSABigMap> Keep = Big.ToSharedRef(); Keep->Key(K, bRepeat); return true; }
	if (bRepeat) return Held.Contains(K); Held.Remove(K); if ((K == FSASettings::Get().K(ESAKey::Map) || K == EKeys::Gamepad_Special_Left) && CanOpen()) { Held.Add(K); Open(); return true; } return false;
}
bool USAMap::OnKeyUp(const FKey& K) { return Held.Remove(K) > 0; }

/** 标记每 0.5 秒对一次实际状态 */
void USAMap::Refresh()
{
	Mk.Reset(); auto Full = [](const FString& Id) { const int32 I = FSACarSpec::Find(Id); if (I < 0) return Short(Id); FString N = FSACarSpec::All()[I].Name, A; for (const TCHAR* C : { TEXT("，"), TEXT("（"), TEXT("("), TEXT(" 6MT"), TEXT(" 5MT") }) if (N.Split(C, &A, nullptr)) N = A; return N.TrimStartAndEnd(); };
	if (const auto* S = SASpotsOf(GetWorld())) { const TArray<FSpot>& L = S->List(); for (int32 I = 0; I < L.Num(); ++I) { FSAMark& K = Mk.AddDefaulted_GetRef(); K.Kind = FSAMark::Spot; K.Id = I; K.P = L[I].P; K.Name = Full(L[I].Car); K.Tag = Short(L[I].Car); K.bOn = L[I].bPresent; K.Sub = (L[I].Name.IsEmpty() ? FString(TEXT("停车点")) : L[I].Name) + (K.bOn ? TEXT("  停在车位上") : TEXT("  车已开走，稍后补上")); } TArray<FVector> P; TArray<FString> C; S->Leftover(P, C); for (int32 I = 0; I < P.Num() && I < C.Num(); ++I) { FSAMark& K = Mk.AddDefaulted_GetRef(); K.Kind = FSAMark::Left; K.Id = I; K.P = P[I]; K.Name = Full(C[I]); K.Tag = Short(C[I]); K.Sub = TEXT("你留下的车，还能换回去"); } }
	if (const auto* St = USAStreet::Of(this); St && FSASettings::Get().bStreet)
	{
		const FSASave& Sv = FSASave::Get(); const auto& A = St->Acts(); for (int32 I = 0; I < A.Num(); ++I) { const float V = Sv.Mark(USAStreet::Key(A[I])); if (A[I].Kind == FSAAct::Item && V > 0) continue; FSAMark& K = Mk.AddDefaulted_GetRef(); K.Kind = FSAMark::Act; K.Act2 = A[I].Kind; K.Id = I; K.P = A[I].P; K.Name = A[I].Name; if (A[I].Kind != FSAAct::Item) K.Tag = A[I].Name; const FString Bt = V <= 0 ? FString(TEXT("还没有记录")) : A[I].Kind == FSAAct::Trap ? FString::Printf(TEXT("最佳 %.0f km/h"), V) : A[I].Kind == FSAAct::Drift ? FString::Printf(TEXT("最高 %.0f 分"), V) : FString::Printf(TEXT("最远 %.1f m"), V);
			K.Sub = A[I].Kind == FSAAct::Trap ? FString::Printf(TEXT("测速点  三星 %.0f km/h  "), A[I].Goal) + Bt : A[I].Kind == FSAAct::Drift ? FString::Printf(TEXT("漂移区  三星 %.0f 分  "), A[I].Goal) + Bt : A[I].Kind == FSAAct::Jump ? FString::Printf(TEXT("飞跃点  三星 %.0f m  "), A[I].Goal) + Bt : FString::Printf(TEXT("霓虹灯笼  已收集 %d / %d"), St->GotItems(), St->NumItems()); }
		for (const auto& X : St->Cops()) if (X.IsValid()) { FSAMark& K = Mk.AddDefaulted_GetRef(); K.Kind = FSAMark::Cop; K.P = X->GetActorLocation(); K.Name = TEXT("警车"); K.Sub = TEXT("正在追你"); }
	}
	{   // 路线起点：优先读比赛层，没有就用 route*.bin；相距 80 米内的并成一个标记（比赛层把 7 号线的光圈放在 3 号线后面 60 米）
		TArray<FSAStart> Q; if (SAMapRace::Starts(SAMapRace::Sub<USARace>(GetWorld()), Q)) Rts = MoveTemp(Q);
		const int32 B = Mk.Num(); for (int32 I = 0; I < Rts.Num(); ++I)
		{
			const FSAStart& X = Rts[I]; const FString Tg = FString::FromInt(X.Route > 0 ? X.Route : I + 1); FSAMark* K = nullptr; for (int32 J = B; J < Mk.Num() && !K; ++J) if (FVector::Dist2D(Mk[J].P, X.P) < 8000) K = &Mk[J];
			if (K) { K->Name += TEXT(" / ") + X.Name; K->Tag += TEXT("·") + Tg; K->Sub = TEXT("两条路线起点相邻"); } else { K = &Mk.AddDefaulted_GetRef(); K->Kind = FSAMark::Start; K->Id = X.Route > 0 ? X.Route : I + 1; K->P = X.P; K->Name = X.Name; K->Tag = Tg; K->Sub = TEXT("路线起点"); } K->Rts.Add({ I, X.Name });
		}
	}
	if (const ASACar* C = Car(); C && Graph) { TArray<FSANet::FNear> N; Graph->Near(C->GetActorLocation(), 1, 450, N); Rd = N.Num() && N[0].D < 2500 ? Graph->Lanes[Graph->LaneOf[N[0].I]].Road : -1; }
}

/** 前往路线起点：有比赛层就交给它；没有就换成那条路线，摆到起点线前的发车位（与开局同一位置），成绩清零 */
bool USAMap::DoJump(int32 I)
{
	ASAGameMode* G = Game(); if (!G || !G->Car || G->Car->bGarage || !Rts.IsValidIndex(I)) return false; const FSAStart X = Rts[I]; Close(); if (To && To->Kind == FSAMark::Start && FVector::Dist2D(To->P, X.P) < 8000) Cancel(); bool b = SAMapRace::GoTo(SAMapRace::Sub<USARace>(GetWorld()), X.Route);
	if (!b) { FSARoute R; if (!R.Load(FString::Printf(TEXT("route%d.bin"), X.Route))) return false; const FSARoute Old = G->Route; const int32 A = G->Idx, B = G->Safe; G->Route = R; G->Idx = G->Safe = (R.Num() - 14) % R.Num(); b = G->Place(G->Idx); if (!b) { G->Route = Old; G->Idx = A; G->Safe = B; } else { G->LapStart = -1; G->Lap = G->NextCP = 0; G->LastLap = G->BestLap = G->SecDelta = 0; G->Sec.Reset(); G->BestSec.Reset(); G->bLapDirty = false; } }
	if (To) Go(FSAMark(*To)); UE_LOG(LogTemp, Display, TEXT("SA_NAV 直接前往 %s %s"), *X.Name, b ? TEXT("成功") : TEXT("失败")); return b;
}
/** 比赛进行中的赛道与检查点；赛道变了才重建折线 */
void USAMap::Race()
{
	const ASAGameMode* G = Game(); auto V = SAMapRace::Now(SAMapRace::Sub<USARace>(GetWorld()), G); bRace = V.bOn; if (!bRace || !V.Road) { Loop.Reset(); Cps.Reset(); return; } Cps = MoveTemp(V.CP); CpN = V.Next; const TArray<FVector>& Q = V.Road->Pos; const FVector Id = Q[0] + Q[Q.Num() / 3] * 3 + FVector(Q.Num(), 0, 0); if (Loop && Id == LoopK) return;
	LoopK = Id; Loop = MakeShared<FSAPath>(); float S = 0; for (int32 I = 0; I <= Q.Num(); ++I) { const FVector& P = Q[I % Q.Num()]; if (I) S += FVector::Dist(P, Q[I - 1]); Loop->P.Add(P); Loop->S.Add(S); } Loop->Length = S;
}

void USAMap::Go(const FSAMark& M) { To = M; Way.Reset(); At = 0; DoneT = -100; if (bJob) bAgain = true; else Plan(); UE_LOG(LogTemp, Display, TEXT("SA_NAV 目的地 %s (%.0f, %.0f, %.0f)"), *M.Name, M.P.X / 100, -M.P.Y / 100, M.P.Z / 100); }
void USAMap::Cancel() { To.Reset(); Way.Reset(); At = 0; OffT = -1; BackT = 0; bAgain = false; }
void USAMap::Plan()
{
	const ASACar* C = Car(); if (!C || !Graph || !To || bJob) return; bJob = true; bAgain = false; PlanT = FPlatformTime::Seconds(); const FVector A = C->GetActorLocation(), B = To->P; float Yw = C->GetActorRotation().Yaw; if (C->Kmh() < -8) Yw += 180;
	Job = UE::Tasks::Launch(UE_SOURCE_LOCATION, [N = Graph, A, B, Yw] { return N->Find(A, Yw, B); });
}
/** 沿路径推进；离开路径或反着开就重算；到了就结束 */
void USAMap::Track(float Dt)
{
	const ASACar* C = Car(); if (!C || !Graph) return; const double T = FPlatformTime::Seconds();
	if (bJob && Job.IsCompleted())
	{
		bJob = false; auto X = Job.GetResult(); if (bAgain) { Plan(); return; } if (To) { Way = X; At = 0; Seg = 0; bWrong = false; Slack = 1e9f; BackT = 0; if (OffT >= 0) { LastReplan = T - OffT; ++Replans; UE_LOG(LogTemp, Display, TEXT("SA_NAV 偏航重算 用时 %.3f 秒 其中算路 %.1f 毫秒"), LastReplan, X ? X->Ms : 0); } OffT = -1; if (!X) { DoneName = TEXT("没有通往这里的路"); To.Reset(); } }
	}
	if (!To || bRace || GetWorld()->IsPaused()) return; const FVector P = C->GetActorLocation(); const bool bEnd = Way && !bJob && At > Way->Length - 600 && FVector::Dist2D(P, Way->P.Last()) < 800;   // 车位在断头路尽头时，车能开到的最后一点离车位不止 18 米，走完路径也算到
	if (bEnd || (FVector::Dist2D(P, To->P) < 1800 && FMath::Abs(P.Z - To->P.Z) < 500)) { DoneName = To->Name; DoneT = T; UE_LOG(LogTemp, Display, TEXT("SA_NAV 到达 %s 距离 %.1f 米"), *To->Name, FVector::Dist2D(P, To->P) / 100); Cancel(); return; } if (!Way || bJob) return;
	float Best = 1e18f; int32 J = Seg; const FSAPath& W = *Way; for (int32 K = Seg; K >= 0 && W.S[Seg] - W.S[K] < 4000; --K) J = K; for (int32 K = J; K + 1 < W.P.Num() && W.S[K] - W.S[Seg] < 12000; ++K) { const FVector A = W.P[K], E = W.P[K + 1] - A; const float Q = FMath::Clamp(((P - A) | E) / FMath::Max(E.SizeSquared(), 1.), 0., 1.); const FVector R = P - A - E * Q; const float D = R.X * R.X + R.Y * R.Y + 4 * R.Z * R.Z; if (D < Best) { Best = D; J = K; At = W.S[K] + Q * E.Size(); } } Seg = J;
	const float D = FMath::Sqrt(Best); Slack = FMath::Min(Slack, D); const FVector F = (W.P[Seg + 1] - W.P[Seg]).GetSafeNormal(); bWrong = (C->GetActorForwardVector() | F) < (bWrong ? .1f : -.3f); BackT = (C->GetVelocity() | F) < -250 ? BackT + Dt : 0; const bool bOff = D > FMath::Max(1400.f, Slack + 1200); if (bOff || BackT > 1.2f) { OffT = T; BackT = 0; Plan(); }
}

void USAMap::Tick(float Dt)
{
	Super::Tick(Dt); const ASAGameMode* G = Game(); if (!Graph || !G || !G->Car || !G->bPlaced) return; const float Rt = FMath::Min(FApp::GetDeltaTime(), .1);
	if (!Mini && In && Font) if (UGameViewportClient* V = GetWorld()->GetGameViewport()) { Mini = SNew(SSAMini, this); V->AddViewportWidgetContent(Mini.ToSharedRef(), 5); }
	if ((MkT -= Rt) < 0) { MkT = .5f; Refresh(); } Race(); Track(Dt); if (Big) Big->Step(Rt); if (Hop >= 0) { const int32 I = Hop; Hop = -1; DoJump(I); } if (!TestName.IsEmpty()) Test(Dt);
}

#include "SAMapTest.inl"
