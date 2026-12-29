#pragma once
// 地图与比赛层（代号 M 的 USARace，SARace.h）之间唯一的接口，只被 SAMap.cpp 包含。SARace.h 并进来后自动启用，没有时地图自己读 route*.bin。
// 用到：Starts()、GoTo(路线号)（内部会先 Select 设为当前赛事，黑幕过渡后放到起点光圈）、bRacing、Current()、Data(路线号)、TipDone(3)。
// 检查点要 M 公开两个只读函数：const TArray<FSAGate>& Gates() const { return G; }  int32 NextGate() const { return Next; }；没有时小地图照画赛道，但不画检查点。
#include "SAGameMode.h"
#include "SAMap.h"
#if __has_include("SARace.h")
#include "SARace.h"
#else
class USARace;
#endif

namespace SAMapRace
{
	/** 进行中的比赛：检查点按通过顺序排，Next 为下一个 */
	struct FView { bool bOn = false; const FSARoute* Road = nullptr; TArray<FVector> CP; int32 Next = 0; };

	template <class T, class W> T* Sub(const W* Wd) { if constexpr (requires { sizeof(T); }) return Wd->template GetSubsystem<T>(); else return nullptr; }
	template <class T> bool Starts(const T* R, TArray<FSAStart>& O)
	{
		if constexpr (requires { R->Starts(); }) { if (R) for (const auto& X : R->Starts()) { FSAStart& Q = O.AddDefaulted_GetRef(); Q.Name = X.Name; Q.P = X.P; Q.Yaw = X.Yaw; Q.Route = X.Route; } } return O.Num() > 0;
	}
	template <class T> bool GoTo(T* R, int32 Route) { if constexpr (requires { R->GoTo(Route); }) { if (!R) return false; R->GoTo(Route); return true; } else return false; }
	/** 引导第 4 步“地图与换车”：打开过大地图就算做到 */
	template <class T> void Opened(T* R) { if constexpr (requires { R->TipDone(3); }) if (R) R->TipDone(3); }
	/** -SAMapRace：没有比赛层时用当前路线的 24 个检查点假装在比赛，只供走查截图 */
	template <class T> FView Now(const T* R, const ASAGameMode* G)
	{
		FView V; if (!G || !G->Route.Num()) return V; V.Road = &G->Route; static const bool bFake = FParse::Param(FCommandLine::Get(), TEXT("SAMapRace"));
		if constexpr (requires { R->bRacing; R->Data(R->Current()); }) if (R && R->bRacing) { V.bOn = true; if (const FSARoute* X = R->Data(R->Current())) V.Road = X; if constexpr (requires { R->Gates(); R->NextGate(); }) { for (const auto& X : R->Gates()) V.CP.Add(X.C); V.Next = R->NextGate(); } return V; }
		if (bFake) { V.bOn = true; const int32 N = G->Route.Num(); for (int32 I = 0; I < 24; ++I) V.CP.Add(G->Route.Pos[I * N / 24]); V.Next = G->LapStart < 0 ? 0 : G->NextCP % 24; } return V;
	}
}
