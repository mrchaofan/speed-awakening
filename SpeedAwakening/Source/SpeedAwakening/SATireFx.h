#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "SATireFx.generated.h"

/** NPC 滑移源接口（ASACity::SlipSources）合并后改为 1 */
#ifndef SA_NPC_SLIP
#define SA_NPC_SLIP 1
#endif

class USAChassis; class UInstancedStaticMeshComponent;

/** 胎烟与胎印。只读每个车轮的滑动功率与接地点，不看驱动形式；玩家、被撞后的车流刚体与 NPC 共用两个固定容量环形池。
 *  烟团一次写入，之后的漂移、膨胀、消散全在着色器里算；胎印是贴花网格，写进路面自身的底色与粗糙度，昼夜光照与路面一致。 */
UCLASS()
class ASATireFx : public AActor
{
	GENERATED_BODY()
public:
	static constexpr int32 MaxPuff = 768, MaxSeg = 3072, SegSpare = 512, MaxCar = 12, MaxNpc = 24, NP = 15, NS = 19;
	ASATireFx(); virtual void BeginPlay() override; virtual void Tick(float Dt) override;
	/** 玩家四轮累计起烟团数与胎印段数（FL FR RL RR），以及最近一帧滑动功率 kW */
	int32 Puffs[4] = {}, Segs[4] = {}; float PowerKw[4] = {}; int32 PuffUsed() const, SegUsed() const; int32 PuffDrop = 0; double CostMs = 0;
	void SetEnabled(bool b); void ClearAll();
private:
	/** 一条正在延伸的胎印 */
	struct FStrip { bool bOn = false, bR = false, bFirst = false; FVector A, R, T, Last; float IA = 0, U = 0, I = 0; int32 Slot = -1; };
	struct FWheelFx { FStrip S; double Heat = 0; float Pw = 0, Acc = 0; FVector P = FVector::ZeroVector; bool bP = false; };
	struct FCarFx { TWeakObjectPtr<USAChassis> C; int32 Npc = -1; FWheelFx W[4]; double Seen = -1; };
	struct FWheelIn { FVector P, N, Fwd, V, Spin; float Half = 10, Patch = 7, Power = 0; bool bOk = false; };
	FCarFx* Slot(TArray<FCarFx>& L, USAChassis* C, int32 Id); void Car(USAChassis* C, bool bPlayer, float Dt); void Npcs(float Dt); void Wheel(FWheelFx& X, const FWheelIn& I, float Dt, int32 Tag);
	void Strip(FStrip& S, const FVector& P, const FWheelIn& W, float I, int32 Tag); void PutSeg(FStrip& S, const FVector& B, const FVector& RB, float IB, int32 Tag); void Puff(const FVector& P, const FWheelIn& W, float I, int32 Tag); void Reap(); void Kill(int32 K);
	UPROPERTY() TObjectPtr<UInstancedStaticMeshComponent> Smoke; UPROPERTY() TObjectPtr<UInstancedStaticMeshComponent> Tread;
	TArray<double> PuffDie, SegDie; TArray<FVector> SegP; int32 PuffAt = 0, SegAt = 0, ReapAt = 0; TArray<FCarFx> Cars, Npc; FRandomStream Rnd{ 7575 }; double Now = 0; FVector Eye = FVector::ZeroVector; bool bOn = true;
	/** 验收：-SAFxTest 逐车逐项输出；带渲染时改为实景截图与帧时间对比 */
	bool Test(float Dt); bool Shots(float Dt); int32 St = -1, Cs = 0; float T = 0; FString Tm; double GapSum = 0, GapMax = 0; int32 GapN = 0, Cross = 0; bool bTest = false;
};
