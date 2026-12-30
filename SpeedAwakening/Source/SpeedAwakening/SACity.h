#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "SAStream.h"
#include "SACity.generated.h"

/** 碰撞与画面分开：C_W_side3 是 W_side3 的碰撞面（split_col.py）。按名字判断路面种类时一律用画面的名字 */
inline FString SASurfName(const FString& N) { return N.StartsWith(TEXT("C_W_")) || N.StartsWith(TEXT("C_S_")) || N.StartsWith(TEXT("C_L_")) ? N.Mid(2) : N; }

/** 正在打滑的车流后轮：接地点、车速、滑移量 0~1、固定编号 */
struct FSlip{FVector P[2]; FVector V; float Slip; int32 Id;};
/** 编辑器工具：把 city_mesh.bin（SAM1）烘焙成静态网格资产。 */
UCLASS()
class USACityLib : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()
public:
	UFUNCTION(BlueprintCallable, Category = "城市") static int32 BakeMeshes(const FString& File, const FString& PackageDir, const FString& MaterialDir);
	/** 预览用：立即构建城市（编辑器截图） */
};

UENUM() enum class ESATime : uint8 { Day, Dusk, Night };

/** 李子坝城市场景：加载静态网格与实例摆放；昼夜、路灯灯池、轻轨运行。 */
UCLASS()
class ASACity : public AActor
{
	GENERATED_BODY()
public:
	ASACity();
	virtual void BeginPlay() override;
	virtual void Tick(float Dt) override;
	/** 三档：白天 14 时、黄昏 18 时、夜晚 22 时 */
	void SetTime(ESATime T);
	/** 镜头离开玩家车时（片头等）每帧报一次关注点，精度与载入以它和车为中心；停报 2 秒后失效 */
	void Focus(const FVector& P) { FSAStream::Get().Focus(GetWorld(), P); }
	/** 连续时刻 0~24，可每帧调用（SASky.cpp） */
	/** 天气（SASky.cpp）：Rain 雨势 0~1，Wet 路面积水 0~1；抓地写进 USAChassis::RoadGrip，对所有车一致 */
	enum class ESky : uint8 { Dry, Rain, After }; ESky Sky = ESky::Dry; float Rain = 0, Wet = 0, Cover = 0; static const TCHAR* SkyName(ESky S); void Weather(float Dt);
	void SetHour(float H); float Hour = 14, LampF = 0; bool LampsOn() const { return bLamps; }
	/** Ready：P 周围 260 m 是否已换好全细节、夜间车型是否载完。bRush：黑场中加快换块。bKeepPop：片头昼夜反复轮转，升灯车型留着不释放 */
	bool Ready(const FVector& P) const; bool bRush = false, bKeepPop = false;
	/** 让 1 号线列车在 Sec 秒后进站停稳（片头机位对时用，只在黑场里调） */
	void TrainCue(float Sec) { Clock = 100.f + 38.f - 30.f - Sec; }
	FTransform TrainHead() const { return Cars.Num() > 5 && Cars[5] ? Cars[5]->GetComponentTransform() : FTransform::Identity; }   // 走查截图用：第一列的车头
	/** 收集 C 周围 R 厘米内的车流位置（测试驾驶员绕行用） */
	/** 附近的车流：位置与速度（警车绕行用） */
	void NearCars(const FVector& C, float R, TArray<TPair<FVector, FVector>>& Out) const { for (const FFleet& F : Fleets) if (F.bCar) for (int32 I = 0; I < F.T.Num(); ++I) if (!F.M[I].bGone && FVector::DistSquared(F.T[I].GetLocation(), C) < R * R) Out.Emplace(F.T[I].GetLocation(), F.T[I].GetUnitAxis(EAxis::X) * F.M[I].V); }
	void NearCars(const FVector& C, float R, TArray<FVector>& Out) const { for (const FFleet& F : Fleets) if (F.bCar) for (const FTransform& X : F.T) if (FVector::DistSquared(X.GetLocation(), C) < R * R) Out.Add(X.GetLocation()); }
	/** 声音用：C 周围 R 厘米内的车流（位置、速度、滑动 0~1、是否大车）；最近一节轻轨的位置与速度。只读 */
	struct FHeard { int32 Id; FVector P, V; float Slip = 0; bool bBig = false; }; void Hear(const FVector& C, float R, TArray<FHeard>& Out) const; void HearNpc(const FVector& C, float R, TArray<FHeard>& Out) const; bool HearTrain(const FVector& C, FVector& P, FVector& V) const;
	UPROPERTY(EditAnywhere, Category = "城市") TObjectPtr<class UMaterialParameterCollection> Params;
	/** 从 A 到 B 半径 R 的球能走多远（0~1）：对照车流、停放车、街具、行人的外廓。静态建筑由引擎扫掠负责 */
	float Clear(const FVector& A, const FVector& B, float R) const; bool Inside(const FVector& P) const { return Clear(P + FVector(0, 0, .5f), P, 0) < 1 || bInsideHit; }
	/** 是否在画面锥体内（不算遮挡） */
	bool Seen(const FVector& P, float R) const; int32 Broken = 0, GuardBroken = 0, Cleaned = 0, Restored = 0; double Incident = -100; FString Stats() const;
	/** 比赛层：全细节走廊改到新路线（分帧，黑幕下用）；清空/恢复赛道上的车流 */
	void SetCorridor(const struct FSARoute& R); bool CorridorBusy() const { return CorBusy != 0; } void CloseRoad(const FSARoute* R); int32 Sweep(); int32 Mend();
	/** 让 QuietP 周围 QuietR 厘米内少有车：看不见的车流先收走，也不在这一带复原；看得见的照常开走 */
	FVector QuietP = FVector::ZeroVector, GhostP = FVector::ZeroVector; bool bGhost = false, bGhostStill = false; float QuietR = 0; int32 Hush();
	/** 女鬼周围的灯（RedP 周围 RedGoal 厘米内，不分高低：路灯、窗、店铺、招牌、灯串）：Flick 闪烁 → Dark 熄灭 → Crimson 变红。从中心向外扩散、收回，RedR 是此刻的半径；RedZ 1 原色全亮、0 全灭、-1 全红。车灯、公交与列车的灯不受影响 */
	enum ERedMode : uint8 { Flick, Dark, Crimson }; ERedMode RedMode = Flick; FVector RedP = FVector::ZeroVector; float RedGoal = 0, RedR = 0, RedZ = 1, FlickT = 0; bool bFlickOn = true; int32 FlickN = 0, RedLit = 0, OutLit = 0;
	void Haunt(const FVector& P, float R) { RedP = P; RedGoal = R; RedMode = Flick; RedZ = 1; FlickT = 0; bFlickOn = true; FlickN = 0; } void Redden(float Dt); UPROPERTY() TObjectPtr<class UMaterialParameterCollection> RedMpc;
	 int32 CorridorTiles() const { int32 N = 0; for (const auto& T : Tiles) N += T.Value.bCorridor; return N; }
	/** C 周围正在打滑的车流后轮，供轮胎烟、胎印与声音读取 */
	/** 测试用：在指定位置添一件街具（只有碰撞与断开逻辑，断开后才显示） */
	bool TestProp(const FString& Name, const FTransform& T);
	void SlipSources(const FVector& Near, float R, TArray<FSlip>& Out) const;
private:
	int32 CorBusy = 0; double CorT0 = 0; TSet<FIntPoint> CorWant; TArray<TPair<int32, TArray<int32>>> CorTodo; TArray<TWeakObjectPtr<class UPrimitiveComponent>> CorC, CorNew, CorOld; TSharedPtr<FStreamableHandle> CorH; TArray<bool> Closed; void TickCorridor();
	mutable bool bInsideHit = false; float SkyT = 0, CoverT = 0, CoverGoal = 0, RainPh = 0; int32 SkyPick = -1; UPROPERTY() TObjectPtr<class UProceduralMeshComponent> RainC; UPROPERTY() TObjectPtr<class UMaterialInstanceDynamic> RainM; void RainMesh(float Dt);
	// 街具与护栏：10 m 网格索引；State 只记“被撞坏”的，玩家走远后清空，一切复原
	struct FRef { int32 Part, Id; }; TMap<FIntPoint, TArray<FRef>> Grid; TMap<int32, const struct FSAPropSpec*> PropOf; TMap<int32, TArray<TPair<TWeakObjectPtr<class UInstancedStaticMeshComponent>, int32>>> WhereC;
	struct FGroup { FRef R; TArray<class ASAProp*> A; bool bBroken = false; float Idle = 0, Unseen = 0; FVector P; double At = 0; }; TArray<FGroup> PropG; UPROPERTY() TArray<TObjectPtr<class ASAProp>> Pool2; TMap<FIntPoint, FVector> GoneP;
	struct FGuard { TWeakObjectPtr<class UStaticMeshComponent> C, K; /* C 画面，K 碰撞 */ TArray<TArray<float>> Seg; TArray<uint8> Bad; /* 1 钢管立柱 2 底座 */ TArray<uint8> Hard; /* 1 撞不动 */ TWeakObjectPtr<class UProceduralMeshComponent> P; FVector At; }; TArray<FGuard> Guards;
	struct FDodge { FRef R; TWeakObjectPtr<class UInstancedStaticMeshComponent> C; FTransform A, B; float T = 0, Unseen = 0; }; TArray<FDodge> Dodges; TSet<FIntPoint> Hidden; TMap<FIntPoint, TArray<FIntPoint>> GuardGrid; TSet<int32> GuardBad; UPROPERTY() TMap<FString, TObjectPtr<class UStaticMesh>> PieceM; double NextBack = 0;
	void IndexProps(); void Track(int32 Part, const TArray<int32>& Ids, class UInstancedStaticMeshComponent* C); FGroup* WakeProp(const FRef& R); void SmashProp(FGroup& G); void Scare(const FRef& R, const FVector& From, const FVector& V);
	void Props(float Dt); void LoadGuards(const FString& File, const TMap<FString, class UStaticMeshComponent*>& Comp); void BreakGuard(int32 G, int32 S, uint8 Bits, class USAChassis* By); void RebuildGuard(int32 G); class ASAProp* FreeProp(); void HidePart(const FRef& R, bool bOut); FTransform RefT(const FRef& R) const; TSet<int32> LampOff; void Reap(float Dt); bool PropTest(float Dt);
	/** 分块精度：200 m 一格。走廊格（比赛模式下赛道 Corridor 米内）常驻全细节；其余格平时是合并的简化网格 Z_i_j，车靠近时换成全细节。远景始终可见，只是精度不同。 */
	struct FTile { TMap<int32, TArray<int32>> Near, Far; bool bCorridor = false, bNear = false; TArray<TWeakObjectPtr<class UPrimitiveComponent>> NearC, FarC; };
	struct FPart { TObjectPtr<class UStaticMesh> Mesh; FSATrs T; TArray<float> D; FString Name; };
	TMap<FIntPoint, FTile> Tiles; TArray<FPart> Parts; UPROPERTY() TArray<TObjectPtr<class UStaticMesh>> Keep; TArray<TPair<FIntPoint, int32>> Queue; float TileClock = 0; bool bRace = true;
	class UInstancedStaticMeshComponent* Spawn(int32 Part, const TArray<int32>& Ids); void BuildTiles(const TArray<uint8>& B); void TickTiles(float Dt);
	/** 与玩家或已受撞车辆即将接触的车，换成零件凸包刚体；玩家远离后归还车流 */
	struct FParked { int32 Part; TArray<int32> Ids; TWeakObjectPtr<class UInstancedStaticMeshComponent> C; TArray<uint8> Out; }; /* Out：1 换成刚体，2 撞坏后已清理 */ TArray<FParked> Parked; UPROPERTY() TArray<TObjectPtr<class ASATraffic>> Rigs; UPROPERTY() TObjectPtr<class UStaticMesh> BusD; /* 能凹陷的公交网格 */ void Swap(float Dt); class ASATraffic* FreeRig(); void Restyle(int32 K, int32 I);
	void Train(float Dt); void LoadMovers(const FString& File); void Move(float Dt); void Beams();
	struct FLoop { TArray<FVector> P; TArray<float> S, Vm; }; struct FMover { int32 Loop; float S, V; float V0 = 0, Off = 0; int32 LeadK = -1, LeadI = -1; uint8 Brk = 0; bool bOut = false, bGone = false; float Hold = 0;
		/* 驾驶员：Mood 性格，Act 0 平常 1 迟疑中 2 避让中 3 回正 4 绕开堵路的车；Goal 目标横移，RL/RR 左右可用余量，Rig 换成的刚体 */ int32 TailK = -1, TailI = -1; float Vt = 0, OffV = 0, Yaw = 0, Goal = 0, Wait = 0, ActT = 0, Quiet = 0, RL = 0, RR = 0, ProbeT = 0, Dz = 0, DzT = 0, Amp = 1; uint8 Mood = 0, Act = 0, Gen = 0; int8 Rig = -1;
		/* Style 0 普通 1 粗鲁 2 漂移 3 好胜 4 龟速；Lane 变道或超车想要的横移；Race 好胜者追赶剩余秒数；Beta 车身侧滑角（度，右为正）；Side 玩家上一刻在前(1)还是在后(-1) */ uint8 Style = 0; int8 Side = 0; uint8 Beside = 0; float Lane = 0, LaneT = 0, Race = 0, RaceT = 0, Beta = 0, SlipA = 0, Jam = 0; /* 路中障碍：等了多久、试过几次、正在绕 */ float ObsT = 0, Clr = 0; /* 绕完还要走多远 */ uint8 ObsN = 0, Obs = 0; /* 四轮贴地：相对路线姿态的高度、俯仰、侧倾修正 */ float Gz = 0, Gp = 0, Gr = 0; bool bG = false; }; struct FFleet { FString Name; TArray<float> Col; int32 CD = 3; TArray<FMover> M; TArray<FTransform> T, Prev; bool bCar = false, bReal = false; int32 PopK = -1; FString Id() const { return bReal ? Name.Mid(6) : FString(TEXT("bus")); } /* 车型编号；车流里不是真实车型的只有公交 */ };
	TArray<FLoop> Loops; TArray<FFleet> Fleets; UPROPERTY() TArray<TObjectPtr<class UInstancedStaticMeshComponent>> FleetC; uint32 MoveFrame = 0;
	UPROPERTY() TArray<TObjectPtr<class UStaticMeshComponent>> Cars;
	UPROPERTY() TArray<TObjectPtr<class USpotLightComponent>> Pool;
	UPROPERTY() TArray<TObjectPtr<class UStaticMesh>> PopM; TArray<FString> PopN; TSharedPtr<FStreamableHandle> PopH; bool bPop = false; void Pops(); UPROPERTY() TArray<TObjectPtr<class USpotLightComponent>> BeamL; TArray<FIntPoint> BeamAt;
	TArray<FVector> Lamps, Rail; TArray<float> RailS; float LampClock = 0, Clock = 0; bool bLamps = false;
	// 天空与灯光（SASky.cpp）
	TArray<TWeakObjectPtr<class ADirectionalLight>> Sun; TArray<TWeakObjectPtr<class ASkyLight>> SkyL; TArray<TWeakObjectPtr<class AExponentialHeightFog>> FogA; TArray<TWeakObjectPtr<class APostProcessVolume>> Post; FLinearColor FogV = FLinearColor(-1, -1, -1, 0); float FogFallV = 0.f; TArray<int32> PoolAt; bool DeepLamp(int32 I) const; void LightLamp(int32 I);
	static float TileDist(const FIntPoint& K, const FVector& P) { const float Dx = FMath::Max(FMath::Abs(P.X - (K.X - 49.5f) * 20000.f) - 10000.f, 0.f), Dy = FMath::Max(FMath::Abs(P.Y - (K.Y - 49.5f) * 20000.f) - 10000.f, 0.f); return FMath::Sqrt(Dx * Dx + Dy * Dy); }
};
