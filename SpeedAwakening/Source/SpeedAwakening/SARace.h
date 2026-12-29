#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Subsystems/WorldSubsystem.h"
#include "SAChassis.h"
#include "SADriver.h"
#include "SASave.h"
#include "SAWorldBuilder.h"
#include "SARace.generated.h"

class ASACar; class ASACity; class ASAGameMode; class UProceduralMeshComponent; class UMaterialInstanceDynamic; class UStaticMeshComponent; class SSARacePage;

/** 路线的固定资料 */
struct FSARouteInfo { int32 Id; const TCHAR *Name, *Feature; static const TArray<FSARouteInfo>& All(); static const FSARouteInfo& Of(int32 Id); };
/** 路线起点（起点光圈的位置）。引擎坐标，厘米，Yaw 为引擎角度 */
struct FStart { int32 Route = 0; FString Name; FVector P = FVector::ZeroVector; float Yaw = 0; };
/** 车名去掉括号里的说明 */
FString SARaceShort(const FString& CarId); FString SACarTag(const FString& Id);   // 后者是地图上用的短名
/** 对手：一辆真车加一个驾驶员。Prog 与玩家的里程同一把尺（路线点数，起跑前为负） */
struct FSAFoe { TWeakObjectPtr<ASACar> Car; FSADriver D; FString Id, Name; int32 Prog = 0, Resets = 0; double T = 0; float Stuck = 0; };
/** 走查，见 SARaceTest.cpp */
struct FSARaceTest { static void Tick(class USARace& R, float Dt); };
/** 检查点：过 C、法向 D 的一段门面，R 为右向；半宽 Hw。最后一个是终点线 */
struct FSAGate { int32 I = 0; FVector C, D, R; float Hw = 600, WL = 600, WR = 600, Top = 520; };

/** 画面：检查点光门、起点光圈、弯前地面箭头、幽灵车。全部无碰撞、不投影、不受光 */
UCLASS()
class ASARaceFx : public AActor
{
	GENERATED_BODY()
public:
	ASARaceFx(); struct FMeshB { TArray<FVector> V, N; TArray<int32> F; TArray<FVector2D> U; TArray<FColor> C; };
	void Course(const FSARoute& R, const TArray<FSAGate>& G); void Gates(int32 Next, float Dt); void Clear(); bool Ring(int32 I, const FStart& S); void Rings(int32 Near, float Dt); void GhostCar(const FString& Id); void GhostAt(const FTransform* T, const FVector& Me);
	void Pass(int32 I) { if (Fade.IsValidIndex(I)) Fade[I] = 1; } int32 NumRings() const { return RingC.Num(); } bool GhostShown() const; FString GateInfo(int32 I) const;
private:
	UProceduralMeshComponent* Make(const FMeshB& M, const FVector& O, UMaterialInstanceDynamic*& Mid, float Cull); bool Ground(const FVector& P, float Up, float Dn, float& Z) const;
	UPROPERTY() TArray<TObjectPtr<UProceduralMeshComponent>> GateC; UPROPERTY() TArray<TObjectPtr<UMaterialInstanceDynamic>> GateM; UPROPERTY() TMap<int32, TObjectPtr<UProceduralMeshComponent>> RingC; UPROPERTY() TMap<int32, TObjectPtr<UMaterialInstanceDynamic>> RingM; UPROPERTY() TObjectPtr<UProceduralMeshComponent> Arrow; UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> ArrowM; TArray<float> Fade, Amt; float RingA = 0;
	UPROPERTY() TObjectPtr<UStaticMeshComponent> Ghost; UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> GhostM;
};

/** 比赛层：选路线、就位、倒数、检查点与分段、冲线结算、重来与放弃、幽灵车、存档、首次引导。
 *  自动测试参数（-SAAuto 等）下不创建，旧流程原样；走查 -SARaceTest[=flow|cal|shots|save]。
 *
 *  给其他模块的接口：
 *  - Starts()：五个起点；GoTo(r)：黑幕过渡后把车放到该起点光圈里；Begin(r)：直接开赛；Select(r)：设为当前赛事（菜单默认项，光圈加亮，不动车）。
 *  - bRacing：就位到离开结算页之间为真。为真时不能换乘、不能进车库；重置必须回到赛道——ASAGameMode::ResetCar 开头先调 OnReset()，返回 true 就表示已处理，漫游的重置逻辑不要再走。
 *  - Gates()、NextGate()：本局全部检查点（按通过顺序，最后一个是终点线）与下一个要过的下标，地图读它们；只在 bRacing 时有意义。
 *  - 片头（bAttract）或视角锁（bViewLock）期间不接受 GoTo/Begin/OpenPage，不画比赛界面；比赛中返回片头等于放弃本局。
 *  - TipDone(i)：引导第 i 步已做到（0 方向盘 1 手刹漂移 2 视角与重置 3 地图与换车）。 */
UCLASS()
class USARace : public UTickableWorldSubsystem
{
	GENERATED_BODY()
public:
	static USARace* Of(const UObject* W); static bool Wanted();
	/** 开局路线：-SARoute；没给就用存档里最近一次的，再没有就是 1 */
	static int32 BootRoute();
	const TArray<FStart>& Starts() const { return StartL; } void GoTo(int32 R); void Begin(int32 R); void Select(int32 R); void Restart() { Begin(Cur); } void Abort(); void Leave();
	bool bRacing = false; int32 Current() const { return Cur; } const TArray<FSAGate>& Gates() const { return G; } int32 NextGate() const { return Next; } int32 Selected() const { return Sel; }
	/** 比赛中的重置：放回本局最后的安全位置，不越过下一个检查点，时间照走。返回 false 表示不在比赛，走漫游的重置 */
	bool OnReset(); bool Resume(); void TipDone(int32 I); bool NoGarage();

	// ---- 供界面读取
	enum class EPhase : uint8 { Roam, Prep, Grid, Run, Done }; EPhase Phase() const { return Ph; } double Time() const { return Ph == EPhase::Run ? FMath::Max(Clock, 0.) : Fin.T; }
	struct FRank { int32 Who = 0; FString Name, Car; float T = 0; int32 Left = 0, Pts = 0; };   // Who：0 是玩家，1 起是对手；Left：玩家冲线时还差多少米
	struct FResult { int32 Mode = 0, Place = 0; float Drift = 0, DriftOld = 0; TArray<FRank> Rank; bool bValid = false, bNew = false; int32 Route = 0, Missed = 0, Resets = 0; FString Car; float T = 0, Sec[3] = {}; FSABest Old; uint8 Medal = 0; }; const FResult& Result() const { return Fin; }
	/** 目标时间（秒）：金银铜。按车的档次取自 Content/Data/race.txt */
	const float* Target(int32 R, int32 Class) const { const auto* X = Tgt.Find(R * 8 + Class); return X ? X->GetData() : nullptr; } int32 ClassOf(const FString& Car) const { const int32* X = Cls.Find(Car); return X ? *X : 2; } static const TCHAR* ClassName(int32 C) { return C == 0 ? TEXT("A 档") : C == 1 ? TEXT("B 档") : C == 2 ? TEXT("C 档") : TEXT("D 档"); }
	const TArray<FString>* Recommend(int32 R) const { return Rec.Find(R); } const FSARoute* Data(int32 R) const { const auto* X = Rts.Find(R); return X ? X->Get() : nullptr; } FString CarId() const; FString Status() const;
	/** 比法：0 计时 1 对手 2 漂移。锦标赛 = 五条路线各跑一场对手赛，按名次积分 */
	int32 Mode = 0; bool bCup = false; int32 CupI = 0, CupPt[4] = {}; TArray<FSAFoe> Foes; static const TCHAR* ModeName(int32 M) { static const TCHAR* N[] = { TEXT("计时赛"), TEXT("对手赛"), TEXT("漂移赛"), TEXT("锦标赛") }; return N[FMath::Clamp(M, 0, 3)]; }
	void BeginAs(int32 Md, int32 R); void CupNext(); int32 Place() const; TArray<FString> Field(int32 R, bool bSame) const; static const TCHAR* FoeName(int32 I) { static const TCHAR* N[] = { TEXT("老坎"), TEXT("夜鸦"), TEXT("阿棒") }; return N[I % 3]; } /** 漂移赛目标分：K 0 金 1 银 2 铜。标定：测试驾驶员连着漂 20 s 约 2300 分，折合每公里 5500 */ float DriftGoal(int32 R, int32 K) const { static const float G0[] = { 2000, 1000, 400 }; const FSARoute* X = Data(R); return X ? FMath::RoundToFloat(G0[K] * X->Length / 1e5f / 100) * 100 : 0; }
	void Hud(class UCanvas* C, class UFont* F, float U); void OpenPage(bool bResult = false); void ClosePage(); bool PageOpen() const { return Page.IsValid(); } bool OnKey(const FKey& K, bool bRepeat); bool OnKeyUp(const FKey& K) { return Held.Remove(K) > 0; }
	static FString Clk(double T, bool bSign = false);
	UPROPERTY() TObjectPtr<class UFont> Font; ASAGameMode* Game() const; APlayerController* Player() const;

	virtual bool ShouldCreateSubsystem(UObject* Outer) const override; virtual void OnWorldBeginPlay(UWorld& W) override; virtual void Deinitialize() override; virtual void Tick(float Dt) override; virtual bool IsTickableWhenPaused() const override { return true; } virtual TStatId GetStatId() const override { RETURN_QUICK_DECLARE_CYCLE_STAT(USARace, STATGROUP_Tickables); }
protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type T) const override { return T == EWorldType::Game; }
private:
	friend struct FSARaceTest; friend class SSARacePage;
	bool Grid(int32 I, FTransform& T, int32& At) const; void SpawnFoes(); void ClearFoes(); void FoeTick(float Dt); void Score(double T);
	bool Title() const; void LoadData(); void Prep(float Dt); void Course(); void Drain(); void Sample(const struct FSATape::FS& S); void Cross(int32 G, double T); void Finish(double T); void RunTick(float Dt); void Roam(float Dt); void Tips(float Dt); void Keep(float Dt); void Beep(bool bGo); void Say(const FString& S, const FLinearColor& C, float Sec = 2.5f);
	EPhase Ph = EPhase::Roam; int32 Cur = 1, Sel = 1, Ask = 0; bool bAskRace = false; int32 Step = 0; float Veil = 0; double PrepT0 = 0, FadeT = 0; TArray<FStart> StartL; TMap<int32, TSharedPtr<FSARoute>> Rts; TMap<int32, TArray<float>> Tgt; TMap<FString, int32> Cls; TMap<int32, TArray<FString>> Rec;
	TArray<FSAGate> G; int32 SecG[2] = {}; int32 Next = 0, Last = 0, Prog = 0, Miss = 0; TSet<int32> Skipped; bool bWarn = false; double Clock = 0, StepDt = 0; int64 StartN = 0, LastN = 0; bool bHave = false; FVector PrevP; float WrongT = 0, OffT = 0, DoneT = 0, Vis = 0; FResult Fin; TArray<float> Cum;
	TSharedPtr<FSAGhost> Rival; FSAGhost Rec0; FSATape::FS Prev; UPROPERTY() TObjectPtr<ASARaceFx> Fx; TWeakObjectPtr<ASACity> City; TWeakObjectPtr<ASACar> Bound;
	FString Msg; FLinearColor MsgC; double MsgT = -100, MsgL = 0; FString Split; bool bSplitUp = false; double SplitT = -100; int32 Beat = 9, InRing = -1; float Still = 0, SaveT = 0, LastT = 0, ScanT = 0; double Wall = 0;
	int32 Tip = -1; float TipT = 0, TipRest = 3; uint8 TipS = 0; double TipOk = -100; FRotator TipCam; int32 Resets0 = 0, TipN0 = 0; uint8 TipSkip = 0; int32 RstAt = 0, RstN = 0; bool bVeil = false; static const TCHAR* ViewHint(); TSharedPtr<SSARacePage> Page; TSharedPtr<class IInputProcessor> In; TSet<FKey> Held; bool bOldCursor = false, bOldHud = true; UPROPERTY() TObjectPtr<class USoundWaveProcedural> Snd;
};
