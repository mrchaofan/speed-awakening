#pragma once
#include "CoreMinimal.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "PhysicsEngine/ConvexElem.h"
#include "Components/PrimitiveComponent.h"
#include "Containers/Queue.h"
#include <atomic>
#include "GameFramework/Actor.h"
#include "SAVehicleModel.h"
#include "SADriverInput.h"
#include "SAChassis.generated.h"

/** 逐物理步的行车记录，供比赛计时与幽灵车录制用。物理线程写、游戏线程读；平时关着，只计步数 */
/** 计时探针：一段代码超过 12 毫秒就记日志。只在带 -SASlow 时有输出 */
struct FSASlow { const TCHAR* N; double T; static bool On() { static const bool b = FParse::Param(FCommandLine::Get(), TEXT("SASlow")); return b; } FSASlow(const TCHAR* X) : N(X), T(On() ? FPlatformTime::Seconds() : 0) {} ~FSASlow() { if (T > 0) if (const double D = (FPlatformTime::Seconds() - T) * 1000; D > 12) UE_LOG(LogTemp, Display, TEXT("SA_SLOW %s %.0f ms"), N, D); } };
struct FSATape
{
	struct FS { int64 N; float Dt, Steer; FVector P; FQuat R; }; TQueue<FS, EQueueMode::Spsc> Q; std::atomic<bool> bOn{ false };
	std::atomic<int64> Step{ 0 }, Hold{ 0 };   // Hold：到这一步之前手刹一直锁住（倒数）
};

class UBodySetup; class UPhysicalMaterial; class UMaterialInstanceDynamic; class UInstancedStaticMeshComponent;

/** 一处凹陷：中心、影响半径、推入向量（厘米，车坐标）。凸包与材质用同一组参数。 */
struct FSADent { FVector P = FVector::ZeroVector, D = FVector::ZeroVector; float R = 0; };
struct FSAHull { FString Part; TArray<FVector> V; };

/** 车辆底盘：零件凸包组成的刚体 + SAVehicleModel 动力学 + 碰撞溃缩。玩家车与被撞的车流共用。 */
UCLASS()
class USAChassis : public UPrimitiveComponent
{
	GENERATED_BODY()
public:
	static constexpr int32 MaxDent = 10;
	USAChassis();
	virtual UBodySetup* GetBodySetup() override { return Body; }
	virtual FBoxSphereBounds CalcBounds(const FTransform& T) const override { return FBoxSphereBounds(Box.IsValid ? Box : FBox(FVector(-250, -100, 0), FVector(250, 100, 150))).TransformBy(T); }

	static const TArray<FSAHull>& Library(const FString& Id); static const sa::Spec& SpecOf(const FString& Id);
	/** Wear 为当前装车零件；空表示原厂全部零件 */
	void Setup(const FString& Id, const TSet<FString>& Wear); void Rebuild(); static void Preload(UWorld* W); static void CookHulls(UWorld* W, const TArray<struct FKConvexElem>& E, TArray<Chaos::FConvexPtr>& M); void Repair(); void DropPart(const FString& Part);
	/** 损伤随车走：换乘时整套搬到另一具底盘 */
	const TSet<FString>& Gone() const { return Lost; } void Damage(const TArray<FSADent>& D, const TMap<FString, float>& E, const TSet<FString>& L, float A, float HpF) { Dents = D; Energy = E; Lost = L; Absorbed = A; Hp = HpMax() * HpF; if (D.Num() || L.Num()) Rebuild(); }
	/** 血量：每次撞击吸收多少能量就扣多少（焦耳）。所有车同一基数，玩家车 HpScale 为 5。清零后由各自的管理者放到附近重生，修好即回满 */
	static constexpr float BaseHp = 120e3f, PlayerHp = 5; float HpScale = 1, Hp = BaseHp; double HurtAt = -100, DeadAt = -1, Shield = -1; float HpMax() const { return BaseHp * HpScale; } float HpF() const { return Hp / HpMax(); } void Heal() { Hp = HpMax(); DeadAt = HurtAt = -100; }
	static inline std::atomic<float> RoadGrip{ 1.f };   // 天气对路面抓地的折减，对所有车一致；干燥为 1
	/** 物理步，由所属 Actor 的 AsyncPhysicsTickActor 调用 */
	void Step(float Dt); void Teleport(const FTransform& T, float SpeedCm = 0);
	/** 原地停住：车速、车轮转速清零，回到一挡；悬挂、温度与操作都不动，踩油门即可再走 */ void Halt();
	void Hit(const FVector& Impulse, const FHitResult& H, const FVector& OtherV, bool bStatic, float OtherMass);

	struct FCmd { float KeySteer = 0, KeyThrottle = 0, KeyBrake = 0, PadSteer = 0, PadThrottle = 0, PadBrake = 0; bool bHand = false; int32 Shift = 0; bool bDirect = false; float Steer = 0; } Cmd;
	const TSharedRef<FSATape> Tape = MakeShared<FSATape>();
	sa::Vehicle Sim; sa::DriverInput Drv; FString CarId; TArray<FSADent> Dents; TMap<FString, float> Energy; float Absorbed = 0; double CrushUntil = -1;
	TFunction<void(const FString&, float, const FVector&, const FVector&)> OnPart;   // 零件累计吸能（焦耳）、接触点、法线
	FVector Vel() const { return LastV; } FVector PreV = FVector::ZeroVector; TArray<FString> LastParts;
	static void PushDents(UMaterialInstanceDynamic* M, const TArray<FSADent>& D); static FVector DentAt(const TArray<FSADent>& D, const FVector& P);
	static void RegisterWallFix(UWorld* W);
	float SpringSum() const { float S = 0; for (auto& W : Sim.w) S += W.fz; return S; }
private:
	void ApplyMass(); UPROPERTY() TObjectPtr<UBodySetup> Body; UPROPERTY() TObjectPtr<UPhysicalMaterial> Phys; TSet<FString> Worn, Lost; FBox Box{ ForceInit }; FVector LastV = FVector::ZeroVector; TArray<FVector> Hist; TArray<FSAHull> Live;
	TMap<TWeakObjectPtr<UPrimitiveComponent>, float> Grip; virtual void OnCreatePhysicsState() override;
};

/** 被撞或即将被撞的车流/停放车：同车型凸包，同一套动力学，由简单驾驶员控制。 */
UCLASS()
class ASATraffic : public AActor
{
	GENERATED_BODY()
public:
	ASATraffic(); virtual void AsyncPhysicsTickActor(float Dt, float T) override; virtual void Tick(float Dt) override; virtual void BeginPlay() override;
	void Wake(const FString& Id, class UStaticMesh* M, const FTransform& T, float Speed, const TArray<float>& Data, bool bParked); void Sleep(); void Follow(const FVector& Target, float Speed) { Tgt = Target; TgtV = Speed; }
	/** 直驶到带符号的速度（m/s），负数为倒车；返回时踏板与手刹已写入 */ void Pedal(float Want);
	bool bActive = false, bHit = false, bPark = false; double HitAt = 0, BornAt = 0; int32 Kind = -1, Index = -1; float Unseen = 0, Esc = 0, Moved = 0; /* 离开视野多久；被撞后让开的速度 cm/s；已让开的路程 */ UPROPERTY() TObjectPtr<USAChassis> Chassis; UPROPERTY() TObjectPtr<UInstancedStaticMeshComponent> Mesh;
private:
	UFUNCTION() void OnHit(UPrimitiveComponent* A, AActor* O, UPrimitiveComponent* C, FVector N, const FHitResult& H); FVector Tgt = FVector::ZeroVector; float TgtV = 0; int32 Shown = 0; UPROPERTY() TArray<TObjectPtr<UMaterialInstanceDynamic>> Mids;
};

/** 脱落的零件：原模型 + 自身凸包的刚体，30 秒后清理。 */
UCLASS()
class ASADebris : public AActor
{
	GENERATED_BODY()
public:
	ASADebris(); void Launch(const FString& CarId, const FString& Part, const TArray<class UStaticMeshComponent*>& Src, const FTransform& T, const FVector& V, const FVector& W); UPROPERTY() TObjectPtr<class UProceduralMeshComponent> Root;
};
