#pragma once
#include "CoreMinimal.h"
#include "SANav.h"
#include "Subsystems/WorldSubsystem.h"
#include "Tasks/Task.h"
#include "SAMap.generated.h"

class SSAMini; class SSABigMap; class ASAGameMode;

/** 矢量底图（Content/Data/map.bin）：任意缩放都清晰，常驻不到 1 MB。单位米，引擎坐标系（x 东、y 南）。 */
struct FSABase
{
	enum EKind : uint8 { Water, House, Junction, Contour, Rail, Road }; struct FShape { EKind K; uint8 Fl; int16 Ref; float Z; int32 P0, NP, T0, NT; FBox2f B; }; struct FLabel { int32 Rank; FVector2f P; FString Name; };
	TArray<FShape> Shapes; TArray<FVector2f> Pt; TArray<uint16> Tri; TArray<FLabel> Labels; FBox2f Box; bool Load(); SIZE_T Bytes() const;
};

/** 一条路线的起点。Route：route*.bin 的编号 */
struct FSAStart { FString Name; FVector P = FVector::ZeroVector; float Yaw = 0; int32 Route = -1; };

/** 地图上的标记。车、起点、旧车都来自实际数据，不写死 */
struct FSAMark { enum EKind : uint8 { Spot, Start, Left, Point, Act, Cop } Kind = Point; int32 Act2 = 0; /* 玩法点的种类：FSAAct::EKind */ int32 Id = -1; FVector P = FVector::ZeroVector; FString Name, Sub, Tag; bool bOn = true; TArray<TPair<int32, FString>> Rts; /* 起点：可直接前往的路线（Starts 列表下标、名称） */ bool Same(const FSAMark& O) const { return Kind == O.Kind && (Kind == Point || Kind == Left || Kind == Cop ? FVector::Dist2D(P, O.P) < 600 : Id == O.Id); } };

/** 小地图、大地图与导航。只读车辆位置，从不写任何驾驶输入。
 *  测试：-SAMapTest=ui|net|drive|shots，-SANoMap 整体关闭（对比帧时间用）。 */
UCLASS()
class USAMap : public UTickableWorldSubsystem
{
	GENERATED_BODY()
public:
	virtual bool ShouldCreateSubsystem(UObject* Outer) const override; virtual void OnWorldBeginPlay(UWorld& W) override; virtual void Deinitialize() override;
	virtual void Tick(float Dt) override; virtual bool IsTickableWhenPaused() const override { return true; } virtual TStatId GetStatId() const override { RETURN_QUICK_DECLARE_CYCLE_STAT(USAMap, STATGROUP_Tickables); }

	void Open(); void Close(); bool IsOpen() const { return Big.IsValid(); } bool CanOpen() const; bool ShowMini() const;
	/** 设为目的地并开始导航；已在导航时直接换目的地 */
	/** 直接前往路线起点并设为当前路线。地图里点选后延到下一帧执行 */ void Jump(int32 Start) { Hop = Start; }
	void Go(const FSAMark& M); void Cancel(); const TOptional<FSAMark>& Dest() const { return To; } const TSharedPtr<FSAPath>& Path() const { return Way; } float Remain() const { return Way ? FMath::Max(Way->Length - At, 0.f) : 0; }
	float At = 0; int32 Seg = 0; bool bWrong = false; /* 车头与路径反向，先要掉头 */ double DoneT = -100; FString DoneName;
	const TArray<FSAMark>& Marks() const { return Mk; } const FSANet* Net() const { return Graph.Get(); } TSharedPtr<FSANet, ESPMode::ThreadSafe> NetRef() const { return Graph; } const FSABase& Base() const { return Bg; } int32 RoadNow() const { return Rd; } const TSharedPtr<FSAPath>& Circuit() const { return Loop; } const TArray<FVector>& Gates() const { return Cps; } int32 Gate() const { return CpN; } bool Racing() const { return bRace; }

	bool OnKey(const FKey& K, bool bRepeat); bool OnKeyUp(const FKey& K); TSet<FKey> Held; float Axis[4] = {};   // 左摇杆 X/Y、左右扳机
	ASAGameMode* Game() const; APlayerController* Player() const; class ASACar* Car() const; UPROPERTY() TObjectPtr<class UFont> Font;
	double PaintMs = 0, PaintMax = 0; int32 PaintN = 0, Replans = 0; double LastReplan = 0;   // 自查用
protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type T) const override { return T == EWorldType::Game; }
private:
	void Refresh(); bool DoJump(int32 I); void Race(); TArray<struct FSAStart> Rts; int32 Hop = -1; bool bRace = false; TSharedPtr<FSAPath> Loop; TArray<FVector> Cps; int32 CpN = 0; FVector LoopK = FVector::ZeroVector; void Plan(); void Track(float Dt); void Test(float Dt);
	TSharedPtr<FSANet, ESPMode::ThreadSafe> Graph; FSABase Bg; TArray<FSAMark> Mk; float MkT = 0; int32 Rd = -1; TOptional<FSAMark> To; TSharedPtr<FSAPath> Way; UE::Tasks::TTask<TSharedPtr<FSAPath>> Job; bool bJob = false, bAgain = false; double OffT = -1, PlanT = 0; float BackT = 0, Slack = 1e9f;
	TSharedPtr<SSAMini> Mini; TSharedPtr<SSABigMap> Big; TSharedPtr<class IInputProcessor> In; bool bOldCursor = false, bOldHud = true; FString TestName;
};
