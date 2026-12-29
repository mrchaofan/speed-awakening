#pragma once
#include "CoreMinimal.h"
#include "InputCoreTypes.h"
#include "Subsystems/WorldSubsystem.h"
#include "SAShell.generated.h"

/** 成品外壳：不依赖世界的部分 */
namespace sashell
{
	/** 去掉命令行里全部 -SA* 测试参数，只留 -SAMode=race|roam。Shipping 包启动时对整条命令行执行一次，之后各处的 FParse 都读不到测试参数 */
	FString CleanArgs(const FString& Cmd);
	/** 命令行里带有测试参数：失焦暂停、首次画质推荐等都不介入，保证自动检查结果可重复 */
	bool Testing();
	/** 运行期数据清单 Need 的核对结果，每条一句中文；空 = 完整。首次调用时检查，之后用缓存 */
	const TArray<FString>& Problems(); inline bool Broken() { return Problems().Num() > 0; }
	/** 画质三档：0 低 1 中 2 高；-1 = 分项各不相同。SetTier 不写盘，由调用方保存 */
	int32 Tier(); void SetTier(int32 T); const TCHAR* TierName(int32 T);
	/** 按本机内存与芯片给出推荐档 */
	int32 Recommend(FString& Why);
	/** 引擎启动后、载入地图前执行：地图包都不在时用系统对话框说明并退出 */
	void Boot();
}

/** 错误页、失焦与手柄断开暂停、首次运行画质推荐。自成一体，随游戏世界创建。
 *  调试（Shipping 无效）：-SAShellTest 走查；-SABreak=文件名[,文件名] 假装缺文件；-SAShipArgs 按 Shipping 规则清参数；-SATier=0|1|2 临时画质档并每 5 秒记录显存 */
UCLASS()
class USAShell : public UTickableWorldSubsystem
{
	GENERATED_BODY()
public:
	virtual void OnWorldBeginPlay(UWorld& W) override; virtual void Deinitialize() override; virtual void Tick(float Dt) override;
	virtual bool IsTickableWhenPaused() const override { return true; } virtual TStatId GetStatId() const override { RETURN_QUICK_DECLARE_CYCLE_STAT(USAShell, STATGROUP_Tickables); }
	/** 玩家最近用的是不是手柄 */
	bool PadLast() const { return bPad; } void Saw(bool bGamepad) { bPad = bGamepad; }
	/** 自动暂停并打开菜单；已经暂停、还没开始、在车库里时不动作。Why 显示在菜单标题下 */
	bool Pause(const TCHAR* Why); bool ErrorOpen() const { return Err.IsValid(); }
protected:
	virtual bool DoesSupportWorldType(const EWorldType::Type T) const override { return T == EWorldType::Game; }
	/** 片头正在播放或正在切换：此时不自动暂停 */
	bool Title() const;
private:
	bool bAway = false; int32 Pre = 0; void ShowError(const FString& Title, const TArray<FString>& L, const FString& Tip); void Test(); class ASAGameMode* Game() const;
	TSharedPtr<SWidget> Err; TSharedPtr<class IInputProcessor> In; FDelegateHandle Act, Dev; bool bPad = false, bLate = false; double T0 = 0, StepT = 0, MemT = 0; int32 Fr = 0, Step = -1, Bad = 0, Tier0 = -1; UPROPERTY() TObjectPtr<class UFont> Font;
};
