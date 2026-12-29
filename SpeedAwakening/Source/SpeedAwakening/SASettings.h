#pragma once
#include "CoreMinimal.h"
#include "InputCoreTypes.h"

/** 可改键的操作 */
enum class ESAKey : uint8 { Left, Right, Throttle, Brake, Hand, ShiftUp, ShiftDown, Camera, LookBack, Reset, Night, Mode, Tcs, Abs, Gearbox, Swap, Map, Race, Num };

/** 玩家设置：菜单写，驾驶与相机读。画质、分辨率走引擎的 UGameUserSettings，不放这里。 */
struct FSASettings
{
	FKey Key[int32(ESAKey::Num)] = { EKeys::A, EKeys::D, EKeys::W, EKeys::S, EKeys::SpaceBar, EKeys::E, EKeys::Q, EKeys::C, EKeys::B, EKeys::BackSpace, EKeys::N, EKeys::V, EKeys::T, EKeys::Y, EKeys::Z, EKeys::F, EKeys::M, EKeys::Enter };
	float SteerSpeed = 1, PadDead = .10f, PadCurve = 1.45f, Fov = 70, CamDist = 1, VolMaster = 1, VolEngine = 1, VolSfx = 1, VolMusic = .8f, Gamma = 2.2f, ViewSens = 1, UiScale = 1, Rumble = .7f;
	bool bTcs = true, bAbs = true, bAuto = true, bHud = true, bMini = true, bGhost = true, bRaceCars = false, bViewInvY = false, bMouseView = true, bTyre = true; int32 Assist = 2;   // Assist：0 稳定 1 运动 2 关闭。bTyre：性能街胎，关为原厂胎。默认牵引力控制与防抱死开、车身稳定关
	bool bContrast = false, bBlur = true, bSpeedCam = true, bFocusPause = true;   // 高对比底板、动态模糊、镜头随车速拉宽、切走窗口时暂停
	int32 Weather = 0, Foe = 1; bool bStreet = true, bPolice = true;   // 天气：0 晴 1 小雨 2 雨后 3 多变。Foe：对手水平 0 新手 1 普通 2 高手。街头玩法与警车
	bool bFresh = false; FString Hint;   // 没有存档 = 第一次运行；Hint 进入驾驶后显示一次
	uint32 Rev = 1;   // 每次改动 +1，读取方据此判断是否需要重新应用
	bool bOldPx = false;   // 读到旧版存档：分辨率与渲染比例还是按缩放后的点数记的
	float RenderScale = 0;   // 渲染分辨率 %；0 = 沿用工程配置的动态分辨率
	int32 ResX = 0, ResY = 0, WinMode = -1;   // 玩家在菜单里确认过的分辨率与窗口模式（0 全屏 1 无边框 2 窗口）；-1 = 没改过，听启动命令
	bool bMenuOpen = false;   // 菜单打开时不接受驾驶按键
	static FSASettings& Get(); void Load(); void Save(); static bool Auto(); static bool Fixed(const FKey& K); const FKey& K(ESAKey X) const { return Key[int32(X)]; }
};
