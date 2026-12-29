using UnrealBuildTool;
public class SpeedAwakeningEditorTarget : TargetRules
{
	public SpeedAwakeningEditorTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Editor;
		DefaultBuildSettings = BuildSettingsVersion.V8;
		IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_9;
		ExtraModuleNames.Add("SpeedAwakening");
	}
}
