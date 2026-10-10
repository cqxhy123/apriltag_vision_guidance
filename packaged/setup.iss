; 打包脚本 scripts/package.bat 会通过 /D 传入绝对路径；此处默认值只用于
; 直接在 Inno Setup 里编译。相对路径按本文件所在目录(packaged/)解析。
#ifndef StagingDir
  #define StagingDir "staging"
#endif
#ifndef OutputDir
  #define OutputDir "."
#endif

#define MyAppName "AprilTag 视觉位姿检测 v1.0.1"
#define MyAppVersion "1.0.1"
#define MyAppPublisher "BUAA Water Flight Project"
#define MyAppExeName "apriltag_vision_guidance.exe"

[Setup]
AppId={{D4E0C2B1-7A3F-4E8B-9C51-2F6A8B3D5C71}
AppName={#MyAppName}
AppVersion={#MyAppVersion}
AppPublisher={#MyAppPublisher}
DefaultDirName={autopf}\AprilTagVisionGuidance
DefaultGroupName={#MyAppName}
UninstallDisplayIcon={app}\{#MyAppExeName}
Compression=lzma2
SolidCompression=yes
OutputDir={#OutputDir}
OutputBaseFilename=apriltag_vision_guidance_Setup_v{#MyAppVersion}
ArchitecturesInstallIn64BitMode=x64compatible
PrivilegesRequired=lowest

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"

[Files]
Source: "{#StagingDir}\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs

[Icons]
Name: "{group}\{#MyAppName}"; Filename: "{app}\{#MyAppExeName}"; WorkingDir: "{app}"
Name: "{group}\卸载 {#MyAppName}"; Filename: "{uninstallexe}"
Name: "{commondesktop}\{#MyAppName}"; Filename: "{app}\{#MyAppExeName}"; WorkingDir: "{app}"

[Run]
Filename: "{app}\{#MyAppExeName}"; Description: "运行 {#MyAppName}"; Flags: postinstall nowait skipifsilent unchecked
