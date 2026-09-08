#define MyAppName "AprilTag 视觉位姿检测 v2.0"
#define MyAppVersion "2.0"
#define MyAppPublisher "BUAA Water Flight Project"
#define MyAppExeName "apriltag_vision_guidance.exe"
#define StagingDir "D:\buaa\water_flight_project\code\AprilTag_Test\packaged\staging"
#define OutputDir "C:\Users\czx20\Desktop"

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
