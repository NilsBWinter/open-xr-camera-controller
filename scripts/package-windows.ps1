# Builds the Windows release package on Windows with the MSVC toolchain:
# dist\Open-XR-Camera-Controller-<version>-windows-x64.zip with the app, the
# SteamVR driver DLL, ONNX Runtime, the models and the driver registration
# script. Run by .github/workflows/release.yml.
#
# The driver is built with MSVC (scripts/build-vr-driver.ps1).
# Needs: Rust (x86_64-pc-windows-msvc), Visual Studio Build Tools (C++), bash
# + curl for the model download (Git for Windows).
$ErrorActionPreference = 'Stop'
Set-Location (Join-Path $PSScriptRoot '..')

$version = (Select-String -Path Cargo.toml -Pattern '^version = "(.*)"' | Select-Object -First 1).Matches[0].Groups[1].Value
$name = "Open-XR-Camera-Controller-$version-windows-x64"
$out = "dist\$name"

function Check($what) { if ($LASTEXITCODE -ne 0) { throw "$what failed ($LASTEXITCODE)" } }

cargo build --release; Check 'cargo build'
# Git for Windows' bash: a plain `bash` may be WSL's launcher in System32.
$gitBash = Join-Path (Split-Path (Split-Path (Get-Command git).Source)) 'bin\bash.exe'
if (-not (Test-Path $gitBash)) { $gitBash = 'bash' }
& $gitBash scripts/download-models.sh; Check 'model download'

# The driver DLL (MSVC) and ONNX Runtime, as for local builds.
& scripts\build-vr-driver.ps1
$ortDir = & scripts\download-onnxruntime.ps1

if (Test-Path $out) { Remove-Item -Recurse -Force $out }
New-Item -ItemType Directory -Force "$out\models", "$out\oxr_camera\bin\win64", "$out\licenses\onnxruntime" | Out-Null
Copy-Item 'target\release\Open-XR-Camera-Controller.exe' $out
Copy-Item "$ortDir\lib\onnxruntime.dll", "$ortDir\lib\onnxruntime_providers_shared.dll" $out
Copy-Item "$ortDir\LICENSE", "$ortDir\ThirdPartyNotices.txt" "$out\licenses\onnxruntime"
Copy-Item models\*.onnx "$out\models"
Copy-Item vr-driver\oxr_camera\driver.vrdrivermanifest "$out\oxr_camera"
Copy-Item vr-driver\oxr_camera\bin\win64\driver_oxr_camera.dll "$out\oxr_camera\bin\win64"
Copy-Item scripts\register-vr-driver.ps1 $out
Copy-Item LICENSE "$out\licenses\LICENSE"
Copy-Item vr-driver\third_party\openvr\LICENSE "$out\licenses\openvr-LICENSE"
Copy-Item vr-driver\third_party\openvr_samples\LICENSE "$out\licenses\openvr_samples-LICENSE"
@'
Open XR Camera Controller (Windows x64)

1. Close SteamVR, then register the SteamVR driver once: right-click
   register-vr-driver.ps1 > "Run with PowerShell", or in PowerShell:
     powershell -ExecutionPolicy Bypass -File register-vr-driver.ps1
   (add -Remove to undo).
2. For the virtual gamepad (Xbox 360 controller): install the ViGEmBus
   driver once from https://github.com/nefarius/ViGEmBus/releases
3. Start Open-XR-Camera-Controller.exe from this folder.
4. Voice hints use the Windows speech voice on the default audio output.

Models: MoveNet Lightning and MediaPipe hand landmarks (Google, Apache-2.0),
ONNX conversions by Xenova and OpenCV Zoo. ONNX Runtime: Microsoft, MIT.
'@ | Set-Content -Encoding utf8 "$out\README.txt"

Compress-Archive -Force -Path $out -DestinationPath "dist\$name.zip"
Write-Host "Package ready: dist\$name.zip"
