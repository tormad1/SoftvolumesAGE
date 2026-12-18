param(
    [string]$DllPath = (Join-Path $PSScriptRoot "..\..\build\x64-release\softvolume.dll"),
    [string]$OutZip = (Join-Path $PSScriptRoot "..\..\dist\softvolume_blender_addon.zip")
)

$ErrorActionPreference = "Stop"
$srcPy = Join-Path $PSScriptRoot "softvolume_blender.py"
$eigenDir = Join-Path $PSScriptRoot "..\..\third_party\eigen"
$dllFull = (Resolve-Path $DllPath).Path
$outDir = Split-Path -Parent $OutZip
$stage = Join-Path $outDir "stage-blender-addon"
$pkgDir = Join-Path $stage "softvolume_blender"

New-Item -ItemType Directory -Force -Path $outDir | Out-Null
if (Test-Path $stage) { Remove-Item -Recurse -Force $stage }
if (Test-Path $OutZip) { Remove-Item -Force $OutZip }

New-Item -ItemType Directory -Force -Path $pkgDir | Out-Null
Copy-Item $srcPy (Join-Path $pkgDir "__init__.py")
Copy-Item $dllFull (Join-Path $pkgDir "softvolume.dll")
$licenseDir = Join-Path $pkgDir "licenses\eigen"
New-Item -ItemType Directory -Force -Path $licenseDir | Out-Null
Get-ChildItem -LiteralPath $eigenDir -File -Filter "COPYING.*" | Copy-Item -Destination $licenseDir

Compress-Archive -Path $pkgDir -DestinationPath $OutZip
Remove-Item -Recurse -Force $stage
Write-Host "Packed Blender addon: $OutZip"
