param([switch]$SkipInstall)
$ErrorActionPreference = 'Stop'
$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$buildRoot = Join-Path $projectRoot '.pio'
$distRoot = Join-Path $buildRoot 'desktop_dist'
$desktopVenv = Join-Path $projectRoot '.venv'
$desktopPython = Join-Path $desktopVenv 'Scripts\python.exe'
if (!(Test-Path -LiteralPath $desktopPython)) {
    & python -m venv $desktopVenv
    if ($LASTEXITCODE -ne 0) { throw 'Desktop environment creation failed' }
}
if (!$SkipInstall) {
    & $desktopPython -m pip install --disable-pip-version-check -r (Join-Path $PSScriptRoot 'requirements.txt')
    if ($LASTEXITCODE -ne 0) { throw 'Desktop dependency installation failed' }
}
# Remove every previous package so only the new ZIP is left to share.
if (Test-Path -LiteralPath $distRoot) { Get-ChildItem -LiteralPath $distRoot -Filter '*.zip' | Remove-Item -Force }
# PyInstaller logs to stderr; Windows PowerShell 5.1 would treat that as an error under 'Stop'.
$ErrorActionPreference = 'Continue'
& $desktopPython -m PyInstaller --noconfirm --distpath $distRoot --workpath (Join-Path $buildRoot 'desktop_build') (Join-Path $PSScriptRoot 'Perpetual.spec')
$pyinstallerExit = $LASTEXITCODE
$ErrorActionPreference = 'Stop'
if ($pyinstallerExit -ne 0) { throw 'Desktop build failed' }
& $desktopPython (Join-Path $PSScriptRoot 'package.py')
if ($LASTEXITCODE -ne 0) { throw 'Packaging failed' }
