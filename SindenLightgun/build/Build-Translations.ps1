param([Parameter(Mandatory=$true)][string]$OutputDirectory, [string]$DependencyDirectory)
$ErrorActionPreference = 'Stop'
$projectRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
$source = Join-Path $projectRoot 'pcsx2-qt\Translations'
if (!$DependencyDirectory) { $DependencyDirectory = Join-Path $projectRoot 'deps' }
$release = Join-Path $DependencyDirectory 'bin\lrelease.exe'
$output = Join-Path $OutputDirectory 'translations'
New-Item -ItemType Directory -Path $output -Force | Out-Null
foreach ($file in Get-ChildItem -LiteralPath $source -Filter 'pcsx2-qt_*.ts') {
    $qm = Join-Path $output ($file.BaseName + '.qm')
    if ((Test-Path -LiteralPath $qm) -and (Get-Item -LiteralPath $qm).LastWriteTimeUtc -ge $file.LastWriteTimeUtc) { continue }
    & $release -silent $file.FullName -qm $qm
    if ($LASTEXITCODE -ne 0) { throw "Translation build failed: $($file.Name)" }
}
