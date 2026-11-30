# Prepare upstream patches with the project's tested additions and replacements.
param([string]$ResourceDirectory = (Join-Path ([IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))) 'bin\resources'), [string]$UpstreamArchive, [switch]$VerifyOnly, [string]$BuildDirectory)
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.IO.Compression.FileSystem
$root = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..'))
$catalog = Get-Content -Raw -LiteralPath "$PSScriptRoot\PatchCatalog.json" | ConvertFrom-Json
$source = $catalog.upstream
if (!$BuildDirectory) { $BuildDirectory = Join-Path $root 'build' }
$cache = Join-Path $BuildDirectory 'cache'
New-Item -ItemType Directory -Path $cache -Force | Out-Null
if (!$UpstreamArchive) { $UpstreamArchive = Join-Path $cache "pcsx2-patches-$($source.revision).zip" }
if (!(Test-Path -LiteralPath $UpstreamArchive)) {
    [Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12
    Invoke-WebRequest -UseBasicParsing -Uri $source.sourceUrl -OutFile $UpstreamArchive
}
$hashAlgorithm = [Security.Cryptography.SHA256]::Create()
$sourceStream = [IO.File]::OpenRead($UpstreamArchive)
try { $sourceHash = [BitConverter]::ToString($hashAlgorithm.ComputeHash($sourceStream)).Replace('-', '') }
finally { $sourceStream.Dispose(); $hashAlgorithm.Dispose() }
if ($sourceHash -ine $source.sha256) { throw 'Upstream patch source checksum mismatch.' }
function Read-Entry([IO.Compression.ZipArchiveEntry]$Entry) {
    $stream = $Entry.Open(); $memory = New-Object IO.MemoryStream
    try { $stream.CopyTo($memory); return ,$memory.ToArray() }
    finally { $stream.Dispose(); $memory.Dispose() }
}
function Hash-Bytes([byte[]]$Bytes) {
    $sha = [Security.Cryptography.SHA256]::Create()
    try { return [BitConverter]::ToString($sha.ComputeHash($Bytes)) } finally { $sha.Dispose() }
}
$expected = @{}
$zip = [IO.Compression.ZipFile]::OpenRead($UpstreamArchive)
try {
    foreach ($entry in $zip.Entries) {
        if ($entry.FullName -notmatch '^[^/]+/patches/([^/]+\.pnach)$') { continue }
        $name = $Matches[1]
        if ($expected.ContainsKey($name)) { throw "Duplicate upstream patch: $name" }
        $expected[$name] = Read-Entry $entry
    }
} finally { $zip.Dispose() }
if ($expected.Count -ne $source.patchCount) { throw 'Upstream patch count mismatch.' }
$overrides = @(Get-ChildItem -LiteralPath (Join-Path $root 'patches') -Filter '*.pnach' -File)
if ($overrides.Count -ne $catalog.overrides.Count) { throw 'Project patch files do not match the catalog.' }
foreach ($file in $overrides) {
    if ($file.Name -notin $catalog.overrides -or $file.Name -notmatch '^[A-Z0-9]{4}-[0-9]{5}_[A-F0-9]{8}\.pnach$') {
        throw "Unlisted project patch: $($file.Name)"
    }
    $bytes = [IO.File]::ReadAllBytes($file.FullName)
    $text = [Text.Encoding]::UTF8.GetString($bytes)
    if ($text -notmatch '(?m)^gametitle=' -or $text -notmatch '(?m)^\[Widescreen 16:9\]\s*$' -or $text -notmatch '(?m)^gsaspectratio=16:9\s*$') {
        throw "Invalid project widescreen patch: $($file.Name)"
    }
    $expected[$file.Name] = $bytes
}
function Test-Archive([string]$File) {
    if (!(Test-Path -LiteralPath $File)) { return $false }
    $zip = [IO.Compression.ZipFile]::OpenRead($File)
    try {
        if ($zip.Entries.Count -ne $expected.Count) { return $false }
        $seen = @{}
        foreach ($entry in $zip.Entries) {
            $name = $entry.FullName
            if (!$expected.ContainsKey($name) -or $seen.ContainsKey($name)) { return $false }
            $seen[$name] = $true
            if ((Hash-Bytes (Read-Entry $entry)) -cne (Hash-Bytes $expected[$name])) { return $false }
        }
        return $true
    } finally { $zip.Dispose() }
}
$destination = Join-Path $ResourceDirectory 'patches.zip'
$valid = $false
try { $valid = Test-Archive $destination } catch { if ($VerifyOnly) { throw } }
if (!$valid) {
    if ($VerifyOnly) { throw 'Patch resource differs from the upstream source and project patches.' }
    New-Item -ItemType Directory -Path $ResourceDirectory -Force | Out-Null
    $temporary = Join-Path $cache ("patches-" + [Guid]::NewGuid().ToString('N') + '.zip')
    $zip = [IO.Compression.ZipFile]::Open($temporary, [IO.Compression.ZipArchiveMode]::Create)
    try {
        foreach ($name in ($expected.Keys | Sort-Object)) {
            $entry = $zip.CreateEntry($name, [IO.Compression.CompressionLevel]::Optimal)
            $entry.LastWriteTime = [DateTimeOffset]::new(2000, 1, 1, 0, 0, 0, [TimeSpan]::Zero)
            $stream = $entry.Open()
            try { $bytes = $expected[$name]; $stream.Write($bytes, 0, $bytes.Length) } finally { $stream.Dispose() }
        }
    } finally { $zip.Dispose() }
    if (!(Test-Archive $temporary)) { throw 'Generated patch resource failed verification.' }
    Copy-Item -LiteralPath $temporary -Destination $destination -Force
    Move-Item -LiteralPath $temporary -Destination (Join-Path $cache 'last-verified-patches.zip') -Force
}
Write-Output "Patches verified: $($expected.Count) entries; $($overrides.Count) project patches; upstream $($source.revision)."
