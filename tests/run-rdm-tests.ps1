param([string]$Compiler = "g++")
$ErrorActionPreference = "Stop"
$workspace = Split-Path -Parent $PSScriptRoot
$buildDirectory = Join-Path $workspace ".pio/rdm-tests"
New-Item -ItemType Directory -Force -Path $buildDirectory | Out-Null
$executable = Join-Path $buildDirectory "rdm_tests.exe"
$sources = @("tests/rdm_tests.cpp", "src/RDM.cpp", "src/RDMController.cpp",
             "src/RDMDiscovery.cpp", "src/RDMResponder.cpp", "src/RDMPort.cpp",
             "tests/port_stubs.cpp") |
    ForEach-Object { Join-Path $workspace $_ }
$previousPath = $env:PATH
try {
    $compilerPath = (Get-Command $Compiler).Source
    $env:PATH = (Split-Path -Parent $compilerPath) + ";" + $env:PATH
    & $compilerPath -std=c++14 -Wall -Wextra -Werror -pedantic -O1 -g `
        -static -I (Join-Path $workspace "src") `
        -I (Join-Path $PSScriptRoot "stubs") `
        -include (Join-Path $PSScriptRoot "stubs/port_stubs.h") `
        @sources -o $executable
    if ($LASTEXITCODE -ne 0) { throw "RDM test compilation failed" }
    & $executable
    if ($LASTEXITCODE -ne 0) { throw "RDM tests failed" }
} finally {
    $env:PATH = $previousPath
}
